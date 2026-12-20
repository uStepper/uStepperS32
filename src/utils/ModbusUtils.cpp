#include "ModbusUtils.h"
#include "../UstepperS32.h" 
#include <math.h>

// ModbusRTU instance
ModbusRTU ModbusUtils::mb;

// Array to hold two 16-bit registers for float conversion
uint16_t ModbusUtils::regs[2];

// State tracking
uint8_t ModbusUtils::baseMode = NORMAL;
uint8_t ModbusUtils::loopModeRequested = LOOP_OPEN;
uint8_t ModbusUtils::previousMode = 0xFF;
uint8_t ModbusUtils::commandState = CMD_STATE_IDLE;
uint32_t ModbusUtils::lastCommandTime = 0;
uint16_t ModbusUtils::lastCommandSeq[4] = {0, 0, 0, 0};
bool ModbusUtils::initialized = false;
float ModbusUtils::lastAbsTarget = 0.0f;
bool ModbusUtils::absTargetValid = false;

uint16_t ModbusUtils::shadowBrakeMode = 0;
uint16_t ModbusUtils::shadowLoopMode = 0;
uint16_t ModbusUtils::shadowRunCurrent = 0;
float ModbusUtils::shadowMaxAccel = 0.0f;
float ModbusUtils::shadowMaxVelocity = 0.0f;
float ModbusUtils::shadowCompliance = 0.0f;
float ModbusUtils::shadowTorqueLimit = 0.0f;
float ModbusUtils::shadowYieldBand = 0.0f;
uint16_t ModbusUtils::shadowResponse = 0;
float ModbusUtils::shadowKp = 0.0f;
float ModbusUtils::shadowKd = 0.0f;
float ModbusUtils::shadowKi = 0.0f;
float ModbusUtils::shadowHoldEnter = 0.0f;
float ModbusUtils::shadowHoldExit = 0.0f;
uint16_t ModbusUtils::shadowOutputs = 0;
uint16_t ModbusUtils::shadowZeroCmd = 0;
uint16_t ModbusUtils::shadowCompliantStopCmd = 0;
uint16_t ModbusUtils::shadowClearFaultCmd = 0;
uint32_t ModbusUtils::lastTelemetryMs = 0;

// Register pairs for the command modes (high word address, low word address).
// 32-bit floats are stored little-endian word order: low word at the even address.
const uint8_t ModbusUtils::regPairs[4][2] = {
    {9, 8},   // moveToAngle / compliant position: target angle (float)
    {11, 10}, // setRPM: target RPM (float)
    {13, 12}, // moveSteps: number of steps (float)
    {15, 14}  // moveAngle: relative angle (float)
};

// Initialize Modbus communication
void ModbusUtils::modbusEnable(UstepperS32 *stepper, uint8_t id, uint32_t baud, Stream *port) {
    if (port == nullptr) {
        Serial2.begin(baud);       // Start Serial2 with the specified baud rate
        port = &Serial2;
    }
    mb.begin(port);        // Initialize ModbusRTU with the port
    // The bundled Modbus library assumes 9600 baud on non-ESP platforms; set
    // the real baud rate so the inter-frame timeout matches the bus.
    mb.setBaudrate(baud);
    mb.slave(id);          // Set the Modbus slave ID

    // Add holding registers (0..MODBUS_REG_COUNT-1)
    for (uint16_t i = 0; i < MODBUS_REG_COUNT; i++) {
        mb.addHreg(i, 0);
    }
    // Operation mode (17) is 0 = Absolute Angle / Compliant Position.
    mb.Hreg(17, 0);

    // Initialise the motion defaults from the controller so the master sees
    // the actual configured limits (acceleration rev/s^2, velocity RPM).
    if (stepper != nullptr && stepper->fullSteps > 0) {
        writeFloatAt(18, stepper->maxAccelerationFPS2 / (float)stepper->fullSteps);
        writeFloatAt(20, stepper->maxVelocityFPS * 60.0f / (float)stepper->fullSteps);
        uint16_t runPct = (uint16_t)lroundf((float)stepper->driver.getCurrentCode() / 0.31f);
        if (runPct > 100) runPct = 100;
        mb.Hreg(24, runPct);
    }

    baseMode = (stepper != nullptr) ? stepper->mode : (uint8_t)NORMAL;
    bool torqueMode = (stepper != nullptr) && stepper->torqueReady && (stepper->mode == TORQUE);

    // Initialise the compliant-position profile registers from the controller
    // state so that reading them shows the current configuration.
    if (torqueMode) {
        writeFloatAt(30, stepper->torque.getComplianceTorquePct());
        writeFloatAt(32, stepper->torque.getTorqueLimitPct());
        writeFloatAt(34, stepper->torque.getYieldBandDeg());
        mb.Hreg(36, stepper->torque.getResponseLevel());
        writeFloatAt(37, stepper->torque.getPositionKp());
        writeFloatAt(39, stepper->torque.getPositionKd());
        writeFloatAt(41, stepper->torque.getPositionKi());
        writeFloatAt(43, stepper->torque.getHoldBandEnterDeg());
        writeFloatAt(45, stepper->torque.getHoldBandExitDeg());
        mb.Hreg(50, stepper->torque.isOutputsEnabled() ? 1 : 0);
    } else {
        mb.Hreg(50, 0);
    }
    mb.Hreg(23, 0); // compliant stop/hold command (auto-clears)
    mb.Hreg(49, 0); // zero-position command (auto-clears)
    mb.Hreg(51, 0); // clear-fault command (auto-clears)

    commandState = CMD_STATE_IDLE;
    previousMode = 0xFF;
    absTargetValid = false;
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
    }
    // Shadow copies start equal to the current register content, so the first
    // handleModbus() call does not apply anything until a master writes a register.
    shadowBrakeMode = mb.Hreg(16);
    shadowLoopMode = mb.Hreg(22);
    shadowRunCurrent = mb.Hreg(24);
    shadowMaxAccel = readFloatAt(18);
    shadowMaxVelocity = readFloatAt(20);
    shadowCompliance = readFloatAt(30);
    shadowTorqueLimit = readFloatAt(32);
    shadowYieldBand = readFloatAt(34);
    shadowResponse = mb.Hreg(36);
    shadowKp = readFloatAt(37);
    shadowKd = readFloatAt(39);
    shadowKi = readFloatAt(41);
    shadowHoldEnter = readFloatAt(43);
    shadowHoldExit = readFloatAt(45);
    shadowOutputs = mb.Hreg(50);
    shadowZeroCmd = 0;
    shadowCompliantStopCmd = 0;
    shadowClearFaultCmd = 0;

    // Official unified loop mode (0 open, 1 closed, 2 compliant, 3 direct torque).
    uint16_t loopMirror = (stepper != nullptr) ? stepper->getLoopMode() : LOOP_OPEN;
    if (loopMirror > LOOP_DIRECT_TORQUE) {
        loopMirror = LOOP_OPEN;
    }
    mb.Hreg(22, loopMirror);
    loopModeRequested = (uint8_t)loopMirror;
    shadowLoopMode = loopMirror;

    lastTelemetryMs = 0;
    initialized = true;
}

// Handle Modbus communication and stepper motor control
void ModbusUtils::handleModbus(UstepperS32 *stepper) {
    if (!initialized || stepper == nullptr) {
        return;
    }

    // Process Modbus tasks once per call.
    mb.task();

    const bool dropinMode = (baseMode == DROPIN) || (stepper->mode == DROPIN);
    uint16_t opModeReg = mb.Hreg(17);

    // --- Unified loop mode register (22) ---
    // 0 open loop, 1 closed loop, 2 compliant position, 3 direct torque.
    // Writes switch the drive at runtime when supported by the firmware
    // (compliant/direct torque need a TORQUE-calibrated sketch).
    if (!dropinMode) {
        uint16_t loopModeReg = mb.Hreg(22);
        if (loopModeReg != shadowLoopMode) {
            if (loopModeReg <= LOOP_DIRECT_TORQUE) {
                loopModeRequested = (uint8_t)loopModeReg;
            }
            shadowLoopMode = loopModeReg;
        }
        // Legacy Modbus Operation Mode 4 selects direct torque while the loop
        // request is compliant; switching mode back restores compliant.
        bool legacyDirect = (opModeReg == 4) && stepper->torqueReady &&
                            (loopModeRequested == LOOP_COMPLIANT);
        uint8_t requested = legacyDirect ? (uint8_t)LOOP_DIRECT_TORQUE : loopModeRequested;
        uint8_t currentLoop = stepper->getLoopMode();
        if (requested != currentLoop) {
            if (stepper->setLoopMode(requested)) {
                previousMode = 0xFF;
                commandState = CMD_STATE_IDLE;
                // Hold the current shaft position when entering compliant
                // position control from open/closed loop (the two modes use
                // opposite angle sign conventions).
                if (requested == LOOP_COMPLIANT && currentLoop <= LOOP_CLOSED) {
                    writeFloatAt(8, stepper->getPositionDeg());
                }
            } else if (!legacyDirect) {
                // Unsupported on this firmware (e.g. standard NORMAL-only sketch):
                // keep the actual loop mode.
                loopModeRequested = currentLoop;
            }
        }
        uint16_t actualLoop = stepper->getLoopMode();
        if (mb.Hreg(22) != actualLoop) {
            mb.Hreg(22, actualLoop);
        }
        shadowLoopMode = actualLoop;
    } else {
        uint16_t actualLoop = stepper->getLoopMode();
        if (mb.Hreg(22) != actualLoop) {
            mb.Hreg(22, actualLoop);
        }
        shadowLoopMode = actualLoop;
    }

    const bool torqueMode = (stepper->mode == TORQUE) && stepper->torqueReady;

    // Cheap telemetry (no SPI): encoder angle and encoder RPM.
    writeFloatAt(0, stepper->encoder.getAngleMoved());
    writeFloatAt(4, stepper->encoder.getRPM());

    // SPI-backed / torque telemetry: refresh at 50 Hz
    uint32_t nowMs = millis();
    if (lastTelemetryMs == 0 || (uint32_t)(nowMs - lastTelemetryMs) >= 20) {
        lastTelemetryMs = nowMs;

        writeFloatAt(2, stepper->getDriverRPM());
        mb.Hreg(6, stepper->getMotorState() ? 1 : 0); // 0 = target reached, 1 = moving/not reached
        mb.Hreg(7, stepper->isStalled() ? 1 : 0);     // 1 = stalled

        if (torqueMode) {
            writeFloatAt(52, stepper->getPositionDeg());
            writeFloatAt(54, stepper->getTorque());
            writeFloatAt(56, stepper->getCurrentA());
            writeFloatAt(58, stepper->getFullScaleCurrentA());
            writeFloatAt(60, stepper->getEffectiveYieldBandDeg());
            writeFloatAt(62, stepper->torque.getTargetErrorDeg());
            writeFloatAt(64, stepper->torque.getVelocityDegPerSec());
            uint16_t status = 0;
            if (stepper->isTorqueReady()) status |= 0x0001;
            if (stepper->torque.isOutputsEnabled()) status |= 0x0002;
            if (stepper->torque.isPositionMode()) status |= 0x0004;
            if (stepper->isCurrentSaturated()) status |= 0x0008;
            if (stepper->isOvertempWarning()) status |= 0x0010;
            status |= ((uint16_t)stepper->getTorqueFault() << 8);
            mb.Hreg(66, status);
            mb.Hreg(67, (uint16_t)stepper->getTorqueFault());
            uint32_t ovr = stepper->getLoopOverrunCount();
            mb.Hreg(68, (ovr > 0xFFFFUL) ? 0xFFFFu : (uint16_t)ovr);
            mb.Hreg(69, (uint16_t)stepper->getElectricalCalibrationFault());
        } else {
            writeFloatAt(52, 0.0f);
            writeFloatAt(54, 0.0f);
            writeFloatAt(56, 0.0f);
            writeFloatAt(58, 0.0f);
            writeFloatAt(60, 0.0f);
            writeFloatAt(62, 0.0f);
            writeFloatAt(64, 0.0f);
            mb.Hreg(66, 0);
            mb.Hreg(67, (uint16_t)stepper->getTorqueFault());
            mb.Hreg(68, 0);
            mb.Hreg(69, (uint16_t)stepper->getElectricalCalibrationFault());
        }
    }

    // Brake mode register (16): apply on change.
    // 0 freewheel, 1 cool brake, 2 hard brake (standard driver modes),
    // 3 compliant stop/hold at current position (TORQUE-calibrated firmware).
    uint16_t brakeMode = mb.Hreg(16);
    if (brakeMode != shadowBrakeMode) {
        shadowBrakeMode = brakeMode;
        if (brakeMode == COMPLIANTBRAKE) {
            applyCompliantStop(stepper);
            opModeReg = mb.Hreg(17);
        } else if (brakeMode <= HARDBRAKE) {
            stepper->setBrakeMode((uint8_t)brakeMode);
        }
    }

    // Running current register (24): single integer percent, apply on change.
    uint16_t runCurrent = mb.Hreg(24);
    if (runCurrent != shadowRunCurrent) {
        shadowRunCurrent = runCurrent;
        if (runCurrent <= 100 && !torqueMode) {
            stepper->setCurrent((double)runCurrent);
        }
    }

    // Max acceleration (registers 18/19): float, revolutions/s^2
    // -> fullsteps/s^2 (the pre-existing Modbus/ESPHome contract).
    float maxAccel = readFloatAt(18);
    if (isValidFloat(maxAccel) && maxAccel > 0.0f) {
        if (maxAccel > 1.0e6f) {
            maxAccel = 1.0e6f;
        }
        if (maxAccel != shadowMaxAccel) {
            shadowMaxAccel = maxAccel;
            float stepsAcc = maxAccel * (float)stepper->fullSteps;
            stepper->setMaxAcceleration(stepsAcc);
            stepper->setMaxDeceleration(stepsAcc);
        }
    }

    // Max velocity (registers 20/21): float, RPM -> fullsteps/s.
    float maxSpeed = readFloatAt(20);
    if (isValidFloat(maxSpeed) && maxSpeed > 0.0f) {
        if (maxSpeed > 1.0e6f) {
            maxSpeed = 1.0e6f;
        }
        if (maxSpeed != shadowMaxVelocity) {
            shadowMaxVelocity = maxSpeed;
            float stepsSpeed = maxSpeed * (float)stepper->fullSteps / 60.0f;
            stepper->setMaxVelocity(stepsSpeed);
        }
    }

    // --- Compliant position / torque profile (TORQUE mode only) ---
    float compliance = readFloatAt(30);
    if (isValidFloat(compliance) && compliance != shadowCompliance) {
        shadowCompliance = compliance;
        if (torqueMode) {
            stepper->setComplianceTorque(compliance);
        }
    }
    float torqueLimit = readFloatAt(32);
    if (isValidFloat(torqueLimit) && torqueLimit != shadowTorqueLimit) {
        shadowTorqueLimit = torqueLimit;
        if (torqueMode) {
            stepper->setTorqueLimit(torqueLimit);
        }
    }
    float yieldBand = readFloatAt(34);
    if (isValidFloat(yieldBand) && yieldBand > 0.0f && yieldBand != shadowYieldBand) {
        shadowYieldBand = yieldBand;
        if (torqueMode) {
            stepper->setTorqueYieldBand(yieldBand);
        }
    }
    uint16_t response = mb.Hreg(36);
    if (response != shadowResponse) {
        shadowResponse = response;
        if (torqueMode && response >= 1 && response <= 5) {
            stepper->setResponse((uint8_t)response);
            // Preset changed the automatic gains: mirror them back so the
            // manual-gain registers stay consistent.
            writeFloatAt(37, stepper->torque.getPositionKp());
            writeFloatAt(39, stepper->torque.getPositionKd());
            writeFloatAt(41, stepper->torque.getPositionKi());
            shadowKp = stepper->torque.getPositionKp();
            shadowKd = stepper->torque.getPositionKd();
            shadowKi = stepper->torque.getPositionKi();
        }
    }
    float kp = readFloatAt(37);
    float kd = readFloatAt(39);
    float ki = readFloatAt(41);
    if (isValidFloat(kp) && isValidFloat(kd) && isValidFloat(ki) &&
        (kp != shadowKp || kd != shadowKd || ki != shadowKi)) {
        if (torqueMode) {
            stepper->setPositionGains(kp, kd, ki);
        }
        shadowKp = kp;
        shadowKd = kd;
        shadowKi = ki;
        // Manual gains clear the automatic response preset.
        uint16_t level = torqueMode ? (uint16_t)stepper->torque.getResponseLevel() : 0;
        if (mb.Hreg(36) != level) {
            mb.Hreg(36, level);
        }
        shadowResponse = level;
    }
    float holdEnter = readFloatAt(43);
    float holdExit = readFloatAt(45);
    if (isValidFloat(holdEnter) && isValidFloat(holdExit) &&
        (holdEnter != shadowHoldEnter || holdExit != shadowHoldExit)) {
        shadowHoldEnter = holdEnter;
        shadowHoldExit = holdExit;
        if (torqueMode && holdEnter > 0.0f) {
            stepper->setHoldBand(holdEnter, holdExit);
        }
    }

    // One-shot command registers (write 1, auto-clear to 0).
    uint16_t zeroCmd = mb.Hreg(49);
    if (zeroCmd != shadowZeroCmd) {
        shadowZeroCmd = zeroCmd;
        if (zeroCmd != 0 && torqueMode) {
            stepper->zeroPosition();
            // Keep an active compliant-position target consistent with the new zero.
            writeFloatAt(8, 0.0f);
        }
        mb.Hreg(49, 0);
        shadowZeroCmd = 0;
    }
    uint16_t clearFaultCmd = mb.Hreg(51);
    if (clearFaultCmd != shadowClearFaultCmd) {
        shadowClearFaultCmd = clearFaultCmd;
        if (clearFaultCmd != 0 && torqueMode) {
            stepper->torque.clearFault();
        }
        mb.Hreg(51, 0);
        shadowClearFaultCmd = 0;
    }
    uint16_t compliantStopCmd = mb.Hreg(23);
    if (compliantStopCmd != shadowCompliantStopCmd) {
        shadowCompliantStopCmd = compliantStopCmd;
        if (compliantStopCmd != 0) {
            applyCompliantStop(stepper);
            opModeReg = mb.Hreg(17);
        }
        mb.Hreg(23, 0);
        shadowCompliantStopCmd = 0;
    }

    // Torque outputs enable register (50): 1 = outputs enabled, 0 = freewheel.
    uint16_t outputsCmd = mb.Hreg(50);
    if (outputsCmd != shadowOutputs) {
        if (torqueMode) {
            if (outputsCmd != 0) {
                stepper->enableTorqueOutputs();
            } else {
                stepper->freewheelTorque();
            }
        }
    }
    // Mirror the actual output state (also reflects trips/freewheel).
    {
        uint16_t outActual = (torqueMode && stepper->torque.isOutputsEnabled()) ? 1 : 0;
        if (mb.Hreg(50) != outActual) {
            mb.Hreg(50, outActual);
        }
        shadowOutputs = outActual;
    }

    if (dropinMode) {
        // DROPIN is controlled by the external STEP/DIR pins; ignore Modbus motion.
        return;
    }

    // Direct torque loop mode (3): registers 47/48 command the torque directly;
    // the motion operation mode is ignored until the loop mode is changed.
    if (stepper->getLoopMode() == LOOP_DIRECT_TORQUE) {
        if (torqueMode) {
            float torqueCmd = readFloatAt(47);
            if (isValidFloat(torqueCmd)) {
                stepper->setTorque(torqueCmd);
            }
        }
        previousMode = 0xFF;
        commandState = CMD_STATE_IDLE;
        return;
    }

    // Operation mode register (17): 0..4 valid, 0xFFFF / >4 = no motion command.
    uint16_t modeReg = opModeReg;
    if (modeReg > 4) {
        previousMode = 0xFF;
        commandState = CMD_STATE_IDLE;
        return;
    }
    uint8_t mode = (uint8_t)modeReg;
    if (mode == 4) {
        // Legacy direct-torque alias handled through loop mode above.
        previousMode = mode;
        commandState = CMD_STATE_IDLE;
        return;
    }

    if (mode != previousMode) {
        commandState = CMD_STATE_IDLE;
        absTargetValid = false;
        // Entering absolute-angle mode: stop any current motion and preload the
        // target with the current physical angle (opposite sign to the legacy
        // encoder angle-moved register) so the motor does not jump.
        if (mode == 0 && !dropinMode && !torqueMode) {
            stepper->stop(HARD);
            float currentAngle = stepper->closedLoopMeasuredInvert
                                     ? -stepper->encoder.getAngleMoved()
                                     : stepper->encoder.getAngleMoved();
            writeFloatAt(8, currentAngle);
        }
        previousMode = mode;
    }

    // Detect new commands for the command-based modes (2 and 3).
    bool hasNewCommand = false;
    uint8_t seqBase = (mode == 2) ? 0 : 2;
    uint16_t currentCmdHigh = mb.Hreg(regPairs[mode][0]);
    uint16_t currentCmdLow = mb.Hreg(regPairs[mode][1]);
    if (mode == 2 || mode == 3) {
        if (commandState == CMD_STATE_IDLE &&
            (currentCmdHigh != lastCommandSeq[seqBase] || currentCmdLow != lastCommandSeq[seqBase + 1])) {
            lastCommandSeq[seqBase] = currentCmdHigh;
            lastCommandSeq[seqBase + 1] = currentCmdLow;
            hasNewCommand = true;
            commandState = CMD_STATE_EXECUTING;
            lastCommandTime = millis();
        }
    }

    float receivedValue = (mode == 4) ? readFloatAt(47) : registersToFloat(mode);

    switch (mode) {
        case 0: // absolute angle: continuous in TORQUE, change-triggered in open/closed loop
            if (isValidFloat(receivedValue)) {
                if (torqueMode) {
                    stepper->moveToAngle(receivedValue);
                } else if (!absTargetValid || receivedValue != lastAbsTarget) {
                    // One-shot absolute move. The angle reference follows the
                    // active shaft-direction convention (unified torque
                    // convention uses -encoder_angle_moved; standard
                    // orientation uses encoder_angle_moved).
                    lastAbsTarget = receivedValue;
                    absTargetValid = true;
                    float currentAngle = stepper->closedLoopMeasuredInvert
                                             ? -stepper->encoder.getAngleMoved()
                                             : stepper->encoder.getAngleMoved();
                    float delta = receivedValue - currentAngle;
                    if (fabsf(delta) > 0.001f) {
                        stepper->moveAngle(delta);
                    }
                }
            }
            break;

        case 1: // setRPM - continuous mode, validated float (clamped in library)
            if (isValidFloat(receivedValue)) {
                stepper->setRPM(receivedValue);
            }
            break;

        case 2: // moveSteps - new command executes once
            if (hasNewCommand && isValidFloat(receivedValue) && receivedValue != 0.0f) {
                if (receivedValue > 2.0e9f) receivedValue = 2.0e9f;
                if (receivedValue < -2.0e9f) receivedValue = -2.0e9f;
                stepper->moveSteps((int32_t)receivedValue);
            }
            if (commandState == CMD_STATE_EXECUTING) {
                if (stepper->getMotorState() == 0 || mb.Hreg(17) != 2) {
                    mb.Hreg(regPairs[2][0], 0);
                    mb.Hreg(regPairs[2][1], 0);
                    commandState = CMD_STATE_IDLE;
                }
                // Timeout protection - prevent infinite waiting (10 second timeout)
                if ((uint32_t)(millis() - lastCommandTime) > 10000UL) {
                    mb.Hreg(regPairs[2][0], 0);
                    mb.Hreg(regPairs[2][1], 0);
                    commandState = CMD_STATE_IDLE;
                }
            }
            break;

        case 3: // moveAngle - new command executes once
            if (hasNewCommand && isValidFloat(receivedValue) && receivedValue != 0.0f) {
                stepper->moveAngle(receivedValue);
            }
            if (commandState == CMD_STATE_EXECUTING) {
                if (stepper->getMotorState() == 0 || mb.Hreg(17) != 3) {
                    mb.Hreg(regPairs[3][0], 0);
                    mb.Hreg(regPairs[3][1], 0);
                    commandState = CMD_STATE_IDLE;
                }
                // Timeout protection - prevent infinite waiting (10 second timeout)
                if ((uint32_t)(millis() - lastCommandTime) > 10000UL) {
                    mb.Hreg(regPairs[3][0], 0);
                    mb.Hreg(regPairs[3][1], 0);
                    commandState = CMD_STATE_IDLE;
                }
            }
            break;

        case 4: // direct torque command (TORQUE mode only) - continuous
            if (torqueMode && isValidFloat(receivedValue)) {
                stepper->setTorque(receivedValue);
            }
            break;
    }
}

// Convert a float to two 16-bit registers (low word first, little-endian)
void ModbusUtils::floatToRegisters(float value, uint16_t *regs) {
    union {
        float f;
        uint16_t u[2];
    } data;
    data.f = value;
    regs[0] = data.u[0]; // Low part of the float
    regs[1] = data.u[1]; // High part of the float
}

void ModbusUtils::applyCompliantStop(UstepperS32 *stepper) {
    if (stepper == nullptr) {
        return;
    }
    if (!stepper->stopCompliant()) {
        return;
    }
    // stopCompliant leaves the drive in compliant loop mode holding the
    // current position. Sync the Modbus mirrors and switch Operation Mode to
    // Absolute Angle with the target at the held position so continuous mode
    // processing does not immediately resume an old command/target.
    uint16_t actualLoop = stepper->getLoopMode();
    if (mb.Hreg(22) != actualLoop) {
        mb.Hreg(22, actualLoop);
    }
    loopModeRequested = (uint8_t)actualLoop;
    shadowLoopMode = actualLoop;
    mb.Hreg(17, 0);
    writeFloatAt(8, stepper->torque.getTargetAngleDeg());
    previousMode = 0xFF;
    commandState = CMD_STATE_IDLE;
    absTargetValid = false;
}

float ModbusUtils::readFloatAt(uint16_t lowAddr) {
    union {
        uint16_t reg[2];
        float value;
    } converter;
    converter.reg[0] = mb.Hreg(lowAddr);      // Low word at lower address
    converter.reg[1] = mb.Hreg(lowAddr + 1);  // High word at address + 1
    return converter.value;
}

void ModbusUtils::writeFloatAt(uint16_t lowAddr, float value) {
    floatToRegisters(value, regs);
    mb.Hreg(lowAddr, regs[0]);
    mb.Hreg(lowAddr + 1, regs[1]);
}

// Convert two 16-bit registers of a command-mode pair to a float
float ModbusUtils::registersToFloat(uint8_t index) {
    union {
        uint16_t reg[2];
        float value;
    } converter;

    if (index >= 4) {
        return 0.0f;
    }
    converter.reg[1] = mb.Hreg(regPairs[index][0]); // High part
    converter.reg[0] = mb.Hreg(regPairs[index][1]); // Low part

    return converter.value;
}

// Check if a float value is valid (not NaN, not Inf, within reasonable range)
bool ModbusUtils::isValidFloat(float value) {
    // Check for NaN
    if (value != value) return false;
    
    // Check for infinity
    if (value == __builtin_inff() || value == -__builtin_inff()) return false;
    
    // Check for extremely large values that might indicate corruption
    if (value > 1e9f || value < -1e9f) return false;
    
    return true;
}
