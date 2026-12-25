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
bool ModbusUtils::freewheelActive = false;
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
    // Report torque support for a TORQUE sketch even when its boot electrical
    // calibration failed, so masters can show "calibration needed" (status
    // bit0/calibration fault) instead of silently falling back to a basic map.
    bool torqueCapable = (stepper != nullptr) && (stepper->mode == TORQUE);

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
    initExtended(stepper, torqueCapable);

    commandState = CMD_STATE_IDLE;
    previousMode = 0xFF;
    absTargetValid = false;
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
    }
    // Shadow copies start equal to the current register content, so the first
    // handleModbus() call does not apply anything until a master writes a register.
    shadowBrakeMode = mb.Hreg(16);
    freewheelActive = false;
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
        if (requested != currentLoop && homingRunning()) {
            // Homing owns the drive until it finishes or is aborted.
            loopModeRequested = currentLoop;
            requested = currentLoop;
        }
        if (requested != currentLoop) {
            if (stepper->setLoopMode(requested)) {
                previousMode = 0xFF;
                commandState = CMD_STATE_IDLE;
                // Hold the current shaft position when entering compliant
                // position control from open/closed loop (the two modes use
                // opposite angle sign conventions). resume() no longer
                // energises outputs automatically, so enable them here after
                // preloading the current position. Latched faults still refuse
                // the enable inside enableTorqueOutputs().
                if (requested == LOOP_COMPLIANT) {
                    float current = stepper->getPositionDeg();
                    stepper->setPosition(current);
                    writeFloatAt(8, current);
                    if (!stepper->torque.isOutputsEnabled()) {
                        // Immediate preload -> enable path: preserve the
                        // tracking just established by resume().
                        stepper->torque.enableOutputs();
                    }
                    if (stepper->torque.isOutputsEnabled()) freewheelActive = false;
                } else if (requested == LOOP_DIRECT_TORQUE) {
                    if (!stepper->torque.isOutputsEnabled()) {
                        stepper->enableTorqueOutputs(); // fresh tracking/reference
                    }
                    stepper->setTorque(0.0f);
                    if (stepper->torque.isOutputsEnabled()) freewheelActive = false;
                } else {
                    // Entering a step/driver loop from TORQUE: apply the
                    // configured Run current to both run and standstill (hold)
                    // current so Closed loop holds the shaft at standstill
                    // instead of inheriting the torque path's unused IHOLD=0.
                    uint16_t runPct = shadowRunCurrent;
                    if (runPct < 1 || runPct > 100) runPct = 40;
                    stepper->setCurrent((double)runPct);
                    stepper->setHoldCurrent((double)runPct);
                    freewheelActive = false;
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

    // Cheap telemetry (no SPI): encoder angle and encoder RPM. In the unified
    // (torque-calibrated) direction convention positive steps decrease the raw
    // encoder angle-moved, so mirror the sensor registers to keep them in the
    // same coordinate frame as target registers 8/14.
    if (stepper->closedLoopMeasuredInvert) {
        writeFloatAt(0, -stepper->encoder.getAngleMoved());
        writeFloatAt(4, -stepper->encoder.getRPM());
    } else {
        writeFloatAt(0, stepper->encoder.getAngleMoved());
        writeFloatAt(4, stepper->encoder.getRPM());
    }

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
            // Keep bit0 (torque ready) visible while the drive is in
            // open/closed loop: the sketch stays TORQUE-calibrated and the
            // GUI needs this to offer Compliant/Direct torque after switching back.
            mb.Hreg(66, stepper->isTorqueReady() ? 0x0001 : 0);
            mb.Hreg(67, (uint16_t)stepper->getTorqueFault());
            mb.Hreg(68, 0);
            mb.Hreg(69, (uint16_t)stepper->getElectricalCalibrationFault());
        }
    }

    // Brake mode register (16): apply on change.
    // 0 freewheel, 1 cool brake, 2 hard brake (standard driver modes),
    // 3 compliant stop/hold at current position (TORQUE-calibrated firmware).
    // Cool brake and Hard brake are step-driver modes and are not available in
    // Compliant or Direct torque. Hard brake always uses the Run current.
    uint16_t brakeMode = mb.Hreg(16);
    if (brakeMode != shadowBrakeMode) {
        shadowBrakeMode = brakeMode;
        if (homingRunning()) {
            abortHoming(stepper, MODBUS_RESULT_ABORTED);
        }
        if (brakeMode == COMPLIANTBRAKE) {
            applyBrakeStop(stepper);
            opModeReg = mb.Hreg(17);
        } else if (brakeMode <= HARDBRAKE) {
            if (brakeMode == HARDBRAKE) {
                stepper->setBrakeMode((uint8_t)brakeMode, (float)shadowRunCurrent);
            } else {
                stepper->setBrakeMode((uint8_t)brakeMode, (float)shadowRunCurrent);
            }
            if (brakeMode == FREEWHEELBRAKE) {
                freewheelActive = true;
            } else if (!(stepper->mode == TORQUE && stepper->torqueReady)) {
                // Cool/hard brake in the step/dir driver is an active brake.
                // In TORQUE modes these values are ignored, so preserve state.
                freewheelActive = false;
            }
        }
    }

    // Run current register (24): single integer percent, apply on change.
    // Hard brake uses the same current, so re-apply it when this changes.
    uint16_t runCurrent = mb.Hreg(24);
    if (runCurrent != shadowRunCurrent) {
        shadowRunCurrent = runCurrent;
        if (runCurrent <= 100 && !torqueMode) {
            stepper->setCurrent((double)runCurrent);
            if (shadowBrakeMode == HARDBRAKE) {
                stepper->setBrakeMode(HARDBRAKE, (float)runCurrent);
            }
        }
    }

    // Max acceleration (registers 18/19): float, revolutions/s^2
    // -> fullsteps/s^2 (the Modbus master contract).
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
            applyBrakeStop(stepper);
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
                // Establish outputs from a fresh tracking reference first, then
                // hold the actual current position (or zero torque) so stale
                // coordinates after a freewheel/fault can never cause a jump.
                stepper->enableTorqueOutputs();
                if (stepper->torque.isOutputsEnabled()) {
                    if (stepper->getLoopMode() == LOOP_COMPLIANT) {
                        float current = stepper->getPositionDeg();
                        stepper->setPosition(current);
                        writeFloatAt(8, current);
                    } else if (stepper->getLoopMode() == LOOP_DIRECT_TORQUE) {
                        stepper->setTorque(0.0f);
                    }
                    freewheelActive = false;
                }
            } else {
                stepper->freewheelTorque();
                freewheelActive = true;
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

    // Extended profile block: live target streaming, buffered trajectories and
    // locally evaluated inputs. It returns true while it owns motion, in which
    // case the legacy operation-mode processing below must not overwrite it.
    if (handleExtended(stepper, torqueMode, dropinMode)) {
        return;
    }
    opModeReg = mb.Hreg(17);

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
    float legacyMaxRpm = 500.0f;
    if (stepper->fullSteps > 0 && stepper->maxVelocityFPS > 0.0f) {
        legacyMaxRpm = stepper->maxVelocityFPS * 60.0f / (float)stepper->fullSteps;
    }

    switch (mode) {
        case 0: // absolute angle: continuous in TORQUE, change-triggered in open/closed loop
            if (isValidFloat(receivedValue)) {
                // Legacy absolute targets share the extended ±36000° bound.
                float target = receivedValue;
                if (target > 36000.0f) target = 36000.0f;
                if (target < -36000.0f) target = -36000.0f;
                if (torqueMode) {
                    stepper->moveToAngle(target);
                } else if (!absTargetValid || target != lastAbsTarget) {
                    // One-shot absolute move. The angle reference follows the
                    // active shaft-direction convention (unified torque
                    // convention uses -encoder_angle_moved; standard
                    // orientation uses encoder_angle_moved).
                    lastAbsTarget = target;
                    absTargetValid = true;
                    float currentAngle = stepper->closedLoopMeasuredInvert
                                             ? -stepper->encoder.getAngleMoved()
                                             : stepper->encoder.getAngleMoved();
                    float delta = target - currentAngle;
                    if (fabsf(delta) > 0.001f) {
                        stepper->moveAngle(delta);
                    }
                }
            }
            break;

        case 1: // setRPM - continuous mode, clamped to the configured maximum velocity
            if (isValidFloat(receivedValue)) {
                float rpm = receivedValue;
                if (rpm > legacyMaxRpm) rpm = legacyMaxRpm;
                if (rpm < -legacyMaxRpm) rpm = -legacyMaxRpm;
                stepper->setRPM(rpm);
            }
            break;

        case 2: // moveSteps - new command executes once
            if (hasNewCommand && isValidFloat(receivedValue) && receivedValue != 0.0f) {
                // ±5,000,000 microsteps avoids int32 overflow while covering
                // about ±97 turns at 256 microsteps (within the ±36000° bound).
                if (receivedValue > 5000000.0f) receivedValue = 5000000.0f;
                if (receivedValue < -5000000.0f) receivedValue = -5000000.0f;
                stepper->moveSteps((int32_t)receivedValue);
            }
            if (commandState == CMD_STATE_EXECUTING) {
                if (stepper->getMotorState() == 0 || mb.Hreg(17) != 2) {
                    mb.Hreg(regPairs[2][0], 0);
                    mb.Hreg(regPairs[2][1], 0);
                    // Zero the stored sequence too so repeating the same value
                    // after completion is detected as a new command.
                    lastCommandSeq[seqBase] = 0;
                    lastCommandSeq[seqBase + 1] = 0;
                    commandState = CMD_STATE_IDLE;
                }
                // Timeout protection - prevent infinite waiting (10 second timeout)
                if ((uint32_t)(millis() - lastCommandTime) > 10000UL) {
                    mb.Hreg(regPairs[2][0], 0);
                    mb.Hreg(regPairs[2][1], 0);
                    lastCommandSeq[seqBase] = 0;
                    lastCommandSeq[seqBase + 1] = 0;
                    commandState = CMD_STATE_IDLE;
                }
            }
            break;

        case 3: // moveAngle - new command executes once
            if (hasNewCommand && isValidFloat(receivedValue) && receivedValue != 0.0f) {
                float delta = receivedValue;
                if (delta > 36000.0f) delta = 36000.0f;
                if (delta < -36000.0f) delta = -36000.0f;
                stepper->moveAngle(delta);
            }
            if (commandState == CMD_STATE_EXECUTING) {
                if (stepper->getMotorState() == 0 || mb.Hreg(17) != 3) {
                    mb.Hreg(regPairs[3][0], 0);
                    mb.Hreg(regPairs[3][1], 0);
                    lastCommandSeq[seqBase] = 0;
                    lastCommandSeq[seqBase + 1] = 0;
                    commandState = CMD_STATE_IDLE;
                }
                // Timeout protection - prevent infinite waiting (10 second timeout)
                if ((uint32_t)(millis() - lastCommandTime) > 10000UL) {
                    mb.Hreg(regPairs[3][0], 0);
                    mb.Hreg(regPairs[3][1], 0);
                    lastCommandSeq[seqBase] = 0;
                    lastCommandSeq[seqBase + 1] = 0;
                    commandState = CMD_STATE_IDLE;
                }
            }
            break;

        case 4: // direct torque command (TORQUE mode only) - continuous
            if (torqueMode && isValidFloat(receivedValue)) {
                float torque = receivedValue;
                if (torque > 100.0f) torque = 100.0f;
                if (torque < -100.0f) torque = -100.0f;
                stepper->setTorque(torque);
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

void ModbusUtils::applyBrakeStop(UstepperS32 *stepper) {
    if (stepper == nullptr) {
        return;
    }
    // Any explicit stop also ends live streaming and trajectory playback so
    // they cannot resume on the next loop iteration.
    clearExtendedMotion(stepper);

    uint16_t brakeMode = mb.Hreg(16);
    if (brakeMode > COMPLIANTBRAKE) {
        brakeMode = COMPLIANTBRAKE;
    }
    const bool torqueMode = (stepper->mode == TORQUE) && stepper->torqueReady;

    if (torqueMode) {
        if (brakeMode == FREEWHEELBRAKE) {
            stepper->setBrakeMode(FREEWHEELBRAKE);
            freewheelActive = true;
        } else {
            // Compliant stop is the torque-mode stop/hold. Cool brake and
            // Hard brake are step-driver modes and are not available here.
            stepper->stopCompliant();
            freewheelActive = false;
        }
    } else {
        stepper->stop(HARD);
        // 0 freewheel, 1 cool, 2 hard (uses Run current), 3 compliant stop.
        stepper->setBrakeMode((uint8_t)brakeMode, (float)shadowRunCurrent);
        freewheelActive = (brakeMode == FREEWHEELBRAKE);
    }

    // Sync the mirrors and switch Operation Mode to Absolute Angle with the
    // target at the current position so legacy processing cannot resume an old
    // command/target.
    uint16_t actualLoop = stepper->getLoopMode();
    if (mb.Hreg(22) != actualLoop) {
        mb.Hreg(22, actualLoop);
    }
    loopModeRequested = (uint8_t)actualLoop;
    shadowLoopMode = actualLoop;
    mb.Hreg(17, 0);
    if (stepper->mode == TORQUE && stepper->torqueReady) {
        writeFloatAt(8, stepper->torque.getPositionDeg());
    } else {
        float currentAngle = stepper->closedLoopMeasuredInvert
                                 ? -stepper->encoder.getAngleMoved()
                                 : stepper->encoder.getAngleMoved();
        writeFloatAt(8, currentAngle);
        lastAbsTarget = currentAngle;
    }
    previousMode = 0xFF;
    commandState = CMD_STATE_IDLE;
    absTargetValid = false;
    // Stop also re-arms one-shot legacy commands so repeating the same value
    // after a stop works.
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
        mb.Hreg(12 + i, 0);
    }
}

// ---------------------------------------------------------------------------
// Extended profile (registers 70..127): streamed targets, buffered
// trajectories and local inputs. Kept in this file so the legacy register map
// and its state machine remain unchanged.
// ---------------------------------------------------------------------------
namespace {

struct ExtInputState {
    uint16_t cfgShadow = 0;
    uint16_t eventCounter = 0;
    bool stable = false;
    bool candidate = false;
    bool haveState = false;
    uint32_t changedAt = 0;
};

struct ExtState {
    bool initialized = false;

    // Live target stream
    uint16_t streamControlShadow = 0;
    uint16_t streamSeqShadow = 0;
    bool streamTargetValid = false;
    float streamTarget = 0.0f;
    bool streamActive = false;
    uint32_t streamLastMs = 0;
    uint32_t streamTimeoutMs = 300;
    uint16_t streamStatus = 0;
    uint16_t streamEpoch = 0;

    // Results
    uint16_t lastResult = 0;
    uint16_t lastOpcode = 0;

    // Inputs (D0, D1, D7, D8 on the S32 shield headers)
    ExtInputState inputs[MODBUS_INPUT_COUNT];
    bool gateClosed = false;
    bool holdLatched = false;

    // Non-blocking StallGuard homing (registers 80..87)
    uint16_t homingState = 0;      // 0 idle, 1 homing, 2 completed, 3 failed
    uint16_t homingResult = 0;
    uint16_t homingControlShadow = 0;
    uint8_t homingPrevLoop = LOOP_CLOSED;
    bool homingPrevOutputs = false;
    bool homingPrevStallWasEnabled = false;
    int8_t homingPrevStallThreshold = 4;
    bool homingPrevStallStop = false;
    float homingPrevStallRpm = 10.0f;
    int8_t homingStallThreshold = 4;
    bool homingStallStop = true;
    float homingStallRpm = 40.0f;
    uint32_t homingStartedMs = 0;
    uint32_t homingTimeoutMs = 60000;
    float homingRpm = 40.0f;
    bool homingArmed = false;
    bool homingDirCw = true;

    // Trajectory playback
    uint16_t trajState = 0;
    uint16_t trajTotal = 0;
    uint16_t trajConsumed = 0;
    uint16_t trajUnderruns = 0;
    uint16_t trajLastError = 0;
    uint16_t trajSampleMs = 50;
    float trajBuffer[MODBUS_TRAJ_CAPACITY];
    uint8_t trajHead = 0;
    uint8_t trajTail = 0;
    uint16_t trajCount = 0;
    uint16_t trajSampleSeqShadow = 0;
    bool trajHasPrev = false;
    bool trajHasNext = false;
    float trajPrev = 0.0f;
    float trajNext = 0.0f;
    uint32_t trajAccumMs = 0;
    uint32_t trajLastTickMs = 0;
    uint32_t trajLastApplyMs = 0;
};

ExtState ext;

const uint8_t kInputPins[MODBUS_INPUT_COUNT] = {0, 1, 7, 8};

inline void trajClearQueue() {
    ext.trajHead = 0;
    ext.trajTail = 0;
    ext.trajCount = 0;
    ext.trajHasNext = false;
}

inline void trajPush(float value) {
    if (ext.trajCount >= MODBUS_TRAJ_CAPACITY) {
        return;
    }
    ext.trajBuffer[ext.trajTail] = value;
    ext.trajTail = (uint8_t)((ext.trajTail + 1) % MODBUS_TRAJ_CAPACITY);
    ext.trajCount++;
}

inline bool trajPop(float &value) {
    if (ext.trajCount == 0) {
        return false;
    }
    value = ext.trajBuffer[ext.trajHead];
    ext.trajHead = (uint8_t)((ext.trajHead + 1) % MODBUS_TRAJ_CAPACITY);
    ext.trajCount--;
    return true;
}

inline bool trajPeek(float &value) {
    if (ext.trajCount == 0) {
        return false;
    }
    value = ext.trajBuffer[ext.trajHead];
    return true;
}

} // namespace

void ModbusUtils::initExtended(UstepperS32 *stepper, bool torqueCapable) {
    ext = ExtState{};

    for (uint16_t a = MODBUS_REG_PROFILE; a < MODBUS_REG_COUNT; a++) {
        mb.Hreg(a, 0);
    }

    uint16_t caps = MODBUS_CAP_STREAM | MODBUS_CAP_TRAJECTORY |
                    MODBUS_CAP_IO | MODBUS_CAP_STREAM_MODES | MODBUS_CAP_HOMING;
    if (torqueCapable) {
        caps |= MODBUS_CAP_TORQUE;
    }

    mb.Hreg(MODBUS_REG_PROFILE, MODBUS_PROFILE_VERSION);
    mb.Hreg(MODBUS_REG_CAPABILITIES, caps);
    mb.Hreg(MODBUS_REG_STREAM_STATUS, 0);
    mb.Hreg(MODBUS_REG_STREAM_EPOCH, 0);
    mb.Hreg(MODBUS_REG_LAST_RESULT, MODBUS_RESULT_OK);
    mb.Hreg(MODBUS_REG_LAST_OPCODE, 0);
    mb.Hreg(MODBUS_REG_INPUT_STATES, 0);
    mb.Hreg(MODBUS_REG_STREAM_TIMEOUT, (uint16_t)ext.streamTimeoutMs);
    // Homing defaults: 40 RPM, CW, threshold 4, 60 s timeout.
    writeFloatAt(MODBUS_REG_HOMING_VELOCITY, 40.0f);
    mb.Hreg(MODBUS_REG_HOMING_DIRECTION, CW);
    mb.Hreg(MODBUS_REG_HOMING_THRESHOLD, (uint16_t)(int16_t)4);
    mb.Hreg(MODBUS_REG_HOMING_TIMEOUT, 60);
    mb.Hreg(MODBUS_REG_HOMING_CONTROL, 0);
    mb.Hreg(MODBUS_REG_HOMING_STATE, 0);
    mb.Hreg(MODBUS_REG_HOMING_RESULT, MODBUS_RESULT_OK);
    for (uint8_t i = 0; i < MODBUS_INPUT_COUNT; i++) {
        mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2, 0);
        mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2 + 1, 0);
    }
    mb.Hreg(MODBUS_REG_TRAJ_STATE, 0);
    mb.Hreg(MODBUS_REG_TRAJ_FILL, 0);
    mb.Hreg(MODBUS_REG_TRAJ_CAPACITY, MODBUS_TRAJ_CAPACITY);
    mb.Hreg(MODBUS_REG_TRAJ_TOTAL, 0);
    mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, 0);
    mb.Hreg(MODBUS_REG_TRAJ_UNDERRUNS, 0);
    mb.Hreg(MODBUS_REG_TRAJ_LAST_ERROR, 0);
    mb.Hreg(MODBUS_REG_TRAJ_SAMPLE_MS, 50);

    ext.initialized = true;
}

void ModbusUtils::clearExtendedMotion(UstepperS32 *stepper) {
    if (homingRunning()) {
        abortHoming(stepper, MODBUS_RESULT_ABORTED);
    }
    ext.streamActive = false;
    ext.streamControlShadow = 0;
    ext.streamSeqShadow = 0;
    ext.streamTargetValid = false;
    ext.streamStatus = 0;

    ext.trajState = 0;
    ext.trajConsumed = 0;
    ext.trajHasPrev = false;
    ext.trajAccumMs = 0;
    trajClearQueue();

    mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
    mb.Hreg(MODBUS_REG_STREAM_STATUS, 0);
    mb.Hreg(MODBUS_REG_TRAJ_CONTROL, 0);
    mb.Hreg(MODBUS_REG_TRAJ_STATE, 0);
    mb.Hreg(MODBUS_REG_TRAJ_FILL, 0);
    mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, 0);
}

bool ModbusUtils::homingRunning() {
    return ext.homingState == 1;
}

void ModbusUtils::startHoming(UstepperS32 *stepper, uint32_t now) {
    if (stepper == nullptr || !ext.initialized) {
        return;
    }
    if (homingRunning()) {
        ext.homingState = 3;
        ext.homingResult = MODBUS_RESULT_BUSY;
        mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
        mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
        ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
        ext.lastResult = ext.homingResult;
        mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
        mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
        return;
    }

    float rpm = readFloatAt(MODBUS_REG_HOMING_VELOCITY);
    uint16_t direction = mb.Hreg(MODBUS_REG_HOMING_DIRECTION);
    int16_t threshold = (int16_t)mb.Hreg(MODBUS_REG_HOMING_THRESHOLD);
    uint16_t timeoutSec = mb.Hreg(MODBUS_REG_HOMING_TIMEOUT);
    bool valid = isValidFloat(rpm) && rpm >= 10.0f && rpm <= 1000.0f &&
                 direction <= 1 && threshold >= -64 && threshold <= 63 &&
                 timeoutSec >= 1 && timeoutSec <= 600;

    auto fail = [&](uint16_t result) {
        ext.homingState = 3;
        ext.homingResult = result;
        mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
        mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
        ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
        ext.lastResult = result;
        mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
        mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
    };

    if (!valid) {
        fail(MODBUS_RESULT_INVALID);
        return;
    }
    if (stepper->mode == DROPIN) {
        fail(MODBUS_RESULT_UNAVAILABLE);
        return;
    }

    // Remember the loop mode and torque output state so homing can restore
    // them afterwards. Compliant and Direct torque temporarily use Closed loop.
    ext.homingPrevLoop = stepper->getLoopMode();
    bool torqueMode = (stepper->mode == TORQUE) && stepper->torqueReady;
    ext.homingPrevOutputs = torqueMode ? stepper->torque.isOutputsEnabled() : false;

    // Any homing start ends live streams and trajectories first.
    clearExtendedMotion(stepper);

    if (ext.homingPrevLoop == LOOP_COMPLIANT || ext.homingPrevLoop == LOOP_DIRECT_TORQUE) {
        if (!stepper->setLoopMode(LOOP_CLOSED)) {
            fail(MODBUS_RESULT_UNAVAILABLE);
            return;
        }
    } else if (ext.homingPrevLoop != LOOP_OPEN && ext.homingPrevLoop != LOOP_CLOSED) {
        fail(MODBUS_RESULT_UNAVAILABLE);
        return;
    }

    // Make sure no old operation mode command can resume after homing.
    stepper->stop(HARD);
    mb.Hreg(17, 0);
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
        mb.Hreg(12 + i, 0);
    }
    previousMode = 0xFF;
    commandState = CMD_STATE_IDLE;
    absTargetValid = false;

    // Save the user's StallGuard configuration and configure homing directly
    // on the driver, like moveToEnd() does for sketch-based homing.
    ext.homingPrevStallWasEnabled = stepper->stallEnabled;
    ext.homingPrevStallThreshold = stepper->stallThreshold;
    ext.homingPrevStallStop = stepper->stallStop;
    ext.homingPrevStallRpm = stepper->stallRpm;
    ext.homingStallThreshold = (int8_t)threshold;
    ext.homingStallStop = true;
    ext.homingStallRpm = rpm;
    ext.homingRpm = rpm;
    ext.homingDirCw = (direction == CW);
    ext.homingStartedMs = now;
    ext.homingTimeoutMs = (uint32_t)timeoutSec * 1000UL;
    ext.homingArmed = false;

    ext.homingState = 1;
    ext.homingResult = MODBUS_RESULT_OK;
    mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
    mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
    ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
    ext.lastResult = MODBUS_RESULT_OK;
    mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
    mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);

    // Start the search speed now; StallGuard is armed after 100 ms so the
    // initial acceleration cannot look like a stall.
    stepper->setRPM(ext.homingDirCw ? ext.homingRpm : -ext.homingRpm);
}

void ModbusUtils::updateHoming(UstepperS32 *stepper, uint32_t now) {
    if (!homingRunning() || stepper == nullptr) {
        return;
    }
    if ((uint32_t)(now - ext.homingStartedMs) >= ext.homingTimeoutMs) {
        finishHoming(stepper, false, MODBUS_RESULT_TIMEOUT);
        return;
    }
    if (!ext.homingArmed) {
        if ((uint32_t)(now - ext.homingStartedMs) < 100) {
            return;
        }
        stepper->enableStallguard(ext.homingStallThreshold, true, ext.homingStallRpm);
        ext.homingArmed = true;
        return;
    }
    if (stepper->isStalled()) {
        finishHoming(stepper, true, MODBUS_RESULT_OK);
    }
}

void ModbusUtils::finishHoming(UstepperS32 *stepper, bool completed, uint16_t result) {
    if (stepper == nullptr) {
        return;
    }
    const uint8_t prevLoop = ext.homingPrevLoop;
    const bool prevOutputs = ext.homingPrevOutputs;

    stepper->setRPM(0);
    stepper->stop(HARD);
    stepper->clearStall();
    stepper->disableStallguard();
    if (ext.homingPrevStallWasEnabled) {
        stepper->enableStallguard(ext.homingPrevStallThreshold, ext.homingPrevStallStop, ext.homingPrevStallRpm);
    }
    stepper->stallThreshold = ext.homingPrevStallThreshold;
    stepper->stallStop = ext.homingPrevStallStop;
    stepper->stallRpm = ext.homingPrevStallRpm;
    stepper->stallEnabled = ext.homingPrevStallWasEnabled;
    ext.homingArmed = false;

    if (completed) {
        stepper->encoder.setHome();
    }

    ext.homingState = completed ? 2 : 3;
    ext.homingResult = result;
    uint16_t finalResult = result;
    freewheelActive = false;

    if (prevLoop == LOOP_COMPLIANT || prevLoop == LOOP_DIRECT_TORQUE) {
        if (stepper->setLoopMode(prevLoop)) {
            if (completed) {
                stepper->zeroPosition();
                stepper->setPosition(0.0f);
            }
            if (prevOutputs) {
                stepper->enableTorqueOutputs();
                if (completed) {
                    stepper->setPosition(0.0f);
                } else {
                    stepper->setPosition(stepper->getPositionDeg());
                }
                if (prevLoop == LOOP_DIRECT_TORQUE) {
                    stepper->setTorque(0.0f);
                }
                freewheelActive = false;
            } else {
                stepper->freewheelTorque();
                freewheelActive = true;
            }
            float target = stepper->getPositionDeg();
            if (completed) {
                target = 0.0f;
            }
            writeFloatAt(8, target);
            lastAbsTarget = target;
        } else if (completed) {
            finalResult = MODBUS_RESULT_UNAVAILABLE;
            ext.homingState = 3;
            ext.homingResult = finalResult;
        }
    } else {
        float currentAngle = stepper->closedLoopMeasuredInvert
                                 ? -stepper->encoder.getAngleMoved()
                                 : stepper->encoder.getAngleMoved();
        if (completed) {
            currentAngle = 0.0f;
        }
        writeFloatAt(8, currentAngle);
        lastAbsTarget = currentAngle;
    }

    // Homing ends in a clean stopped state. Clear legacy commands/targets so
    // an old speed or move command cannot resume.
    mb.Hreg(17, 0);
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
        mb.Hreg(12 + i, 0);
    }
    previousMode = 0xFF;
    commandState = CMD_STATE_IDLE;
    absTargetValid = false;

    uint16_t actualLoop = stepper->getLoopMode();
    if (mb.Hreg(22) != actualLoop) {
        mb.Hreg(22, actualLoop);
    }
    loopModeRequested = (uint8_t)actualLoop;
    shadowLoopMode = actualLoop;
    mb.Hreg(MODBUS_REG_HOMING_CONTROL, 0);
    mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
    mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
    ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
    ext.lastResult = finalResult;
    mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
    mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
}

void ModbusUtils::abortHoming(UstepperS32 *stepper, uint16_t result) {
    if (!homingRunning()) {
        return;
    }
    finishHoming(stepper, false, result);
}

bool ModbusUtils::handleExtended(UstepperS32 *stepper, bool torqueMode, bool dropinMode) {
    if (!ext.initialized || stepper == nullptr || dropinMode) {
        return false;
    }

    const uint32_t now = millis();

    // Stop streaming/playback first, then stop using the selected brake mode.
    // An explicit freewheel (Freewheel button, brake mode 0 or outputs-off)
    // must never be re-energised by a watchdog or input hold.
    auto stopAndHold = [&]() {
        const bool outputsReleased = (stepper->mode == TORQUE) && stepper->torqueReady &&
                                     !stepper->torque.isOutputsEnabled();
        if (freewheelActive || outputsReleased) {
            clearExtendedMotion(stepper);
            mb.Hreg(17, 0);
            if (stepper->mode == TORQUE && stepper->torqueReady) {
                stepper->setBrakeMode(FREEWHEELBRAKE);
                writeFloatAt(8, stepper->torque.getPositionDeg());
                freewheelActive = true;
            } else {
                stepper->stop(FREEWHEELBRAKE);
                stepper->setBrakeMode(FREEWHEELBRAKE, (float)shadowRunCurrent);
                freewheelActive = true;
                float currentAngle = stepper->closedLoopMeasuredInvert
                                         ? -stepper->encoder.getAngleMoved()
                                         : stepper->encoder.getAngleMoved();
                writeFloatAt(8, currentAngle);
                lastAbsTarget = currentAngle;
            }
        } else {
            applyBrakeStop(stepper);
            mb.Hreg(17, 0);
        }
        previousMode = 0xFF;
        commandState = CMD_STATE_IDLE;
        absTargetValid = false;
    };

    auto applyPositionTarget = [&](float target) {
        if (isValidFloat(target)) {
            stepper->moveToAngle(target);
            // Keep the standard absolute-target register coherent with the
            // extended engine. In TORQUE mode the legacy mode-0 handler uses
            // register 8 continuously; without this, finishing a stream or
            // trajectory would snap back to the stale target.
            writeFloatAt(8, target);
        }
    };

    // --- Inputs are evaluated locally, independent of WiFi/Modbus polling. ---
    uint16_t inputMask = 0;
    bool gateNow = false;
    for (uint8_t i = 0; i < MODBUS_INPUT_COUNT; i++) {
        ExtInputState &in = ext.inputs[i];
        const uint16_t cfg = mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2);
        const bool enabled = (cfg & 0x0001) != 0;
        const bool activeLow = (cfg & 0x0002) != 0;
        const uint8_t action = (uint8_t)((cfg >> 2) & 0x07);
        const uint16_t debounce = (uint16_t)(cfg >> 7);

        if (cfg != in.cfgShadow) {
            in.cfgShadow = cfg;
            if (enabled) {
                // Active-low switches to GND need a pull-up. Active-high
                // inputs use a pull-down so an unconnected pin is inactive.
                pinMode(kInputPins[i], activeLow ? INPUT_PULLUP : INPUT_PULLDOWN);
            } else {
                pinMode(kInputPins[i], INPUT);
            }
            in.haveState = false;
        }

        if (!enabled) {
            in.stable = false;
            in.candidate = false;
            in.haveState = false;
            if (action == MODBUS_INPUT_ACTION_GATE) {
                // not counted below when disabled
            }
            continue;
        }

        const int level = digitalRead(kInputPins[i]);
        const bool active = activeLow ? (level == LOW) : (level == HIGH);

        if (!in.haveState) {
            in.haveState = true;
            in.stable = active;
            in.candidate = active;
            in.changedAt = now;
        } else if (active != in.candidate) {
            in.candidate = active;
            in.changedAt = now;
        }

        if (in.candidate != in.stable && (uint32_t)(now - in.changedAt) >= debounce) {
            const bool becameActive = in.candidate;
            in.stable = in.candidate;
            if (becameActive) {
                if (action == MODBUS_INPUT_ACTION_PAUSE ||
                    action == MODBUS_INPUT_ACTION_REPLAY) {
                    in.eventCounter++;
                    mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2 + 1, in.eventCounter);
                }
            }
        }

        if (in.stable) {
            inputMask |= (uint16_t)(1u << i);
        }
        if (action == MODBUS_INPUT_ACTION_GATE && !in.stable) {
            gateNow = true;
        }
    }
    mb.Hreg(MODBUS_REG_INPUT_STATES, inputMask);

    // --- Non-blocking StallGuard homing (registers 80..87). ---
    bool holdNow = false;
    for (uint8_t i = 0; i < MODBUS_INPUT_COUNT; i++) {
        const uint16_t cfg = mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2);
        if ((cfg & 0x0001) && (((cfg >> 2) & 0x07) == MODBUS_INPUT_ACTION_HOLD) &&
            ext.inputs[i].stable) {
            holdNow = true;
        }
    }
    uint16_t homeCtrl = mb.Hreg(MODBUS_REG_HOMING_CONTROL);
    if (homeCtrl != 0) {
        mb.Hreg(MODBUS_REG_HOMING_CONTROL, 0);
        if (homeCtrl == 1) {
            if (holdNow || gateNow) {
                ext.homingState = 3;
                ext.homingResult = holdNow ? MODBUS_RESULT_HOLD_ACTIVE : MODBUS_RESULT_GATE_CLOSED;
                mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
                mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
                ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
                ext.lastResult = ext.homingResult;
                mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
                mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
            } else {
                startHoming(stepper, now);
            }
        } else if (homeCtrl == 2) {
            abortHoming(stepper, MODBUS_RESULT_ABORTED);
        } else {
            ext.homingState = 3;
            ext.homingResult = MODBUS_RESULT_INVALID;
            mb.Hreg(MODBUS_REG_HOMING_STATE, ext.homingState);
            mb.Hreg(MODBUS_REG_HOMING_RESULT, ext.homingResult);
            ext.lastOpcode = MODBUS_EXT_OPCODE_HOMING;
            ext.lastResult = ext.homingResult;
            mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
            mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
        }
    }
    if (homingRunning()) {
        // Discard stream/trajectory commands while homing owns the drive.
        if (mb.Hreg(MODBUS_REG_STREAM_CONTROL) != 0) {
            mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
        }
        if (mb.Hreg(MODBUS_REG_TRAJ_CONTROL) != 0) {
            mb.Hreg(MODBUS_REG_TRAJ_CONTROL, 0);
        }
        if (mb.Hreg(17) != 0) {
            mb.Hreg(17, 0);
        }
        ext.holdLatched = holdNow;
        ext.gateClosed = gateNow;
        if (holdNow) {
            abortHoming(stepper, MODBUS_RESULT_HOLD_ACTIVE);
            stopAndHold();
            return true;
        }
        if (gateNow) {
            abortHoming(stepper, MODBUS_RESULT_GATE_CLOSED);
            stopAndHold();
            return true;
        }
        updateHoming(stepper, now);
        return true;
    }

    // Hold inputs latch while the contact is active. The latch starts on the
    // first active state (even if it was already closed when configured) and
    // blocks new streams/replays until the contact is released. The event
    // counter lets the ESP32 clear its local stream/playback ownership.
    if (holdNow && !ext.holdLatched) {
        stopAndHold();
        for (uint8_t i = 0; i < MODBUS_INPUT_COUNT; i++) {
            const uint16_t cfg = mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2);
            if ((cfg & 0x0001) && (((cfg >> 2) & 0x07) == MODBUS_INPUT_ACTION_HOLD) &&
                ext.inputs[i].stable) {
                ext.inputs[i].eventCounter++;
                mb.Hreg(MODBUS_REG_INPUT_BASE + i * 2 + 1, ext.inputs[i].eventCounter);
            }
        }
        ext.lastOpcode = MODBUS_EXT_OPCODE_INPUT;
        ext.lastResult = MODBUS_RESULT_OK;
        mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
        mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
    }
    ext.holdLatched = holdNow;

    if (gateNow && !ext.gateClosed) {
        stopAndHold();
        ext.lastOpcode = MODBUS_EXT_OPCODE_INPUT;
        ext.lastResult = MODBUS_RESULT_GATE_CLOSED;
        mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
        mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
    }
    ext.gateClosed = gateNow;

    // --- Live target stream (registers 100..104). ---
    uint16_t timeoutReg = mb.Hreg(MODBUS_REG_STREAM_TIMEOUT);
    if (timeoutReg < 50) {
        timeoutReg = 50;
    } else if (timeoutReg > 5000) {
        timeoutReg = 5000;
    }
    ext.streamTimeoutMs = timeoutReg;

    const uint16_t streamControl = mb.Hreg(MODBUS_REG_STREAM_CONTROL);
    if (streamControl != ext.streamControlShadow) {
        ext.streamControlShadow = streamControl;
        if (streamControl == 0) {
            if (ext.streamActive) {
                stopAndHold();
            }
            ext.streamStatus = 0;
            mb.Hreg(MODBUS_REG_STREAM_STATUS, 0);
        } else if (streamControl >= 1 && streamControl <= 3) {
            uint16_t reject = MODBUS_RESULT_OK;
            if (ext.holdLatched) {
                reject = MODBUS_RESULT_HOLD_ACTIVE;
            } else if (ext.gateClosed) {
                reject = MODBUS_RESULT_GATE_CLOSED;
            } else if (ext.trajState == 2 || ext.trajState == 3) {
                reject = MODBUS_RESULT_BUSY;
            } else if (streamControl == 3) {
                if (!torqueMode || stepper->getLoopMode() != LOOP_DIRECT_TORQUE) {
                    reject = MODBUS_RESULT_UNAVAILABLE;
                }
            } else if (stepper->getLoopMode() == LOOP_DIRECT_TORQUE) {
                reject = MODBUS_RESULT_UNAVAILABLE;
            }

            if (reject != MODBUS_RESULT_OK) {
                ext.streamActive = false;
                ext.streamStatus = 3;
                ext.lastOpcode = MODBUS_EXT_OPCODE_STREAM;
                ext.lastResult = reject;
                mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
                mb.Hreg(MODBUS_REG_STREAM_STATUS, 3);
                mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
                mb.Hreg(MODBUS_REG_LAST_RESULT, reject);
                ext.streamControlShadow = 0;
                ext.streamSeqShadow = mb.Hreg(MODBUS_REG_STREAM_SEQ);
            } else {
                // A stream takes over from an armed, not-yet-started job.
                if (ext.trajState == 1) {
                    ext.trajState = 0;
                    ext.trajConsumed = 0;
                    ext.trajHasPrev = false;
                    trajClearQueue();
                    mb.Hreg(MODBUS_REG_TRAJ_STATE, 0);
                    mb.Hreg(MODBUS_REG_TRAJ_FILL, 0);
                    mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, 0);
                }
                ext.streamActive = true;
                ext.streamStatus = 1;
                ext.streamLastMs = now;
                ext.streamSeqShadow = mb.Hreg(MODBUS_REG_STREAM_SEQ);
                ext.streamTargetValid = false;
                ext.streamEpoch++;
                ext.lastOpcode = MODBUS_EXT_OPCODE_STREAM;
                ext.lastResult = MODBUS_RESULT_OK;
                mb.Hreg(MODBUS_REG_STREAM_STATUS, 1);
                mb.Hreg(MODBUS_REG_STREAM_EPOCH, ext.streamEpoch);
                mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
                mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
                mb.Hreg(17, 0);
                previousMode = 0xFF;
                commandState = CMD_STATE_IDLE;
                absTargetValid = false;
            }
        } else {
            ext.streamActive = false;
            ext.streamStatus = 3;
            ext.lastOpcode = MODBUS_EXT_OPCODE_STREAM;
            ext.lastResult = MODBUS_RESULT_INVALID;
            mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
            mb.Hreg(MODBUS_REG_STREAM_STATUS, 3);
            mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
            mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
            ext.streamControlShadow = 0;
        }
    }

    if (ext.streamActive) {
        bool applyNow = false;
        const uint16_t seq = mb.Hreg(MODBUS_REG_STREAM_SEQ);
        if (seq != ext.streamSeqShadow) {
            ext.streamSeqShadow = seq;
            ext.streamLastMs = now;
            applyNow = true;
        }
        const float rawTarget = readFloatAt(MODBUS_REG_STREAM_TARGET);
        float maxRpm = 500.0f;
        if (stepper->fullSteps > 0 && stepper->maxVelocityFPS > 0.0f) {
            maxRpm = stepper->maxVelocityFPS * 60.0f / (float)stepper->fullSteps;
        }
        const bool targetFinite = isValidFloat(rawTarget);
        // Validate the target on every refresh, not only on the first value.
        // A NaN/Inf/out-of-range update must reject the stream instead of
        // silently re-applying the previous target.
        bool targetAcceptable = targetFinite;
        if (targetAcceptable) {
            if (streamControl == 1) {
                targetAcceptable = fabsf(rawTarget) <= 36000.0f;
            } else if (streamControl == 2) {
                targetAcceptable = fabsf(rawTarget) <= 1.0e6f;
            } else {
                targetAcceptable = fabsf(rawTarget) <= 100.0f;
            }
        }
        if (targetFinite && (!ext.streamTargetValid || rawTarget != ext.streamTarget)) {
            ext.streamTarget = rawTarget;
            ext.streamTargetValid = true;
            ext.streamLastMs = now;
            applyNow = true;
        }

        if (applyNow) {
            if (!targetAcceptable || !ext.streamTargetValid) {
                stopAndHold();
                ext.streamStatus = 3;
                ext.lastResult = MODBUS_RESULT_INVALID;
                mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
                mb.Hreg(MODBUS_REG_STREAM_STATUS, 3);
                mb.Hreg(MODBUS_REG_LAST_OPCODE, MODBUS_EXT_OPCODE_STREAM);
                mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
                ext.streamControlShadow = 0;
            } else if (streamControl == 2) {
                // setRPM() only clamps to the driver register range; enforce
                // the configured maximum velocity for external masters too.
                float rpm = ext.streamTarget;
                if (rpm > maxRpm) rpm = maxRpm;
                if (rpm < -maxRpm) rpm = -maxRpm;
                stepper->setRPM(rpm);
            } else if (streamControl == 3) {
                float torque = ext.streamTarget;
                if (torque > 100.0f) torque = 100.0f;
                if (torque < -100.0f) torque = -100.0f;
                stepper->setTorque(torque);
            } else {
                float position = ext.streamTarget;
                if (position > 36000.0f) position = 36000.0f;
                if (position < -36000.0f) position = -36000.0f;
                applyPositionTarget(position);
            }
        }

        if (ext.streamActive && (uint32_t)(now - ext.streamLastMs) > ext.streamTimeoutMs) {
            const bool wasPosition = (streamControl == 1);
            stopAndHold();
            ext.streamStatus = 2;
            ext.lastResult = MODBUS_RESULT_OK;
            mb.Hreg(MODBUS_REG_STREAM_CONTROL, 0);
            mb.Hreg(MODBUS_REG_STREAM_STATUS, 2);
            if (!wasPosition) {
                // Speed/torque automatically hold the current position.
            }
            ext.streamControlShadow = 0;
        }
    }

    // --- Buffered position trajectory (registers 110..123). ---
    uint16_t interval = mb.Hreg(MODBUS_REG_TRAJ_SAMPLE_MS);
    if (interval < 10) {
        interval = 10;
    } else if (interval > 1000) {
        interval = 1000;
    }
    ext.trajSampleMs = interval;

    auto setTrajError = [&](uint16_t result) {
        ext.lastOpcode = MODBUS_EXT_OPCODE_TRAJ;
        ext.lastResult = result;
        ext.trajLastError = result;
        mb.Hreg(MODBUS_REG_TRAJ_LAST_ERROR, ext.trajLastError);
        mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
        mb.Hreg(MODBUS_REG_LAST_RESULT, result);
    };

    const uint16_t trajCmd = mb.Hreg(MODBUS_REG_TRAJ_CONTROL);
    if (trajCmd != 0) {
        // Commands are one-shot; always clear the register.
        mb.Hreg(MODBUS_REG_TRAJ_CONTROL, 0);
        ext.trajLastTickMs = now;

        if (trajCmd == 1) { // arm / clear
            if (ext.streamActive) {
                setTrajError(MODBUS_RESULT_BUSY);
            } else {
                if (ext.trajState == 2 || ext.trajState == 3) {
                    stopAndHold();
                }
                ext.trajState = 1;
                ext.trajConsumed = 0;
                ext.trajUnderruns = 0;
                ext.trajAccumMs = 0;
                ext.trajHasPrev = false;
                ext.trajLastError = 0;
                // Start from the sequence currently in the write window so a
                // stale value from the previous job is never enqueued after arm.
                ext.trajSampleSeqShadow = mb.Hreg(MODBUS_REG_TRAJ_SAMPLE + 2);
                trajClearQueue();
                mb.Hreg(MODBUS_REG_TRAJ_TOTAL, 0);
                mb.Hreg(MODBUS_REG_TRAJ_STATE, 1);
                mb.Hreg(MODBUS_REG_TRAJ_FILL, 0);
                mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, 0);
                mb.Hreg(MODBUS_REG_TRAJ_UNDERRUNS, 0);
                mb.Hreg(MODBUS_REG_TRAJ_LAST_ERROR, 0);
                ext.lastOpcode = MODBUS_EXT_OPCODE_TRAJ;
                ext.lastResult = MODBUS_RESULT_OK;
                mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
                mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
                previousMode = 0xFF;
                commandState = CMD_STATE_IDLE;
                absTargetValid = false;
            }
        } else if (trajCmd == 2) { // start
            ext.trajTotal = mb.Hreg(MODBUS_REG_TRAJ_TOTAL);
            if (ext.streamActive) {
                setTrajError(MODBUS_RESULT_BUSY);
            } else if (ext.holdLatched) {
                setTrajError(MODBUS_RESULT_HOLD_ACTIVE);
            } else if (ext.gateClosed) {
                setTrajError(MODBUS_RESULT_GATE_CLOSED);
            } else if (stepper->getLoopMode() == LOOP_DIRECT_TORQUE) {
                setTrajError(MODBUS_RESULT_UNAVAILABLE);
            } else if (ext.trajState != 1 || ext.trajCount == 0 || ext.trajTotal == 0) {
                setTrajError(MODBUS_RESULT_INVALID);
            } else {
                ext.trajState = 2;
                ext.trajConsumed = 0;
                ext.trajAccumMs = 0;
                ext.trajHasPrev = false;
                ext.trajLastError = 0;
                mb.Hreg(17, 0);
                mb.Hreg(MODBUS_REG_TRAJ_STATE, 2);
                mb.Hreg(MODBUS_REG_TRAJ_LAST_ERROR, 0);
                ext.lastOpcode = MODBUS_EXT_OPCODE_TRAJ;
                ext.lastResult = MODBUS_RESULT_OK;
                mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
                mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
                previousMode = 0xFF;
                commandState = CMD_STATE_IDLE;
                absTargetValid = false;
                mb.Hreg(MODBUS_REG_TRAJ_CONTROL, 0);
            }
        } else if (trajCmd == 3) { // pause
            if (ext.trajState == 2) {
                ext.trajState = 3;
                mb.Hreg(MODBUS_REG_TRAJ_STATE, 3);
            } else {
                setTrajError(MODBUS_RESULT_INVALID);
            }
        } else if (trajCmd == 4) { // resume
            if (ext.trajState == 3) {
                ext.trajState = 2;
                mb.Hreg(MODBUS_REG_TRAJ_STATE, 2);
            } else {
                setTrajError(MODBUS_RESULT_INVALID);
            }
        } else if (trajCmd == 5) { // abort
            stopAndHold();
            ext.lastOpcode = MODBUS_EXT_OPCODE_TRAJ;
            ext.lastResult = MODBUS_RESULT_OK;
            mb.Hreg(MODBUS_REG_LAST_OPCODE, ext.lastOpcode);
            mb.Hreg(MODBUS_REG_LAST_RESULT, ext.lastResult);
        } else {
            setTrajError(MODBUS_RESULT_INVALID);
        }
    }

    // A sample is enqueued by writing 120..123 with a new sequence number.
    const uint16_t sampleSeq = mb.Hreg(MODBUS_REG_TRAJ_SAMPLE + 2);
    if (sampleSeq != ext.trajSampleSeqShadow) {
        ext.trajSampleSeqShadow = sampleSeq;
        // Samples may arrive while armed, playing or paused; the producer keeps
        // the look-ahead buffer topped up during playback.
        if ((ext.trajState == 1 || ext.trajState == 2 || ext.trajState == 3) &&
            ext.streamActive == false) {
            const float position = readFloatAt(MODBUS_REG_TRAJ_SAMPLE);
            if (isValidFloat(position) && fabsf(position) <= 36000.0f &&
                ext.trajCount < MODBUS_TRAJ_CAPACITY) {
                trajPush(position);
                mb.Hreg(MODBUS_REG_TRAJ_FILL, ext.trajCount);
            } else if (ext.trajCount >= MODBUS_TRAJ_CAPACITY) {
                setTrajError(MODBUS_RESULT_BUSY);
            } else {
                setTrajError(MODBUS_RESULT_INVALID);
            }
        }
    }

    // Completion/hold helper: keep the final target coherent with the legacy
    // mode-0 handler so completion does not trigger a preload stop(HARD) on
    // non-TORQUE firmware and does not snap back in TORQUE mode.
    auto finishTrajectory = [&](uint16_t newState, float target) {
        ext.trajState = newState;
        trajClearQueue();
        mb.Hreg(MODBUS_REG_TRAJ_FILL, 0);
        mb.Hreg(MODBUS_REG_TRAJ_STATE, newState);
        writeFloatAt(8, target);
        previousMode = 0; // mode 0 is already absolute target
        commandState = CMD_STATE_IDLE;
        absTargetValid = true;
        lastAbsTarget = target;
    };

    // Playback tick: interpolate only while playing; pause simply freezes it.
    if (ext.trajState == 2) {
        if (stepper->getLoopMode() == LOOP_DIRECT_TORQUE) {
            stopAndHold();
            ext.trajState = 6;
            mb.Hreg(MODBUS_REG_TRAJ_STATE, 6);
            setTrajError(MODBUS_RESULT_UNAVAILABLE);
        } else {
            uint32_t dt = (uint32_t)(now - ext.trajLastTickMs);
            ext.trajLastTickMs = now;
            if (dt > 1000) {
                dt = 1000;
            }

            auto applyAndMaybeThrottle = [&](float target, bool force) {
                if (force || (uint32_t)(now - ext.trajLastApplyMs) >= 20) {
                    applyPositionTarget(target);
                    ext.trajLastApplyMs = now;
                }
            };

            if (!ext.trajHasPrev) {
                if (ext.trajCount > 0) {
                    float first = 0.0f;
                    trajPop(first);
                    ext.trajPrev = first;
                    ext.trajHasPrev = true;
                    ext.trajConsumed = 1;
                    mb.Hreg(MODBUS_REG_TRAJ_FILL, ext.trajCount);
                    mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, ext.trajConsumed);
                    applyAndMaybeThrottle(first, true);
                    if (ext.trajTotal > 0 && ext.trajConsumed >= ext.trajTotal) {
                        finishTrajectory(4, ext.trajPrev);
                    }
                } else {
                    ext.trajState = 5;
                    ext.trajUnderruns++;
                    mb.Hreg(MODBUS_REG_TRAJ_STATE, 5);
                    mb.Hreg(MODBUS_REG_TRAJ_UNDERRUNS, ext.trajUnderruns);
                }
            } else {
                ext.trajAccumMs += dt;
                if (!ext.trajHasNext && trajPeek(ext.trajNext)) {
                    ext.trajHasNext = true;
                }
                if (ext.trajHasNext) {
                    float t = (float)ext.trajAccumMs / (float)interval;
                    if (t > 1.0f) t = 1.0f;
                    float target = ext.trajPrev + (ext.trajNext - ext.trajPrev) * t;
                    const bool boundary = (ext.trajAccumMs >= interval);
                    applyAndMaybeThrottle(target, boundary || t >= 1.0f);

                    if (boundary) {
                        float nextValue = ext.trajNext;
                        ext.trajPrev = nextValue;
                        ext.trajHasNext = false;
                        float popped = 0.0f;
                        trajPop(popped);
                        ext.trajConsumed++;
                        ext.trajAccumMs -= interval;
                        mb.Hreg(MODBUS_REG_TRAJ_FILL, ext.trajCount);
                        mb.Hreg(MODBUS_REG_TRAJ_CONSUMED, ext.trajConsumed);

                        if (ext.trajTotal > 0 && ext.trajConsumed >= ext.trajTotal) {
                            finishTrajectory(4, ext.trajPrev);
                        }
                    }
                } else if (ext.trajAccumMs >= interval) {
                    if (ext.trajTotal > 0 && ext.trajConsumed >= ext.trajTotal) {
                        finishTrajectory(4, ext.trajPrev);
                    } else {
                        // The next sample did not arrive in time: hold the last target.
                        ext.trajUnderruns++;
                        mb.Hreg(MODBUS_REG_TRAJ_UNDERRUNS, ext.trajUnderruns);
                        finishTrajectory(5, ext.trajPrev);
                    }
                }
            }
        }
    } else {
        ext.trajLastTickMs = now;
    }

    if (ext.trajState != 2 && ext.trajState != 3) {
        ext.trajLastTickMs = now;
    }

    return ext.streamActive || ext.trajState == 2 || ext.trajState == 3;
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
