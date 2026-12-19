#include "ModbusUtils.h"
#include "../UstepperS32.h" 

// ModbusRTU instance
ModbusRTU ModbusUtils::mb;

// Array to hold two 16-bit registers for float conversion
uint16_t ModbusUtils::regs[2];

// State tracking
uint8_t ModbusUtils::baseMode = NORMAL;
uint8_t ModbusUtils::previousMode = 0xFF;
uint8_t ModbusUtils::commandState = CMD_STATE_IDLE;
uint32_t ModbusUtils::lastCommandTime = 0;
uint16_t ModbusUtils::lastCommandSeq[4] = {0, 0, 0, 0};
bool ModbusUtils::initialized = false;

uint16_t ModbusUtils::shadowBrakeMode = 0;
uint16_t ModbusUtils::shadowLoopMode = 0;
uint16_t ModbusUtils::shadowRunCurrent = 0;
float ModbusUtils::shadowMaxAccel = 0.0f;
float ModbusUtils::shadowMaxVelocity = 0.0f;
uint32_t ModbusUtils::lastTelemetryMs = 0;

// Register pairs corresponding to each operation mode (high word, low word).
// 32-bit floats are stored little-endian word order: low word at the even address.
const uint8_t ModbusUtils::regPairs[10][2] = {
    {9, 8},   // moveToAngle: target angle (float)
    {11, 10}, // setRPM: target RPM (float)
    {13, 12}, // moveSteps: number of steps (float)
    {15, 14}, // moveAngle: relative angle (float)
    {19, 18}, // maxAcceleration (float, RPM/s)
    {21, 20}, // maxVelocity (float, RPM)
    {0, 0},   // reserved
    {0, 0},   // reserved
    {0, 0},   // reserved
    {0, 0}    // reserved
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

    // Add holding registers (0..28)
    for (uint8_t i = 0; i < 29; i++) {
        mb.addHreg(i, 0);
    }
    // Default operation mode: no motion command until the master writes one.
    mb.Hreg(17, 0xFFFF);

    baseMode = (stepper != nullptr) ? stepper->mode : (uint8_t)NORMAL;
    commandState = CMD_STATE_IDLE;
    previousMode = 0xFF;
    for (uint8_t i = 0; i < 4; i++) {
        lastCommandSeq[i] = 0;
    }
    // Shadow copies start equal to the current register content, so the first
    // handleModbus() call does not apply anything until a master writes a register.
    shadowBrakeMode = mb.Hreg(16);
    shadowLoopMode = mb.Hreg(22);
    shadowRunCurrent = mb.Hreg(24);
    shadowMaxAccel = registersToFloat(4);
    shadowMaxVelocity = registersToFloat(5);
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

    // Cheap telemetry (no SPI): encoder angle and encoder RPM.
    float angle = stepper->encoder.getAngleMoved();
    floatToRegisters(angle, regs);
    mb.Hreg(0, regs[0]); // Low part of the angle
    mb.Hreg(1, regs[1]); // High part of the angle

    float encoderSpeed = stepper->encoder.getRPM();
    floatToRegisters(encoderSpeed, regs);
    mb.Hreg(4, regs[0]); // Low part of the encoder RPM
    mb.Hreg(5, regs[1]); // High part of the encoder RPM

    // SPI-backed telemetry (driver RPM, motor state, stall state): refresh at 50 Hz
    uint32_t nowMs = millis();
    if (lastTelemetryMs == 0 || (uint32_t)(nowMs - lastTelemetryMs) >= 20) {
        lastTelemetryMs = nowMs;
        float speed = stepper->getDriverRPM();
        floatToRegisters(speed, regs);
        mb.Hreg(2, regs[0]); // Low part of the RPM
        mb.Hreg(3, regs[1]); // High part of the RPM

        mb.Hreg(6, stepper->getMotorState() ? 1 : 0); // 0 = target reached, 1 = moving/not reached
        mb.Hreg(7, stepper->isStalled() ? 1 : 0);     // 1 = stalled
    }

    const bool torqueMode = (stepper->mode == TORQUE) && stepper->torqueReady;
    const bool dropinMode = (baseMode == DROPIN) || (stepper->mode == DROPIN);
    const bool closedLoopAllowed = (baseMode == NORMAL || baseMode == CLOSEDLOOP) && !torqueMode && !dropinMode;

    // Brake mode register (16): apply only on change and only in non-torque modes.
    uint16_t brakeMode = mb.Hreg(16);
    if (brakeMode != shadowBrakeMode) {
        shadowBrakeMode = brakeMode;
        if (brakeMode <= 2 && !torqueMode) {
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

    // Max acceleration (registers 18/19): float, RPM/s -> fullsteps/s^2.
    float maxAccel = registersToFloat(4);
    if (isValidFloat(maxAccel) && maxAccel > 0.0f) {
        if (maxAccel > 1.0e6f) {
            maxAccel = 1.0e6f;
        }
        if (maxAccel != shadowMaxAccel) {
            shadowMaxAccel = maxAccel;
            float stepsAcc = maxAccel * (float)stepper->fullSteps / 60.0f;
            stepper->setMaxAcceleration(stepsAcc);
            stepper->setMaxDeceleration(stepsAcc);
        }
    }

    // Max velocity (registers 20/21): float, RPM -> fullsteps/s.
    float maxSpeed = registersToFloat(5);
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

    // Loop mode register (22): 0 = open loop / NORMAL, 1 = closed loop / CLOSEDLOOP.
    uint16_t loopModeReg = mb.Hreg(22);
    if (loopModeReg != shadowLoopMode) {
        shadowLoopMode = loopModeReg;
        if (closedLoopAllowed) {
            if (loopModeReg == 0) {
                stepper->disableClosedLoop();
            } else if (loopModeReg == 1) {
                stepper->enableClosedLoop();
            }
        }
    }
    // Mirror the actual loop state back to the register.
    uint16_t loopMirror = (stepper->mode == CLOSEDLOOP) ? 1 : 0;
    if (baseMode == TORQUE) {
        loopMirror = 1;
    }
    if (mb.Hreg(22) != loopMirror) {
        mb.Hreg(22, loopMirror);
    }
    shadowLoopMode = loopMirror;

    // Operation mode register (17): 0..3 valid, 0xFFFF / >3 = no motion command.
    uint16_t modeReg = mb.Hreg(17);
    if (modeReg > 3) {
        previousMode = 0xFF;
        commandState = CMD_STATE_IDLE;
        return;
    }
    uint8_t mode = (uint8_t)modeReg;

    // setRPM is not supported in TORQUE mode (the driver is in direct-current mode).
    if (torqueMode && mode == 1) {
        previousMode = mode;
        commandState = CMD_STATE_IDLE;
        return;
    }

    if (mode != previousMode) {
        commandState = CMD_STATE_IDLE;
        // Entering a command mode: whatever is currently in the command
        // registers is treated as "seen", so only registers written after the
        // mode selection count as a new command (no stale command execution).
        lastCommandSeq[0] = mb.Hreg(regPairs[2][0]);
        lastCommandSeq[1] = mb.Hreg(regPairs[2][1]);
        lastCommandSeq[2] = mb.Hreg(regPairs[3][0]);
        lastCommandSeq[3] = mb.Hreg(regPairs[3][1]);
        // Entering moveToAngle mode: stop any current motion and preload the
        // target with the current angle so the motor does not jump.
        if (mode == 0 && !dropinMode && !torqueMode) {
            stepper->stop(HARD);
            float currentAngle = stepper->encoder.getAngleMoved();
            floatToRegisters(currentAngle, regs);
            mb.Hreg(regPairs[0][1], regs[0]); // Low part
            mb.Hreg(regPairs[0][0], regs[1]); // High part
        }
        previousMode = mode;
    }

    if (dropinMode) {
        // DROPIN is controlled by the external STEP/DIR pins; ignore Modbus motion.
        return;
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

    float receivedValue = registersToFloat(mode);

    switch (mode) {
        case 0: // moveToAngle - continuous mode, apply every call (validated float)
            if (isValidFloat(receivedValue)) {
                stepper->moveToAngle(receivedValue);
            }
            break;

        case 1: // setRPM - continuous mode, apply every call (validated float, clamped in library)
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

// Convert two 16-bit registers to a float
float ModbusUtils::registersToFloat(uint8_t index) {
    union {
        uint16_t reg[2];
        float value;
    } converter;

    if (index >= 10) {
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
