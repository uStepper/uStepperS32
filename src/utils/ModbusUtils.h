#ifndef MODBUSUTILS_H
#define MODBUSUTILS_H

#include <ModbusRTU.h>
#include <Arduino.h>

// Forward declaration of UstepperS32 to avoid circular dependency
class UstepperS32;

// Conversion factor: Converts RPM to steps per second (legacy, 200 full steps).
#define RPMTOSTEPSS 200.0 / 60.0

// Command state machine states
#define CMD_STATE_IDLE       0
#define CMD_STATE_EXECUTING  1

/**
 * @class ModbusUtils
 * @brief Utility class for handling Modbus communication and stepper motor control.
 *
 * Register map (holding registers, 16-bit; 32-bit floats are little-endian
 * word order: LOW word at the lower address, HIGH word at address+1):
 *   0..1   Encoder angle moved (float, degrees, cumulative)
 *   2..3   Driver RPM (float, sign = direction)
 *   4..5   Encoder RPM (float, sign = direction)
 *   6      Motor state: 0 = target position reached, 1 = not reached/moving
 *   7      Stall status: 1 = stalled (only meaningful when StallGuard enabled)
 *   8..9   Target angle command (float, degrees) - Operation Mode 0
 *  10..11  Target RPM command (float, RPM) - Operation Mode 1
 *  12..13  Steps to move (float, microsteps) - Operation Mode 2
 *  14..15  Relative angle move (float, degrees) - Operation Mode 3
 *  16      Brake mode (0 = freewheel, 1 = cool brake, 2 = hard brake)
 *  17      Operation mode (0 = moveToAngle, 1 = setRPM, 2 = moveSteps,
 *          3 = moveAngle; 0xFFFF = no motion command)
 *  18..19  Max acceleration (float, RPM/s)
 *  20..21  Max velocity (float, RPM)
 *  22      Loop mode (0 = open loop / NORMAL, 1 = closed loop / CLOSEDLOOP)
 *  23      Reserved
 *  24      Running current (uint16, percent 0..100)
 *  25..28  Reserved
 *
 * Settings (16, 18..22, 24) are applied only when their value changes.
 * In DROPIN mode motion commands and loop mode are ignored. In TORQUE mode
 * brake/current/loop-mode writes are ignored (owned by the torque controller)
 * and Operation Mode 1 (setRPM) is rejected.
 */
class ModbusUtils {
public:
    /**
     * @brief Initializes Modbus communication.
     * @param stepper Reference to the UstepperS32 object.
     * @param id Modbus slave ID.
     * @param baud Baud rate for Modbus communication.
     * @param port Optional Stream to use instead of Serial2 (e.g. &Serial for
     *             USB CDC or another UART). The caller must call port->begin()
     *             itself when a custom port is passed. Modbus RTU defaults to
     *             Serial2 (pins D4/D5, PA2/PA3, TTL level; an external RS485
     *             transceiver is required for an RS485 bus).
     */
    static void modbusEnable(UstepperS32 *stepper, uint8_t id, uint32_t baud, Stream *port = nullptr);

    /**
     * @brief Handles Modbus communication and updates stepper motor control.
     * @param stepper Reference to the UstepperS32 object.
     */
    static void handleModbus(UstepperS32 *stepper);

private:
    static ModbusRTU mb; ///< ModbusRTU instance for handling Modbus communication.
    static uint16_t regs[2]; ///< Array to hold two 16-bit registers for float conversion.

    // State tracking for robust command handling
    static uint8_t baseMode;        ///< Mode configured by setup() (NORMAL/CLOSEDLOOP/DROPIN/TORQUE)
    static uint8_t previousMode;    ///< Previous Modbus operation mode for change detection
    static uint8_t commandState;    ///< Current command execution state
    static uint32_t lastCommandTime; ///< Timestamp of last command for timeout
    static uint16_t lastCommandSeq[4]; ///< Track command sequence per mode
    static bool initialized;

    // Shadow copies of config registers (applied only on change)
    static uint16_t shadowBrakeMode;
    static uint16_t shadowLoopMode;
    static uint16_t shadowRunCurrent;
    static float shadowMaxAccel;
    static float shadowMaxVelocity;
    static uint32_t lastTelemetryMs;

    /**
     * @brief Register pairs for Modbus communication.
     * Each pair represents two 16-bit Modbus holding registers used to store a 32-bit float value.
     * The first element in each pair is the HIGH register, the second is the LOW register.
     */
    static const uint8_t regPairs[10][2];

    /**
     * @brief Converts a float value to two 16-bit registers (low word first).
     */
    static void floatToRegisters(float value, uint16_t *regs);

    /**
     * @brief Converts two 16-bit registers to a float value.
     */
    static float registersToFloat(uint8_t index);
    
    /**
     * @brief Validates if a float value is valid (not NaN, not Inf, within reasonable range).
     */
    static bool isValidFloat(float value);
};

#endif // MODBUSUTILS_H
