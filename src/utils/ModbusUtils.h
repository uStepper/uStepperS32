#ifndef MODBUSUTILS_H
#define MODBUSUTILS_H

#include <ModbusRTU.h>
#include <Arduino.h>

// Forward declaration of UstepperS32 to avoid circular dependency
class UstepperS32;

// Conversion factor: Converts RPM to steps per second (legacy, 200 full steps).
#define RPMTOSTEPSS 200.0 / 60.0

// Number of holding registers exposed (addresses 0..MODBUS_REG_COUNT-1)
#define MODBUS_REG_COUNT 70

// Command state machine states
#define CMD_STATE_IDLE       0
#define CMD_STATE_EXECUTING  1

/**
 * @class ModbusUtils
 * @brief Utility class for handling Modbus communication and stepper motor control.
 *
 * Register map (holding registers, 16-bit). 32-bit floats are little-endian
 * word order: LOW word at the lower address, HIGH word at address+1
 * (ESPHome value_type FP32_R).
 *
 *  0..1   Encoder angle moved (float, degrees, cumulative)
 *  2..3   Driver RPM (float, sign = direction)
 *  4..5   Encoder RPM (float, sign = direction)
 *  6      Motor state: 0 = target position reached, 1 = not reached/moving
 *  7      Stall status: 1 = stalled (only meaningful when StallGuard enabled)
 *  8..9   Target angle / compliant position (float, degrees) - Operation Mode 0
 * 10..11  Target RPM command (float, RPM) - Operation Mode 1 (default 500)
 * 12..13  Steps to move (float, microsteps) - Operation Mode 2 (legacy)
 * 14..15  Relative angle move (float, degrees) - Operation Mode 3
 * 16      Brake mode (0 = freewheel, 1 = cool brake, 2 = hard brake,
 *         3 = compliant stop/hold at current position in TORQUE firmware)
 * 17      Operation mode (0 = absolute angle / compliant position target,
 *         1 = speed / setRPM, 2 = moveSteps (legacy), 3 = relative angle /
 *         moveAngle, 4 = direct torque (legacy alias); 0xFFFF = no motion
 *         command). Default 0.
 * 18..19  Max acceleration (float, revolutions/s^2)
 * 20..21  Max velocity (float, RPM)
 * 22      Loop mode (0 = open loop / NORMAL, 1 = closed loop / CLOSEDLOOP,
 *         2 = compliant position (TORQUE), 3 = direct torque (TORQUE)).
 *         Mirrors the active mode; switching 0/1 <-> 2/3 at runtime requires
 *         a TORQUE-calibrated firmware (otherwise 2/3 are rejected and the
 *         register reverts to 0/1).
 * 23      Command: compliant stop / hold current position (write non-zero,
 *         auto-clears to 0)
 * 24      Running current (uint16, percent 0..100)
 * 25..29  Reserved
 *
 * Compliant position / torque profile (TORQUE mode; writes ignored otherwise):
 * 30..31  Compliance torque limit (float, % of rated torque, 0..100)
 * 32..33  Global torque limit (float, % of rated torque, 0..100)
 * 34..35  Yield band (float, mechanical degrees)
 * 36      Response preset (uint16, 1..5; 0 = ignore/manual)
 * 37..38  Position loop Kp (float, %/deg)
 * 39..40  Position loop Kd (float, %/(deg/s))
 * 41..42  Position loop Ki (float, %/(deg*s)); writing any of 37..42 sets
 *         manual gains from the current values of all three registers
 * 43..44  Quiet hold band enter (float, degrees)
 * 45..46  Quiet hold band exit (float, degrees)
 * 47..48  Direct torque command (float, -100..100 %) - Loop Mode 3
 *         (Operation Mode 4 is accepted as a legacy alias)
 * 49      Command: zero position (write 1, auto-clears to 0)
 * 50      Torque outputs enable (0 = freewheel/high-Z, 1 = enabled); mirrored
 * 51      Command: clear torque fault (write 1, auto-clears to 0)
 * 52..53  Actual torque position (float, degrees)
 * 54..55  Net torque command (float, % of rated torque)
 * 56..57  Actual coil current (float, A RMS)
 * 58..59  Driver full-scale current at configured IRUN (float, A RMS)
 * 60..61  Effective yield band (float, degrees)
 * 62..63  Target position error (float, degrees)
 * 64..65  Position velocity (float, deg/s)
 * 66      Torque status word: bit0 torqueReady, bit1 outputsEnabled,
 *         bit2 positionMode, bit3 currentSaturated, bit4 otpw warning,
 *         bits 8..15 torque fault bits
 * 67      Torque fault bits (getTorqueFault: bit1 encoder, bit2 driver,
 *         bit4 otpw warning, bit8 runaway)
 * 68      Loop overrun count (uint16, saturating)
 * 69      Electrical calibration failure reason (0 = OK, 1 encoder read,
 *         2 sign test, 3 minimum move, 4 asymmetry)
 *
 * Settings are applied only when their value changes. In DROPIN mode motion
 * commands and loop mode are ignored. In open/closed loop modes motion modes
 * 0..3 apply; in compliant mode 0..3 apply (speed is a compliant velocity
 * reference); in direct torque mode registers 47/48 command torque and motion
 * mode 17 is ignored. In torque mode brake mode 0 freewheels the outputs and
 * brake mode 3 performs a compliant stop/hold; running-current and cool/hard
 * standstill brake writes remain ignored.
 */
class ModbusUtils {
public:
    /**
     * @brief Initializes Modbus communication.
     * @param stepper Reference to the UstepperS32 object.
     * @param id Modbus slave ID.
     * @param baud Baud rate for Modbus communication (must match the Modbus
     *             master; the uStepper WiFi shield ESPHome example uses 9600).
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
    static float lastAbsTarget;        ///< Last absolute-angle target applied (NORMAL/CLOSEDLOOP)
    static bool absTargetValid;        ///< True once lastAbsTarget has been applied

    // Shadow copies of config registers (applied only on change)
    static uint16_t shadowBrakeMode;
    static uint16_t shadowLoopMode;
    static uint8_t loopModeRequested; ///< Last loop mode requested by the master (0..3)
    static uint16_t shadowRunCurrent;
    static float shadowMaxAccel;
    static float shadowMaxVelocity;
    static float shadowCompliance;
    static float shadowTorqueLimit;
    static float shadowYieldBand;
    static uint16_t shadowResponse;
    static float shadowKp;
    static float shadowKd;
    static float shadowKi;
    static float shadowHoldEnter;
    static float shadowHoldExit;
    static uint16_t shadowOutputs;
    static uint16_t shadowZeroCmd;
    static uint16_t shadowCompliantStopCmd;
    static uint16_t shadowClearFaultCmd;
    static uint32_t lastTelemetryMs;

    /**
     * @brief Register pairs for the original command modes (high word, low word).
     */
    static const uint8_t regPairs[4][2];

    /**
     * @brief Converts a float value to two 16-bit registers (low word first).
     */
    static void floatToRegisters(float value, uint16_t *regs);

    /**
     * @brief Read a float32 (low word first) from two holding registers.
     */
    static float readFloatAt(uint16_t lowAddr);

    /**
     * @brief Write a float32 (low word first) into two holding registers.
     */
    static void writeFloatAt(uint16_t lowAddr, float value);

    /**
     * @brief Converts two 16-bit registers of a mode pair to a float value.
     */
    static float registersToFloat(uint8_t index);
    
    /**
     * @brief Validates if a float value is valid (not NaN, not Inf, within reasonable range).
     */
    static bool isValidFloat(float value);

    /** Execute compliant stop/hold and sync loop mode, operation mode and target registers. */
    static void applyCompliantStop(UstepperS32 *stepper);
};

#endif // MODBUSUTILS_H
