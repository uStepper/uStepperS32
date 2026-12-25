#ifndef MODBUSUTILS_H
#define MODBUSUTILS_H

#include <ModbusRTU.h>
#include <Arduino.h>

// Forward declaration of UstepperS32 to avoid circular dependency
class UstepperS32;

// Conversion factor: Converts RPM to steps per second (legacy, 200 full steps).
#define RPMTOSTEPSS 200.0 / 60.0

// Number of holding registers exposed (addresses 0..MODBUS_REG_COUNT-1)
#define MODBUS_REG_COUNT 128

// Extended register block (profile version 2). All addresses are holding
// registers and use standard Modbus function codes 03/06/16. Registers 0..69
// are unchanged; masters that do not know these addresses can ignore them.
#define MODBUS_PROFILE_VERSION       2
#define MODBUS_REG_PROFILE           70  // read: profile version (2)
#define MODBUS_REG_CAPABILITIES      71  // read: capability bitmask
#define MODBUS_REG_STREAM_STATUS     72  // read: 0 idle, 1 active, 2 timeout, 3 rejected
#define MODBUS_REG_STREAM_EPOCH      73  // read: increments on each accepted start
#define MODBUS_REG_LAST_RESULT       74  // read: 0 ok, 1 invalid, 2 unavailable, 3 busy, 4 gate closed, 5 hold input active
#define MODBUS_REG_LAST_OPCODE       75  // read: last extension command/operation code
#define MODBUS_REG_INPUT_STATES      76  // read: debounced active levels, bit per input
#define MODBUS_REG_STREAM_TIMEOUT    78  // read/write: stream watchdog in ms (default 300)

#define MODBUS_CAP_TORQUE            0x0001
#define MODBUS_CAP_STREAM            0x0002
#define MODBUS_CAP_TRAJECTORY        0x0004
#define MODBUS_CAP_IO                0x0008
#define MODBUS_CAP_STREAM_MODES      0x0010

#define MODBUS_REG_INPUT_BASE        90  // 4 inputs: even = config, odd = event counter
#define MODBUS_INPUT_COUNT           4
// Input config bits: bit0 enable, bit1 active-low/pull-up, bits2..4 action
// (0 none, 1 local hold, 2 pause/resume event, 3 start/stop event, 4 gate),
// bits5..6 reserved/reserved, bits7..15 debounce ms.
#define MODBUS_INPUT_ACTION_NONE     0
#define MODBUS_INPUT_ACTION_HOLD     1
#define MODBUS_INPUT_ACTION_PAUSE    2
#define MODBUS_INPUT_ACTION_REPLAY   3
#define MODBUS_INPUT_ACTION_GATE     4

#define MODBUS_REG_STREAM_TARGET     100 // 100..101 float target (low word first)
#define MODBUS_REG_STREAM_CONTROL    102 // write: 0 stop, 1 position, 2 speed, 3 torque
#define MODBUS_REG_STREAM_SEQ        104 // write: increment on every stream update (watchdog heartbeat)

#define MODBUS_REG_TRAJ_CONTROL      110 // write: 1 arm/clear, 2 start, 3 pause, 4 resume, 5 abort
#define MODBUS_REG_TRAJ_STATE        111 // read: 0 idle, 1 armed, 2 playing, 3 paused, 4 completed, 5 underrun, 6 error
#define MODBUS_REG_TRAJ_FILL         112 // read: samples currently buffered
#define MODBUS_REG_TRAJ_CAPACITY     113 // read: sample capacity (128)
#define MODBUS_REG_TRAJ_TOTAL        114 // read/write: expected sample count
#define MODBUS_REG_TRAJ_CONSUMED     115 // read: samples consumed
#define MODBUS_REG_TRAJ_UNDERRUNS    116 // read: underrun count
#define MODBUS_REG_TRAJ_LAST_ERROR   117 // read: 0 ok, 1 invalid, 2 unavailable, 3 busy, 4 gate closed
#define MODBUS_REG_TRAJ_SAMPLE_MS    118 // read/write: sample interval in ms (default 50)
#define MODBUS_REG_TRAJ_SAMPLE       120 // 120..123: pos float low, pos float high, sequence, reserved
#define MODBUS_TRAJ_CAPACITY         128

// Non-blocking StallGuard homing (registers 80..87).
#define MODBUS_REG_HOMING_VELOCITY   80  // 80..81 read/write float RPM (10..1000)
#define MODBUS_REG_HOMING_DIRECTION  82  // read/write 0 = CCW, 1 = CW
#define MODBUS_REG_HOMING_THRESHOLD  83  // read/write signed int16 StallGuard threshold (-64..63)
#define MODBUS_REG_HOMING_TIMEOUT    84  // read/write timeout in seconds (1..600)
#define MODBUS_REG_HOMING_CONTROL    85  // write: 1 start, 2 abort; auto-clears to 0
#define MODBUS_REG_HOMING_STATE      86  // read: 0 idle, 1 homing, 2 completed, 3 failed
#define MODBUS_REG_HOMING_RESULT     87  // read: 0 ok, 1 invalid, 2 unavailable, 3 busy, 4 gate closed, 5 hold active, 6 aborted, 7 timeout

#define MODBUS_CAP_HOMING            0x0020

#define MODBUS_EXT_OPCODE_STREAM   1
#define MODBUS_EXT_OPCODE_TRAJ     2
#define MODBUS_EXT_OPCODE_INPUT    3
#define MODBUS_EXT_OPCODE_HOMING   4
#define MODBUS_RESULT_OK             0
#define MODBUS_RESULT_INVALID        1
#define MODBUS_RESULT_UNAVAILABLE    2
#define MODBUS_RESULT_BUSY           3
#define MODBUS_RESULT_GATE_CLOSED    4
#define MODBUS_RESULT_HOLD_ACTIVE    5
#define MODBUS_RESULT_ABORTED        6
#define MODBUS_RESULT_TIMEOUT        7

// Command state machine states
#define CMD_STATE_IDLE       0
#define CMD_STATE_EXECUTING  1

/**
 * @class ModbusUtils
 * @brief Utility class for handling Modbus communication and stepper motor control.
 *
 * Register map (holding registers, 16-bit). 32-bit floats are little-endian
 * word order: LOW word at the lower address, HIGH word at address+1
 * (the mapping also used by legacy ESPHome FP32_R masters).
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
 * 23      Command: stop and apply the selected Brake mode (write non-zero,
 *         auto-clears to 0)
 * 24      Run current (uint16, percent 0..100)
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
 *         2 equilibria on the same side, 3 moved less than 0.2 full step,
 *         4 asymmetric +/-90 degree response)
 *
 * Extended profile (version 2, registers 70..127):
 * 70      Profile version (2)
 * 71      Capability bitmask (0x0001 torque, 0x0002 stream, 0x0004 trajectory,
 *         0x0008 inputs, 0x0010 stream modes, 0x0020 homing)
 * 72..78  Stream status/epoch/result/opcode/input states/timeout
 * 80..81  Homing velocity (float RPM, 10..1000)
 * 82      Homing direction (0 = CCW, 1 = CW)
 * 83      Homing StallGuard threshold (signed int16, -64..63)
 * 84      Homing timeout in seconds (1..600)
 * 85      Homing command (write 1 = start, 2 = abort; auto-clears)
 * 86      Homing state (0 idle, 1 homing, 2 completed, 3 failed)
 * 87      Homing result (0 ok, 1 invalid, 2 unavailable, 3 busy,
 *         4 gate closed, 5 hold active, 6 aborted, 7 timeout)
 * 90..97  Input 0..3 config (even) and event counter (odd), D0/D1/D7/D8
 * 100..104 Stream target/control/sequence heartbeat
 * 110..118 Trajectory control/state/fill/capacity/total/consumed/underruns/
 *         error/interval
 * 120..123 Trajectory sample write window (position float32, sequence,
 *         reserved)
 *
 * Settings are applied only when their value changes. In DROPIN mode motion
 * commands and loop mode are ignored. In open/closed loop modes motion modes
 * 0..3 apply; in compliant mode 0..3 apply (speed is a compliant velocity
 * reference); in direct torque mode registers 47/48 command torque and motion
 * mode 17 is ignored. In torque mode brake mode 0 freewheels the outputs and
 * brake mode 3 performs a compliant stop/hold. Cool brake and Hard brake are
 * step-driver modes and are not available in Compliant or Direct torque.
 * Hard brake uses the current Run current (register 24). The Stop/Hold
 * command (register 23) applies the currently selected brake mode.
 */
class ModbusUtils {
public:
    /**
     * @brief Initializes Modbus communication.
     * @param stepper Reference to the UstepperS32 object.
     * @param id Modbus slave ID.
     * @param baud Baud rate for Modbus communication (must match the Modbus
     *             master; the uStepper S32 WiFi Shield unified firmware uses
     *             500000).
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
    static bool freewheelActive; ///< True after an explicit freewheel, cleared by output enable/stop.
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

    /** Stop with the selected brake mode and sync loop mode, operation mode and targets. */
    static void applyBrakeStop(UstepperS32 *stepper);

    /** Start/update/finish non-blocking homing (registers 80..87). */
    static void startHoming(UstepperS32 *stepper, uint32_t now);
    static void updateHoming(UstepperS32 *stepper, uint32_t now);
    static void finishHoming(UstepperS32 *stepper, bool completed, uint16_t result);
    static void abortHoming(UstepperS32 *stepper, uint16_t result);
    static bool homingRunning();

    /** Initialise the extended profile registers (70..127). */
    static void initExtended(UstepperS32 *stepper, bool torqueCapable);

    /** Process the extended profile block. Returns true while an extended
     *  stream or trajectory owns motion, so legacy mode handling is skipped. */
    static bool handleExtended(UstepperS32 *stepper, bool torqueMode, bool dropin);

    /** Clear live-stream and trajectory ownership (used by stop/hold paths). */
    static void clearExtendedMotion(UstepperS32 *stepper);
};

#endif // MODBUSUTILS_H
