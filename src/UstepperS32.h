
#ifndef _USTEPPER_STM_H_
#define _USTEPPER_STM_H_

#include <Arduino.h>
#include "HAL/spi.h"
#include "HAL/gpio.h"
#include "peripherals/TMC5130.h"
#include "peripherals/TLE5012B.h"
#include "peripherals/EncoderCalibration.h"
#include "control/TorqueController.h"
#include "HAL/timer.h"
#include "callbacks.h"
#include "utils/dropin.h"
#include "utils/ModbusUtils.h"

class UstepperS32;

#define FREEWHEELBRAKE 0 /**< Define label users can use as argument for setBrakeMode() function to specify freewheeling as brake mode. This will result in no holding torque at standstill */
#define COOLBRAKE 1		 /**< Define label users can use as argument for setBrakeMode() function to make the motor brake by shorting the two bottom FET's of the H-Bridge. This will provide less holding torque, but will significantly reduce driver heat */
#define HARDBRAKE 2		 /**< Define label users can use as argument for setBrakeMode() function to use full specified current for braking. This will provide high holding torque, but will make the driver (and motor) dissipate power*/
#define COMPLIANTBRAKE 3 /**< Stop and hold the current position with the compliant position loop (TORQUE-calibrated firmware). The shaft yields if external torque exceeds the compliance/global torque limit. */

#define CW 1  /**< Define label users can use as argument for runContinous() function to specify clockwise direction */
#define CCW 0 /**< Define label users can use as argument for runContinous() function to specify counterclockwise direction */

#define POSITION_REACHED 0x20 /**< Define label users can use as argument for getMotorState() function to check if target position has been reached*/
#define VELOCITY_REACHED 0x10 /**< Define label users can use as argument for getMotorState() function to check if target velocity has been reached */
#define STANDSTILL 0x08		  /**< Define label users can use as argument for getMotorState() function to check if motor is not currently running */
#define STALLGUARD2 0x04	  /**< Define label users can use as argument for getMotorState() function to check stallguard status */

#define HARD 0 /**< Define label users can use as argument for stop() function to specify that the motor should stop immediately (without decelerating) */
#define SOFT 1 /**< Define label users can use as argument for stop() function to specify that the motor should decelerate before stopping */

#define NORMAL 0	   /**< Value defining normal mode*/
#define DROPIN 1	   /**< Value defining dropin mode for 3d printer/CNC controller boards*/
#define CLOSEDLOOP 2   /**< Legacy closed-loop mode (deprecated: use TORQUE mode with the position API instead) */
#define TORQUE 3	   /**< Value defining encoder-based torque/servo control mode*/
#define PID CLOSEDLOOP /**< Value defining PID mode for normal library functions. only here for backwards compatibility*/

// Unified loop modes exposed through Modbus register 22 / ESPHome
#define LOOP_OPEN 0          /**< Open-loop standard step/direction control (NORMAL) */
#define LOOP_CLOSED 1        /**< Legacy closed-loop PID control (CLOSEDLOOP) */
#define LOOP_COMPLIANT 2     /**< Torque-mode closed-loop compliant position control */
#define LOOP_DIRECT_TORQUE 3 /**< Torque-mode direct torque control */

#define ACCELERATIONCONVERSION 0.0220 //1.0 / (DRIVERCLOCKFREQ*DRIVERCLOCKFREQ / (512*256) / 16777216) /**< page 74 datasheet*/
#define VELOCITYCONVERSION 1.677 //1.0 / (DRIVERCLOCKFREQ/2/8388608)   /**< page 74 datasheet*/

#ifdef __cplusplus
extern "C" {
#endif
	uint8_t getUstepperMode();
#ifdef __cplusplus
}
#endif

class UstepperS32
{
	friend class TMC5130;
	friend class TLE5012B;
	friend class Dropin;
	friend class ModbusUtils;
	friend class TorqueController;

  public:
	TLE5012B encoder;
	TMC5130 driver;
	Dropin dropin;
	ModbusUtils modbus;
	TorqueController torque;
	
	/**
	 * @brief	Constructor of uStepper class
	 */
	UstepperS32();
	/**
	 * @brief	Overloaded Constructor of uStepper class
	 */
	UstepperS32(float acceleration, float velocity);
	/**
	 * @brief      Initializes the different parts of the uStepper S object
	 *
	 *             This function initializes the different parts of the uStepper S
	 *             object, and should be called in the setup() function of the
	 *             arduino sketch. This function is needed as some things, like
	 *             the timer can not be setup in the constructor, since arduino
	 *             for some strange reason, resets a lot of the AVR registers
	 *             just before entering the setup() function.
	 *
	 * @param[in]  mode             	Default is normal mode. Pass the constant
	 *                              	"DROPIN" to configure the uStepper to act as
	 *                              	dropin compatible to the stepstick. Pass the
	 *                              	constant "PID", to enable closed loop feature for
	 *                              	regular movement functions, such as
	 *                              	moveSteps()
	 * @param[in]  stepsPerRevolution   Number of fullsteps per revolution
	 *
	 * @param[in]  pTerm            	The proportional coefficent of the DROPIN PID
	 *                              	controller
	 * @param[in]  iTerm            	The integral coefficent of the DROPIN PID
	 *                              	controller
	 * @param[in]  dTerm            	The differential coefficent of the DROPIN PID
	 *                              	controller
	 * @param[in]  dropinStepSize		number of steps per fullstep, send from
	 *									external dropin controller
	 * @param[in]  setHome          	When set to true, the encoder position is
	 *									Reset. When set to false, the encoder
	 *									position is not reset.
	 * @param[in]  invert           	Inverts the motor direction for dropin
	 *									feature. 0 = NOT invert, 1 = invert.
	 *									this has no effect for other modes than dropin
	 * @param[in]  runCurrent       	Sets the current (in percent) to use while motor is running.
	 * @param[in]  holdCurrent      	Sets the current (in percent) to use while motor is NOT running
	 */
	void setup(uint8_t mode = NORMAL,
			   uint16_t fullstepsPerRevolution = 200,
			   float pTerm = 10,
			   float iTerm = 0.2,
			   float dTerm = 0.0,
			   uint16_t dropinStepSize = 16,
			   bool setHome = true,
			   uint8_t invert = 0,
			   uint8_t runCurrent = 50,
			   uint8_t holdCurrent = 30);

	/**
	 * @brief      Get the active loop mode (LOOP_OPEN, LOOP_CLOSED,
	 *             LOOP_COMPLIANT or LOOP_DIRECT_TORQUE).
	 */
	uint8_t getLoopMode(void) const { return loopMode; }

	/**
	 * @brief      Switch the control loop at runtime.
	 *
	 *             Open/closed loop are always available (except in DROPIN).
	 *             Compliant and direct torque require a sketch that booted in
	 *             TORQUE mode so the electrical angle is calibrated
	 *             (torqueReady == true); otherwise the call returns false.
	 *
	 * @param[in]  newLoopMode  LOOP_OPEN, LOOP_CLOSED, LOOP_COMPLIANT or
	 *                          LOOP_DIRECT_TORQUE
	 * @return     true if the loop mode was applied
	 */
	bool setLoopMode(uint8_t newLoopMode);

	/**
	 * @brief      Set the velocity in rpm
	 *
	 *             This function lets the user set the velocity of the motor in rpm.
	 *             A negative value switches direction of the motor. Non-finite values are
	 *             treated as 0 and the magnitude is clamped to the signed
	 *             24-bit VACTUAL range.
	 *
	 * @param[in]  rpm  - The velocity in rotations per minute
	 */
	void setRPM(float rpm);

	/**
	 * @brief      Get the RPM from driver
	 *
	 *             This function returns the driver velocity of the motor
	 *
	 * @return     The velocity in rpm
	 */
	float getDriverRPM(void);

	/**
	 * @brief      Make the motor perform a predefined number of microsteps
	 *
	 *             This function makes the motor perform a predefined number of
	 *             steps, using the acceleration profile. The motor will accelerate
	 *             at the rate set by setMaxAcceleration(), decelerate at the rate set by setMaxDeceleration()
     *             and eventually reach the speed set by setMaxVelocity() function.
     *             The direction of rotation is set by the sign of the commanded microsteps to perform.
	 *
	 * @param[in]      microsteps -	Number of microsteps to be performed. an input value of
	 *								300 makes the motor go 300 microsteps in CW direction, and
	 *								an input value of -300 makes the motor move 300 microsteps
	 *								in CCW direction.
	 */
	void moveSteps(int32_t microsteps);

	/**
	 * @brief      	Makes the motor rotate a specific angle relative to the current position
	 *
	 *              This function makes the motor a rotate by a specific angle relative to
	 *			    the current position, using the acceleration profile. The motor will accelerate
	 *              at the rate set by setMaxAcceleration(), decelerate at the rate set by
	 *				setMaxDeceleration() and eventually reach the speed set
	 *              by setMaxVelocity() function. The direction of rotation
	 *              is set by the sign of the commanded angle to move
	 *
	 * @param[in]  	    angle     -	Angle to move. An input value of
	 *								300 makes the motor go 300 degrees in CW direction, and
	 *								an input value of -300 makes the motor move 300 degrees
	 *								in CCW direction.
	 */
	void moveAngle(float angle);

	/**
	 * @brief      	Makes the motor rotate to a specific absolute angle
	 *
	 *              This function makes the motor a rotate to a specific angle,
	 *			    using the acceleration profile. The motor will accelerate
	 *              at the rate set by setMaxAcceleration(), decelerate at the rate set by
	 *				setMaxDeceleration() and eventually reach the speed set
	 *              by setMaxVelocity() function. The direction of rotation
	 *              is set by the sign of the commanded angle to move
	 *
	 * @param[in]  	    angle     -	Angle to move to. An input value of
	 *								300 makes the motor go to absolute 300 degrees,
	 *								and an input value of -300 makes the motor move
	 *								to absolute -300 degrees.
	 */
	void moveToAngle(float angle);

	/**
	 * @brief      Get the current motor driver state
	 *
	 *				This function is used to check some internal status flags of the driver.
	 *				The argument is used to specify the flag to check
	 *
	 *	param[in]	statusType - status flag to check. Possible values:
	 *					POSITION_REACHED - has last commanded position been reached?
	 *					VELOCITY_REACHED - has last commanded velocity been reached?
	 *					STANDSTILL - Are the motor currently stopped?
	 *					STALLGUARD2 - Has the stallguard been trickered?
	 *
	 *
	 * @return     The angle moved.
	 */
	bool getMotorState(uint8_t statusType = POSITION_REACHED);

	/**
	 * @brief      Make the motor rotate continuously
	 *
	 *             This function makes the motor rotate continuously, using the
	 *             acceleration profile.
	 *
	 * @param[in]      dir   - Can be set to "CCW" or "CW" (without the quotes)
	 */
	void runContinous(bool dir);

	/**
	 * @brief      Get the angle moved from reference position in degrees
	 *
	 * @return     The angle moved in degrees.
	 */
	float angleMoved(void);

	/**
	 * @brief      Set motor output current.
	 *
	 *             This function allows the user to change the current setting of the motor driver.
	 *
	 * @param[in]      current  - Desired current in percent (0% - 100%)
	 */
	void setCurrent(double current);

	/**
	 * @brief      Set motor hold current.
	 *
	 *             This function allows the user to change the current setting of the motor driver.
	 *
	 * @param[in]      current  - Desired hold current in percent (0% - 100%)
	 */
	void setHoldCurrent(double current);

	/**
	 * @brief      Set the maximum acceleration of the stepper motor.
	 *
	 *             This function lets the user set the max acceleration used
	 *             by the stepper driver. Values that exceed the TMC5130 AMAX
	 *             register limit at the selected microstepping resolution are
	 *             clamped; use getMaxAcceleration() to read the applied value.
	 *
	 * @param[in]      acceleration  - Maximum acceleration in fullsteps/s^2
	 * @return     true if applied as requested, false if invalid or clamped
	 */
	bool setMaxAcceleration(float acceleration, bool applyToDriver = true);

	/**
	 * @brief      Set the maximum deceleration of the stepper motor.
	 *
	 *             Values that exceed the TMC5130 DMAX register limit at the
	 *             selected microstepping resolution are clamped; use
	 *             getMaxDeceleration() to read the applied value.
	 *
	 * @param[in]      deceleration  - Maximum deceleration in fullsteps/s^2
	 * @return     true if applied as requested, false if invalid or clamped
	 */
	bool setMaxDeceleration(float deceleration, bool applyToDriver = true);

	/**
	 * @brief      Set the maximum velocity of the stepper motor.
	 *
	 *             Values that exceed the TMC5130 VMAX register limit at the
	 *             selected microstepping resolution are clamped; use
	 *             getMaxVelocity() to read the applied value.
	 *
	 * @param[in]      velocity  - Maximum velocity in fullsteps/s
	 * @return     true if applied as requested, false if invalid or clamped
	 */
	bool setMaxVelocity(float velocity, bool applyToDriver = true);

	/** @brief Get the applied maximum acceleration in fullsteps/s^2. */
	float getMaxAcceleration(void) const;
	/** @brief Get the applied maximum deceleration in fullsteps/s^2. */
	float getMaxDeceleration(void) const;
	/** @brief Get the applied maximum velocity in fullsteps/s. */
	float getMaxVelocity(void) const;

	/**
	 * @brief      Enable TMC5130 StallGuard
	 *
	 *             	This function enables the builtin stallguard offered from TMC5130 stepper driver.
	 * 				The threshold should be tuned as to trigger stallguard before a step is lost.
	 *				Not available in TORQUE mode (ignored there: StallGuard would leave
	 *				direct-current mode); use encoder stall detection instead.
	 *
	 * @param	   threshold 	- stall sensitivity. A value between -64 and +63
	 * @param      stopOnStall  - should the driver automatic stop the motor on a stall
	 */
	void enableStallguard(int8_t threshold = 4, bool stopOnStall = false, float rpm = 10.0);

	/**
	 * @brief      	Disables the builtin stallguard offered from TMC5130, and reenables StealthChop.
	 */
	void disableStallguard(void);

	/**
	 * @brief      	Clear the stallguard, reenabling the motor to return to its previous operation.
	 */
	void clearStall(void);

	/**
	 * @brief      	This method returns a bool variable indicating wether the motor is stalled or not.
	 * 				Uses the default stallguard threshold, unless this has been changed by .enableStallguard().
	 *				Passive getter: returns false when StallGuard was not enabled
	 *				(does not reconfigure the driver).
	 *
	 * @return     	0 = not stalled, 1 = stalled
	 */
	bool isStalled(void);

	/**
	 * @brief      	This method returns a bool variable indicating wether the motor is stalled or not.
	 * 				The stallguard is sensitive to the speed of the motor, as the torque available is a
	 * 				function of the speed. Therefore, it is necessary to change the treshold according
	 * 				to the application. A higher treshold makes the stallguard less sensitive to external
	 * 				loads, meaning that, the higher the application speed, the higher the treshold has to
	 * 				be for the stall guard to perform well
	 *
	 * @param[in]   threshold  -  Threshold for stallguard. A value between -64 and +63
	 *
	 * @return     	0 = not stalled, 1 = stalled
	*/
	bool isStalled(int8_t threshold);

	/**
	 * @brief
	 *
	 * @param[in]   mode  -  this parameter specifies how the motor should brake during standstill.
	 * 				available modes:
	 * 				FREEWHEELBRAKE - This will result in no holding torque at standstill
	 *				COOLBRAKE 1 - This will make the motor brake by shorting the two bottom FET's of the H-Bridge. This will provide less holding torque, but will significantly reduce driver heat
	 *				HARDBRAKE 2 - This will make the motor brake by sending the full specified current through the coils. This will provide high holding torque, but will make the driver (and motor) dissipate power
	 *				COMPLIANTBRAKE 3 - Calls stopCompliant(): stop and hold the current position with the compliant position loop (TORQUE-calibrated firmware; yields above compliance limit). In TORQUE mode FREEWHEELBRAKE releases the outputs; COOLBRAKE/HARDBRAKE remain standard-driver only.
	 *
	 * @param[in]   brakeCurrent (optional) -  if HARDBRAKE is use as mode, this argument can set the current to use for braking (0-100% of 2A).
	 * 				If argument is not specified, the motor will brake with 25% of max current
	*/
	void setBrakeMode(uint8_t mode, float brakeCurrent = 25.0);

	/**
	 * @brief      	This method reenables the PID after being disabled.
	 *
	 */
	void enablePid(void);

	/**
	 * @brief      	This method disables the PID until calling enablePid.
	 *
	 */
	void disablePid(void);

	/**
	 * @brief      	This method reenables the closed loop mode after being disabled.
	 *
	 */
	void enableClosedLoop(void);

	/**
	 * @brief      	This method disables the closed loop mode until calling enableClosedLoop.
	 *
	 */
	void disableClosedLoop(void);

	/**
	 * @brief      	This method sets the control threshold for the closed loop position control in microsteps - i.e. it is the allowed control error. 10 microsteps is suitable in most applications.
	 *
	 */
	void setControlThreshold(float threshold);

	/**
	 * @brief      	Moves the motor to its physical limit, without limit switch
	 *
	 *              This function, makes the motor run continously, untill the
	 *				encoder detects a stall, at which point the motor is assumed
	 *				to be at it's limit.
	 *
	 * @param[in]  	dir  Direction to search for limit
	 *
	 * @param[in]   rpm   RPM of the motor while searching for limit
	 *
	 * @param[in]  	threshold  Sensitivity of stall detection (-64 to +63), low is more sensitive
	 *
	 * @param[in]  	Timeout in milliseconds to exit function if homing doesnt behave as expected
	 *
	 * @return 		Degrees turned from calling the function, till end was reached
	 */
	float moveToEnd(bool dir, float rpm = 40.0, int8_t threshold = 4, uint32_t timeOut = 100000);

	/**
	 * @brief      Stop the motor
	 *
	 *             	This function stops any ongoing motor movement. The "mode" argument
	 *				determines whether the motor should stop with or without
	 *				a deceleration phase
	 *
	 * @param      mode  -	can be set to "HARD" for no deceleration phase
	 *						or "SOFT" for deceleration phase.
	 	 *				In TORQUE mode stop() clears the torque command to 0 % and leaves
	 *				position mode (coils stay enabled with zero current vector). Use
	 *				freewheelTorque() to disable the driver outputs.
	 */
	void stop(bool mode = HARD);

	/**
	 * @brief      This method stops the motor and holds the current shaft
	 *             position with the compliant position loop (compliance /
	 *             global torque limits still apply; external torque above the
	 *             limit can back-drive the shaft).
	 *
	 *             Requires a TORQUE-calibrated sketch. If currently in
	 *             direct-torque or open/closed loop mode, it switches to the
	 *             compliant loop at the current position. If torque mode is not
	 *             calibrated it falls back to stop(HARD) and returns false.
	 *
	 * @return     true if compliant hold is active, false if fallback stop used
	 */
	bool stopCompliant(void);

	/**
	 * @brief      This method returns the current PID error
	 * @return     PID error (float)
	 */
	float getPidError(void); //*delete*/

	/**
	 * @brief      	This method is used to check the orientation of the motor connector.
	 *				Saves and restores the active mode/PID state; ignored in TORQUE
	 *				mode. Each test move is time-limited (5 s).
	 *
	 * @param[in]  	distance - the amount of degrees the motor shaft should rotate during orientation determination.
	 *
	 */

	void checkOrientation(float distance = 10);

	// ========== Torque / compliant position control (TORQUE mode) ==========

	/** Set the torque command in percent of rated torque (-100 .. +100). */
	void setTorque(float percent);

	/** Set the safety torque limit in percent of rated torque. */
	void setTorqueLimit(float percent);

	/** Set the maximum torque the position loop may apply (compliant hold).
	 *  This is a strict ceiling: the position policy is a spring inside the
	 *  yield band and a constant torque of this value outside it. */
	void setComplianceTorque(float percent);

	/** Set the yield band in mechanical degrees (spring transition width).
	 *  In automatic response mode the effective band is widened to
	 *  max(configured, T_limit/4.5 %/deg) for loop stability; in manual gain mode
	 *  it is max(T_limit/Kp, 0.02 deg). Use the torque controller's
	 *  getEffectiveYieldBandDeg() to read the effective value. */
	void setTorqueYieldBand(float degrees);

	/** Load/clear the full-revolution detent compensation table. */
	void setCoggingEntry(uint16_t index, int16_t value);
	void clearCoggingTable(void);
	void setCoggingTableValid(bool valid);
	void setCoggingScale(float scale);

	/** Zero coil currents and disable the driver outputs (high-Z). */
	void freewheelTorque(void);
	/** Re-enable the driver outputs with zero current after freewheelTorque(). */
	void enableTorqueOutputs(void);

	/** Set an absolute position reference in degrees (compliant position mode). */
	void setPosition(float degrees);

	/** Set the position loop gains (percent per degree, percent per deg/s, percent per deg*s). */
	void setPositionGains(float kp, float kd, float ki = 0);

	/** Enable or disable cogging feed-forward compensation. */
	void setCoggingComp(bool enable);

	/** Continuous Coulomb friction feed-forward inside the yield band. */
	void setStictionComp(float percent, float deadbandDeg = 0.1f, float rampDeg = 0.2f);

	/** Legacy quiet hold band (used only when precision trim is disabled):
	 *  zero drive inside enterDeg until |error| exceeds exitDeg. */
	void setHoldBand(float enterDeg, float exitDeg = -1.0f);

	/** Speed gates of the legacy quiet hold band in deg/s (enter: latch only
	 *  below, exit: unlatch above). Defaults: 5 deg/s enter, 10 deg/s exit. */
	void setHoldBandSpeed(float enterDegPerSec, float exitDegPerSec);

	/** Enable/disable precision trim near a settled reference. Enabled by
	 *  default: a bounded adaptive friction bias removes the last few encoder
	 *  counts without the zero-torque quiet-hold relay. Disabling restores the
	 *  legacy quiet-hold behaviour. */
	void setPrecisionTrim(bool enable);
	bool isPrecisionTrimEnabled(void) const { return torqueReady && torque.isTrimEnabled(); }

	/** Tune precision trim: deadband and restart hysteresis (deg), active
	 *  window around the reference (deg), minimum creep ramp (%/s) and bias
	 *  ceiling (% rated torque). */
	void setPrecisionTrimParams(float deadbandDeg, float exitDeg, float enterDeg,
								float rampPctPerSec, float maxPct);

	/** Run the cogging calibration routine (motor must be unloaded and in position mode). */
	bool calibrateCogging(void);

	/** Zero the reported position at the current shaft angle. */
	void zeroPosition(void);

	/** Set the motor rated torque (N.m) and rated current (A) used for the % mapping. */
	void setRatedTorqueCurrent(float ratedTorqueNm, float ratedCurrentA);

	/** Set the motor: rated torque (N.m), rated current (A) and optionally full steps/rev. */
	void setMotorParameters(float ratedTorqueNm, float ratedCurrentA, uint16_t fullSteps = 0);

	/** Select the position-response preset (1 = soft ... 5 = stiff). */
	void setResponse(uint8_t level);

	/** Change the number of full steps per revolution (e.g. 200 or 400). */
	void setFullSteps(uint16_t fullSteps);

	/**
	 * @brief Change the microstepping resolution (microsteps per full step).
	 *
	 * Valid values are 1, 2, 4, 8, 16, 32, 64, 128 and 256 (default 256).
	 * The preferred place is before setup(). It can also be called after
	 * setup() while the motor is stationary; in NORMAL/CLOSEDLOOP the
	 * position counters are rescaled and the ramp registers are reapplied.
	 * In DROPIN mode call it before setup() (the external step size must
	 * divide the configured microstepping resolution).
	 *
	 * @return true if applied, false for an unsupported resolution or if
	 *         the motor is not stationary / setup is not compatible.
	 */
	bool setMicrostepping(uint16_t microstepsPerFullStep);

	/** Get the configured microsteps per full step (default 256). */
	uint16_t getMicrostepping(void) const { return microSteps; }

	float getTorque(void);
	float getCurrentA(void);
	float getPositionDeg(void);
	uint32_t getLoopTimeUs(void);
	uint32_t getMaxLoopTimeUs(void);
	uint32_t getLoopOverrunCount(void);
	/** Effective yield band after the stability cap has been applied (deg). */
	float getEffectiveYieldBandDeg(void);
	/** Driver full-scale current at the configured IRUN/IHOLD (A RMS). */
	float getFullScaleCurrentA(void);
	/** True when the requested torque exceeds the driver's current capability. */
	bool isCurrentSaturated(void);
	/** True while the driver reports an overtemperature pre-warning (torque derated). */
	bool isOvertempWarning(void);
	/** Reason code of the last electrical calibration attempt (0 = OK,
	 *  1 encoder read, 2 equilibria ended on the same side, 3 moved less than
	 *  0.2 full step, 4 asymmetric +/-90 degree response). */
	uint8_t getElectricalCalibrationFault(void);
	int16_t getMSCURACT_A(void);
	int16_t getMSCURACT_B(void);
	uint16_t getMSCNT(void);
	bool isTorqueReady(void) const { return torqueReady; }
	uint8_t getTorqueFault(void) const { return torqueReady ? torque.getFault() : torqueFault; }

	// ========== Encoder Calibration API ==========

	/**
	 * @brief Run encoder calibration routine. Motor runs at constant speed
	 *        for multiple revolutions while sampling encoder vs driver position.
	 *        Blocking call, takes ~70-90 seconds depending on speed.
	 *        Not available in TORQUE mode (returns false).
	 * @param current Motor current in percent for calibration (default 30%).
	 * @return true if calibration succeeded and was saved to flash.
	 */
	bool calibrateEncoder(uint8_t current = 30);

	/**
	 * @brief Check if encoder calibration data exists in flash.
	 */
	bool isEncoderCalibrated(void);

	/**
	 * @brief Erase encoder calibration from flash (blocking, erases sector 5,
	 *        which stalls the CPU for 1.3-2.6 s).
	 *        In TORQUE mode the outputs are freewheeled first and the timer is
	 *        paused during the erase; call enableTorqueOutputs() afterwards.
	 */
	bool eraseEncoderCalibration(void);

  private:
	friend void mainTimerCallback();
	friend void dropInStepInputEXTI();
	friend void dropInDirInputEXTI();
	friend void dropInEnableInputEXTI();
	friend void closedLoopCallback();

	float stepTime;
	float rpmToVel;
	float velToRpm;

	/** This variable contains the maximum velocity, the motor is allowed to reach at any given point.
     *  The variable is in units of ( 1.0 / ( 2^24 * |f_CLK| ) ) * ( microsteps / second ).
     *  The user of the library can set this by use of the setMaxVelocity() function,
     *  which takes in values with units of ( fullsteps / s ). */
	float maxVelocity;

	/** These variables contain the maximum acceleration/deceleration in steps/s to be used. The
     *  The variables are in units of ( |f_CLK|^2 / 2^41 ) * ( microsteps / s^2 ).
	 *  can be set and read by the user of the library using the setMaxAcceleration() and setMaxDeceleration() functions,
     *  which take in values with units of ( fullsteps / s^2 ). */
	float maxAcceleration;
	float maxDeceleration;

	/** User-facing values in fullsteps/s and fullsteps/s^2 (used by torque mode). */
	float maxVelocityFPS = 100.0f;
	float maxAccelerationFPS2 = 2000.0f;
	float maxDecelerationFPS2 = 2000.0f;
	float positionThresholdDeg = 1.0f;

	/** Encoder linearization table. */
	EncoderCalibration encoderCalibration;
	bool torqueReady = false;
	uint8_t torqueFault = 0;
	volatile uint8_t loopMode = LOOP_OPEN;

	float rpmToVelocity;
	float angleToStep;

	uint16_t microSteps = 256;
	uint16_t fullSteps = 200;
	bool driverInitialized = false;

	/** Recompute all conversion factors from fullSteps and microSteps. */
	void updateConversionConstants(void);
	/** Recompute clamped driver ramp values from the user-facing limits. */
	void recalculateRampValues(void);
	/** Write the current max acceleration / deceleration registers. */
	void applyRampLimitsToDriver(void);

	float stepsPerSecondToRPM;
	float RPMToStepsPerSecond;
	/** This variable is used to indicate which mode the uStepper is
	* running in (Normal, dropin or pid)*/
	volatile uint8_t mode;
	bool brake;
	volatile bool pidDisabled;
	/** This variable sets the threshold for activating/deactivating closed loop position control - i.e. it is the allowed error in steps for the control**/
	volatile float controlThreshold = 10;
	/** This variable holds information on wether the motor is stalled or not.
	0 = OK, 1 = stalled */
	volatile bool stall;
	// SPI functions
	volatile float currentPidError;

	/** This variable holds the default stall threshold, but can be updated by the user. */
	int8_t stallThreshold = 4;

	/** RPM used when configuring StallGuard (for TCOOLTHRS). */
	float stallRpm = 10.0f;

	/** This variable hold the default state for Stallguard (stopOnStall) */
	bool stallStop = false;

	/** Flag to keep track of stallguard */
	bool stallEnabled = false;

	/** Flag to keep track of shaft direction setting */
	volatile bool shaftDir = 0;
	/** True once shaft direction was calibrated to the unified torque/Modbus
	 *  convention (positive steps increase raw angle / torque position). */
	bool shaftDirUnified = false;
	/** Closed-loop callback flips the encoder angle sign when the unified
	 *  direction convention (encoder angle-moved decreases for positive steps) is used. */
	volatile bool closedLoopMeasuredInvert = false;
	/** One-time tiny-move calibration of the unified shaft direction. */
	void calibrateUnifiedDirection(void);
	friend uint8_t getUstepperMode();
	friend void dropInHandler();
};

extern UstepperS32 *ptr;


#endif