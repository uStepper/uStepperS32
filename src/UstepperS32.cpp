/********************************************************************************************
* 	 	File: 		uStepperS.cpp															*
*		Version:    2.3.0                                          						    *
*      	Date: 		December 27th, 2021  	                                    			*
*      	Authors: 	Thomas H?©rring Olsen                                   					*
*					Emil Jacobsen															*
*                                                   										*
*********************************************************************************************
*	(C) 2020																				*
*																							*
*	uStepper ApS																			*
*	www.ustepper.com 																		*
*	administration@ustepper.com 															*
*																							*
*	The code contained in this file is released under the following open source license:	*
*																							*
*			Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International			*
* 																							*
* 	The code in this file is provided without warranty of any kind - use at own risk!		*
* 	neither uStepper ApS nor the author, can be held responsible for any damage				*
* 	caused by the use of the code contained in this file ! 									*
*                                                                                           *
********************************************************************************************/
/**
* @file uStepperS.cpp
*
* @brief      Function and class implementation for the uStepper S library
*
*             This file contains class and function implementations for the library.
*
* @author     Thomas H?©rring Olsen (thomas@ustepper.com)
*/
#include <UstepperS32.h>
Callbacks_t callbacks = {
							._closedLoopCallback = closedLoopCallback,
							._mainTimerCallback = mainTimerCallback,
							._dropInStepInputEXTI = dropInStepInputEXTI,
							._dropInDirInputEXTI = dropInDirInputEXTI,
							._dropInEnableInputEXTI = dropInEnableInputEXTI,
							._dropInHandler = dropInHandler
						};
UstepperS32 *ptr;
UstepperS32::UstepperS32() : driver(), encoder(), dropin()
{
	ptr = this;

	this->microSteps = 256;
	this->fullSteps = 200;
	this->mode = NORMAL;
	this->updateConversionConstants();

	this->setMaxAcceleration(2000.0, false);
	this->setMaxDeceleration(2000.0, false);
	this->setMaxVelocity(100.0, false);
}

UstepperS32::UstepperS32(float acceleration, float velocity) : driver(), encoder()
{
	ptr = this;

	this->microSteps = 256;
	this->fullSteps = 200;
	this->mode = NORMAL;
	this->updateConversionConstants();

	this->setMaxDeceleration(acceleration, false);
	this->setMaxAcceleration(acceleration, false);
	this->setMaxVelocity(velocity, false);
}

void UstepperS32::setup(uint8_t mode,
						uint16_t fullstepsPerRevolution,
						float pTerm,
						float iTerm,
						float dTerm,
						uint16_t dropinStepSize,
						bool setHome,
						uint8_t invert,
						uint8_t runCurrent,
						uint8_t holdCurrent)
{
	this->encoder.init();
	if (fullstepsPerRevolution == 0)
		fullstepsPerRevolution = 200;
	if (this->fullSteps == 0)
		this->fullSteps = 200;
	this->driver.init(this->microSteps);
	this->driverInitialized = true;

	this->pidDisabled = 1;

	this->fullSteps = fullstepsPerRevolution;
	this->updateConversionConstants();
	this->recalculateRampValues();
	this->applyRampLimitsToDriver();

	if (mode != TORQUE)
	{
		this->setCurrent(40.0);
		this->setHoldCurrent(40.0);
	}

	// Torque mode uses the raw encoder. The linearization table is optional
	// and a poor calibration can create position jumps that destabilize the
	// fast servo loop, so it is only applied in the normal/drop-in modes.
	if (mode == TORQUE)
	{
		encoder.setCalibration(nullptr);
	}
	else
	{
		encoderCalibration.loadFromFlash();
		encoder.setCalibration(&encoderCalibration);
	}

	// Set the mode before the timer interrupt is enabled so that the timer
	// callback dispatches to the right handler from its first tick.
	this->mode = mode;
	if (mode == CLOSEDLOOP)
		this->loopMode = LOOP_CLOSED;
	else if (mode == TORQUE)
		this->loopMode = LOOP_COMPLIANT;
	else
		this->loopMode = LOOP_OPEN;

	if (mode == DROPIN)
	{
		// Configure the drop-in controller before the timer interrupt starts
		// calling dropInHandler().
		dropin.init(dropinStepSize);
		dropin.setProportional(pTerm);
		dropin.setIntegral(iTerm);
		dropin.setDifferential(dTerm);
		dropin.invertDir(invert != 0);
	}

	mainTimerInit();

	if (setHome == true)
	{
		encoder.setHome();
	}

	if (mode == TORQUE)
	{
		// Take over the driver in direct-current mode and bring up the torque loop.
		mainTimerPause();
		this->torque.init(this);
		this->torque.setMaxVelAcc(
			this->maxVelocityFPS * 360.0f / (float)this->fullSteps,
			this->maxAccelerationFPS2 * 360.0f / (float)this->fullSteps);
		if (!this->torque.calibrateElectricalOffset())
		{
			// Refuse torque mode rather than drive with an unverified
			// commutation offset. The timer stays paused and the driver is off.
			this->torque.stop();
			this->torqueReady = false;
			this->torqueFault = 1;
			this->loopMode = LOOP_OPEN;
			return;
		}
		mainTimerSetFrequency((uint32_t)TORQUE_FAST_HZ);
		this->torque.start();
		this->torqueReady = true;
		this->torqueFault = 0;
		mainTimerStart();
		return;
	}

	if (mode == DROPIN)
	{
		// The timer is running now, so encoder sampling and the orientation
		// detection work. checkOrientation() restores DROPIN mode itself.
		checkOrientation(10);
	}
}

void UstepperS32::runContinous(bool direction)
{
	this->driver.setDeceleration((uint32_t)(this->maxDeceleration));
	this->driver.setAcceleration((uint32_t)(this->maxAcceleration));
	this->driver.setVelocity((uint32_t)(this->maxVelocity));

	// Make sure we use velocity mode
	this->driver.setRampMode(VELOCITY_MODE_POS);

	// Set the direction
	this->driver.setDirection(direction);
}

bool UstepperS32::getMotorState(uint8_t statusType)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		float vel = fabsf(this->torque.getVelocityDegPerSec());
		float err = fabsf(this->torque.getTargetErrorDeg());

		switch (statusType)
		{
		case POSITION_REACHED:
			// Compliant hold can dither around the target. Latch "reached"
			// with separate enter/exit thresholds so register 6/status do not
			// chatter while the shaft is holding position.
			if (this->torquePositionReachedLatch)
			{
				if (err > this->positionThresholdDeg * 2.5f || vel > 5.0f)
					this->torquePositionReachedLatch = false;
				else
					return 0;
			}
			if (err < this->positionThresholdDeg && vel < 1.0f)
			{
				this->torquePositionReachedLatch = true;
				return 0;
			}
			return 1;
		case STANDSTILL:
			return (vel < 1.0f) ? 0 : 1;
		case VELOCITY_REACHED:
			return 0;
		default:
			break;
		}
	}

	this->driver.readMotorStatus();
	if (this->driver.status & statusType)
	{
		return 0;
	}
	return 1;
}

void UstepperS32::checkOrientation(float distance)
{
	if (this->mode == TORQUE)
	{
		// Torque mode derives its electrical sign from the boot calibration
		// and must not be disturbed by test moves.
		return;
	}

	// Save the caller's mode/PID state and run the test moves in NORMAL mode
	// (no closed-loop or drop-in handler interfering with the moves).
	uint8_t savedMode = this->mode;
	bool savedPidDisabled = this->pidDisabled;
	this->mode = NORMAL;
	this->pidDisabled = 1;

	float startAngle;
	uint8_t inverted = 0;
	uint8_t noninverted = 0;
	uint8_t iterations = 0;

	this->shaftDir = 0;
	this->driver.setShaftDirection(this->shaftDir);

	while (inverted < 2 && noninverted < 2 && iterations < 20)
	{
		iterations++;
		startAngle = this->encoder.getAngleMoved();
		this->moveAngle(distance);
		// Wait for the ramp generator to reach the target position. Timeout
		// protects against a missing motor/driver or open encoder.
		uint32_t t0 = millis();
		while (this->getMotorState() && (millis() - t0) < 5000)
		{
		}
		delay(2);
		// If the timer is paused (e.g. setup before mainTimerInit) the ISR
		// does not sample the encoder; sample explicitly in any case.
		this->encoder.sample();
		if (this->encoder.getAngleMoved() < startAngle)
		{
			inverted++;
		}
		else
		{
			noninverted++;
		}
		this->moveAngle(-distance);
		t0 = millis();
		while (this->getMotorState() && (millis() - t0) < 5000)
		{
		}
		delay(2);
		this->encoder.sample();
		if (noninverted > 0 && inverted > 0)
		{
			inverted = 0;
			noninverted = 0;
		}
	}
	if (inverted > 0)
	{
		this->shaftDir = 1;
		this->driver.setShaftDirection(this->shaftDir);
	}
	// Standard orientation convention: positive command increases encoder
	// angle-moved. The runtime unified convention is the opposite sign.
	this->shaftDirUnified = false;
	this->closedLoopMeasuredInvert = false;

	// Restore the previous mode without forcing CLOSEDLOOP.
	this->mode = savedMode;
	this->pidDisabled = savedPidDisabled;
}

void UstepperS32::updateConversionConstants(void)
{
	if (this->fullSteps == 0)
		this->fullSteps = 200;
	if (this->microSteps == 0)
		this->microSteps = 256;

	this->positionThresholdDeg = 180.0f / (float)this->fullSteps;
	this->angleToStep = (float)this->fullSteps * (float)this->microSteps / 360.0f;
	this->rpmToVelocity = (float)(279620.267 * (double)this->fullSteps * (double)this->microSteps) / (float)DRIVERCLOCKFREQ;
	this->stepsPerSecondToRPM = 60.0f / ((float)this->microSteps * (float)this->fullSteps);
	this->RPMToStepsPerSecond = ((float)this->microSteps * (float)this->fullSteps) / 60.0f;
	this->stepTime = 16777216.0f / (float)DRIVERCLOCKFREQ;
	this->rpmToVel = ((float)this->fullSteps * (float)this->microSteps) / (60.0f / this->stepTime);
	this->velToRpm = (this->rpmToVel > 0.0f) ? (1.0f / this->rpmToVel) : 0.0f;
}

void UstepperS32::recalculateRampValues(void)
{
	double v = (double)this->maxVelocityFPS * (double)this->microSteps * (double)VELOCITYCONVERSION;
	if (v > (double)0x7FFE00UL)
		v = (double)0x7FFE00UL;
	if (!(v >= 0.0))
		v = 0.0;
	this->maxVelocity = (float)v;

	double a = (double)this->maxAccelerationFPS2 * (double)this->microSteps * (double)ACCELERATIONCONVERSION;
	if (a > (double)0xFFFEUL)
		a = (double)0xFFFEUL;
	if (!(a >= 0.0))
		a = 0.0;
	this->maxAcceleration = (float)a;

	double d = (double)this->maxDecelerationFPS2 * (double)this->microSteps * (double)ACCELERATIONCONVERSION;
	if (d > (double)0xFFFEUL)
		d = (double)0xFFFEUL;
	if (!(d >= 0.0))
		d = 0.0;
	this->maxDeceleration = (float)d;
}

void UstepperS32::applyRampLimitsToDriver(void)
{
	if (!this->driverInitialized)
		return;
	this->driver.setVelocity((uint32_t)this->maxVelocity);
	this->driver.setAcceleration((uint32_t)this->maxAcceleration);
	this->driver.setDeceleration((uint32_t)this->maxDeceleration);
}

bool UstepperS32::setMaxVelocity(float velocity, bool applyToDriver)
{
	if (!isfinite(velocity))
		return false;
	float fps = fabsf(velocity);
	this->maxVelocityFPS = fps;

	if (this->mode == TORQUE && this->torqueReady)
	{
		this->torque.setMaxVelAcc(fps * 360.0f / (float)this->fullSteps,
								  this->maxAccelerationFPS2 * 360.0f / (float)this->fullSteps);
		return true;
	}

	double raw = (double)fps * (double)this->microSteps * (double)VELOCITYCONVERSION;
	bool clamped = (raw > (double)0x7FFE00UL);
	if (clamped)
		raw = (double)0x7FFE00UL;
	this->maxVelocity = (float)raw;

	if (applyToDriver)
		this->driver.setVelocity((uint32_t)this->maxVelocity);
	return !clamped;
}

bool UstepperS32::setMaxAcceleration(float acceleration, bool applyToDriver)
{
	if (!isfinite(acceleration))
		return false;
	float fps2 = fabsf(acceleration);
	this->maxAccelerationFPS2 = fps2;

	if (this->mode == TORQUE && this->torqueReady)
	{
		this->torque.setMaxVelAcc(this->maxVelocityFPS * 360.0f / (float)this->fullSteps,
								  fps2 * 360.0f / (float)this->fullSteps);
		return true;
	}

	double raw = (double)fps2 * (double)this->microSteps * (double)ACCELERATIONCONVERSION;
	bool clamped = (raw > (double)0xFFFEUL);
	if (clamped)
		raw = (double)0xFFFEUL;
	this->maxAcceleration = (float)raw;

	if (applyToDriver)
		this->driver.setAcceleration((uint32_t)this->maxAcceleration);
	return !clamped;
}

bool UstepperS32::setMaxDeceleration(float deceleration, bool applyToDriver)
{
	if (!isfinite(deceleration))
		return false;
	float fps2 = fabsf(deceleration);
	this->maxDecelerationFPS2 = fps2;

	if (this->mode == TORQUE && this->torqueReady)
	{
		return true;
	}

	double raw = (double)fps2 * (double)this->microSteps * (double)ACCELERATIONCONVERSION;
	bool clamped = (raw > (double)0xFFFEUL);
	if (clamped)
		raw = (double)0xFFFEUL;
	this->maxDeceleration = (float)raw;

	if (applyToDriver)
		this->driver.setDeceleration((uint32_t)this->maxDeceleration);
	return !clamped;
}

float UstepperS32::getMaxVelocity(void) const
{
	if (this->mode == TORQUE && this->torqueReady)
		return this->maxVelocityFPS;
	float scale = (float)this->microSteps * (float)VELOCITYCONVERSION;
	return (scale > 0.0f) ? (this->maxVelocity / scale) : 0.0f;
}

float UstepperS32::getMaxAcceleration(void) const
{
	if (this->mode == TORQUE && this->torqueReady)
		return this->maxAccelerationFPS2;
	float scale = (float)this->microSteps * (float)ACCELERATIONCONVERSION;
	return (scale > 0.0f) ? (this->maxAcceleration / scale) : 0.0f;
}

float UstepperS32::getMaxDeceleration(void) const
{
	if (this->mode == TORQUE && this->torqueReady)
		return this->maxDecelerationFPS2;
	float scale = (float)this->microSteps * (float)ACCELERATIONCONVERSION;
	return (scale > 0.0f) ? (this->maxDeceleration / scale) : 0.0f;
}

bool UstepperS32::setMicrostepping(uint16_t microstepsPerFullStep)
{
	switch (microstepsPerFullStep)
	{
	case 1:
	case 2:
	case 4:
	case 8:
	case 16:
	case 32:
	case 64:
	case 128:
	case 256:
		break;
	default:
		return false;
	}

	if (microstepsPerFullStep == this->microSteps)
		return true;

	if (!this->driverInitialized)
	{
		this->microSteps = microstepsPerFullStep;
		this->updateConversionConstants();
		this->recalculateRampValues();
		return true;
	}

	if (this->mode == DROPIN)
		return false;

	if (this->mode == TORQUE)
	{
		// Current-vector torque control does not use the microstep table;
		// update MRES and the step-based conversion factors only.
		if (!this->driver.setMicrostepping(microstepsPerFullStep))
			return false;
		this->microSteps = microstepsPerFullStep;
		this->updateConversionConstants();
		this->recalculateRampValues();
		return true;
	}

	// NORMAL / CLOSEDLOOP: only while stopped at the target position.
	if (this->driver.getVelocity() != 0)
		return false;
	int32_t pos = this->driver.getPosition();
	int32_t target = (int32_t)this->driver.readRegister(XTARGET);
	if (pos != target)
		return false;

	double scaled = (double)pos * (double)microstepsPerFullStep / (double)this->microSteps;
	scaled = (scaled >= 0.0) ? (scaled + 0.5) : (scaled - 0.5);
	if (scaled > (double)INT32_MAX || scaled < (double)INT32_MIN)
		return false;
	int32_t newPos = (int32_t)scaled;

	if (!this->driver.setMicrostepping(microstepsPerFullStep))
		return false;
	this->driver.setPositionCounter(newPos);
	this->driver.writeRegister(XTARGET, (uint32_t)newPos);
	this->driver.xTarget = newPos;

	this->microSteps = microstepsPerFullStep;
	this->updateConversionConstants();
	this->recalculateRampValues();
	this->applyRampLimitsToDriver();
	return true;
}

void UstepperS32::moveSteps(int32_t steps)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		float degrees = (float)steps * 360.0f / ((float)this->fullSteps * (float)this->microSteps);
		this->torque.setPositionDeg(this->torque.getPositionDeg() + degrees);
		return;
	}

	this->driver.setDeceleration((uint32_t)(this->maxDeceleration));
	this->driver.setAcceleration((uint32_t)(this->maxAcceleration));
	this->driver.setVelocity((uint32_t)(this->maxVelocity));

	// Get current position
	int32_t current = this->driver.getPosition();

	// Set new position
	this->driver.setPosition(current + steps);
}

void UstepperS32::moveAngle(float angle)
{
	if (!isfinite(angle))
		return;
	if (this->mode == TORQUE && this->torqueReady)
	{
		this->torque.setPositionDeg(this->torque.getPositionDeg() + angle);
		return;
	}

	int32_t steps;

	if (angle < 0.0)
	{
		steps = (int32_t)((angle * angleToStep) - 0.5);
		this->moveSteps(steps);
	}
	else
	{
		steps = (int32_t)((angle * angleToStep) + 0.5);
		this->moveSteps(steps);
	}
}

void UstepperS32::moveToAngle(float angle)
{
	if (!isfinite(angle))
		return;
	if (this->mode == TORQUE && this->torqueReady)
	{
		this->torque.setPositionDeg(angle);
		return;
	}

	float diff;
	int32_t steps;

	diff = angle - this->angleMoved();
	steps = (int32_t)((abs(diff) * angleToStep) + 0.5);

	if (diff < 0.0)
	{
		this->moveSteps(-steps);
	}
	else
	{
		this->moveSteps(steps);
	}
}

void UstepperS32::setCurrent(double current)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		// In TORQUE mode the current scaling (IHOLD/IRUN) is owned by the
		// torque controller (setMotorParameters / setRatedTorqueCurrent).
		return;
	}
	if (current <= 100.0 && current >= 0.0)
	{
		// The current needs to be in the range of 0-31
		this->driver.current = ceil(0.31 * current);
	}
	else
	{
		// If value is out of range, set default
		this->driver.current = 16;
	}

	driver.updateCurrent();
}

void UstepperS32::enableStallguard(int8_t threshold, bool stopOnStall, float rpm)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		// StallGuard rewrites GCONF and would clear direct_mode.
		return;
	}
	this->clearStall();
	this->stallThreshold = threshold;
	this->stallStop = stopOnStall;
	this->stallRpm = fabsf(rpm);

	ptr->driver.enableStallguard(threshold, stopOnStall, fabsf(rpm));

	this->stallEnabled = true;
}

void UstepperS32::disableStallguard(void)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		return;
	}
	ptr->driver.disableStallguard();

	this->stallEnabled = false;
}

void UstepperS32::clearStall(void)
{
	ptr->driver.clearStall();
}

bool UstepperS32::isStalled(void)
{
	// Passive getter: does not reconfigure the driver. Returns false unless
	// StallGuard was explicitly enabled with enableStallguard().
	if (!this->stallEnabled || (this->mode == TORQUE && this->torqueReady))
	{
		return false;
	}
	return this->isStalled(this->stallThreshold);
}

bool UstepperS32::isStalled(int8_t threshold)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		return false;
	}
	// If the threshold is different from what is configured..
	if (threshold != this->stallThreshold || this->stallEnabled == false)
	{
		// Reconfigure stallguard
		this->enableStallguard(threshold, this->stallStop, this->stallRpm);
	}

	int32_t stats = ptr->driver.readRegister(RAMP_STAT);

	// Only interested in 'status_sg', bit 13 of RAMP_STAT.
	return ((stats >> 13) & 1) != 0;
}

void UstepperS32::setBrakeMode(uint8_t mode, float brakeCurrent)
{
	if (brakeCurrent < 0.0f)
	{
		// Default Hard brake current is the configured Run current.
		brakeCurrent = (float)this->driver.getCurrentCode() / 0.31f;
	}
	if (mode == COMPLIANTBRAKE)
	{
		this->stopCompliant();
		return;
	}
	if (mode > HARDBRAKE)
		return;
	if (this->mode == TORQUE && this->torqueReady)
	{
		// In direct-current mode the torque controller owns PWM/IHOLD. Only
		// freewheel has a direct equivalent; cool/hard brake are step-driver
		// standstill modes and remain ignored here.
		if (mode == FREEWHEELBRAKE)
		{
			this->freewheelTorque();
		}
		return;
	}
	int32_t registerContent = this->driver.readRegister(PWMCONF);
	registerContent &= ~(3UL << 20);
	if (mode == FREEWHEELBRAKE)
	{
		this->setHoldCurrent(0.0);
		this->driver.writeRegister(PWMCONF, PWM_AUTOSCALE(1) | PWM_GRAD(1) | PWM_AMPL(128) | PWM_FREQ(0) | FREEWHEEL(1));
	}
	else if (mode == COOLBRAKE)
	{
		this->setHoldCurrent(0.0);
		this->driver.writeRegister(PWMCONF, PWM_AUTOSCALE(1) | PWM_GRAD(1) | PWM_AMPL(128) | PWM_FREQ(0) | FREEWHEEL(2));
	}
	else
	{
		this->setHoldCurrent(brakeCurrent);
		this->driver.writeRegister(PWMCONF, PWM_AUTOSCALE(1) | PWM_GRAD(1) | PWM_AMPL(128) | PWM_FREQ(0) | FREEWHEEL(0));
	}
}

float UstepperS32::angleMoved(void)
{
	return this->encoder.getAngleMoved();
}

float UstepperS32::getDriverRPM(void)
{
	int32_t velocity = this->driver.getVelocity();

	return (float)velocity * this->velToRpm;
}

void UstepperS32::setControlThreshold(float threshold)
{
	this->controlThreshold = threshold;
}
void UstepperS32::enablePid(void)
{
	this->pidDisabled = 0;
	this->mode = CLOSEDLOOP;
	this->loopMode = LOOP_CLOSED;
}

void UstepperS32::disablePid(void)
{
	this->pidDisabled = 1;
	this->mode = NORMAL;
	this->loopMode = LOOP_OPEN;
}

bool UstepperS32::setLoopMode(uint8_t newLoopMode)
{
	if (newLoopMode > LOOP_DIRECT_TORQUE)
		return false;
	if (this->mode == DROPIN)
		return false;

	this->torquePositionReachedLatch = false;
	if (newLoopMode == LOOP_OPEN || newLoopMode == LOOP_CLOSED)
	{
		uint8_t target = (newLoopMode == LOOP_CLOSED) ? CLOSEDLOOP : NORMAL;
		if (this->mode == TORQUE)
		{
			// Leave direct-current torque control and restore the step/dir driver.
			float torquePos = this->torque.getPositionDeg();
			mainTimerPause();
			this->torque.stop();
			// The torque path does not use the step driver's standstill current.
			// Restore the same safe 40 % run/hold defaults as setup(NORMAL)
			// before re-initialising the driver so closed loop actually holds.
			uint8_t defaultCurrent = (uint8_t)ceil(0.31 * 40.0);
			this->driver.current = defaultCurrent;
			this->driver.holdCurrent = defaultCurrent;
			this->driver.init(this->microSteps);
			// Keep the raw encoder angle convention used by torque mode so the
			// open/closed-loop coordinate matches the torque position after a
			// runtime control-mode switch (same as setup(TORQUE) skipping the
			// optional linearization table).
			this->encoder.setCalibration(nullptr);
			this->mode = target;
			this->pidDisabled = (target == CLOSEDLOOP) ? 0 : 1;
			this->setMaxAcceleration(this->maxAccelerationFPS2);
			this->setMaxDeceleration(this->maxDecelerationFPS2);
			this->setMaxVelocity(this->maxVelocityFPS);
			this->driver.setRampMode(POSITIONING_MODE);
			this->calibrateUnifiedDirection();
			// Let the step/dir driver phase settle after its reset, then align
			// the open/closed-loop angle coordinate with the torque position
			// reference (physical angle = -encoder angle-moved in the unified
			// convention). Ignoring the small driver phase-reset snap in the
			// coordinate keeps the preloaded absolute target equal to the
			// reported current angle (no setpoint jump).
			delay(50);
			this->encoder.sample();
			this->encoder.setAngleMoved(-torquePos);
			this->loopMode = newLoopMode;
			mainTimerSetDefaultFrequency();
			mainTimerStart();
			return true;
		}
		this->mode = target;
		this->pidDisabled = (target == CLOSEDLOOP) ? 0 : 1;
		this->loopMode = newLoopMode;
		return true;
	}

	// Compliant position / direct torque need the boot-time electrical calibration.
	if (!this->torqueReady)
		return false;

	if (this->mode != TORQUE)
	{
		if (this->mode != NORMAL && this->mode != CLOSEDLOOP)
			return false;
		// Bring any open/closed-loop motion to a stop before taking over the driver.
		this->stop(HARD);
		mainTimerPause();
		this->encoder.setCalibration(nullptr);
		this->torque.resume();
		this->torque.setMaxVelAcc(
			this->maxVelocityFPS * 360.0f / (float)this->fullSteps,
			this->maxAccelerationFPS2 * 360.0f / (float)this->fullSteps);
		this->mode = TORQUE;
		mainTimerSetFrequency((uint32_t)TORQUE_FAST_HZ);
		this->loopMode = newLoopMode;
		// Start the timer and clear the overrun baseline in one critical
		// section so a stale pending tick from open/closed-loop mode cannot
		// run between the two and be counted as a missed 5 kHz torque tick.
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		mainTimerStart();
		this->torque.resetLoopOverrunBaseline();
		__set_PRIMASK(primask);
		return true;
	}

	this->loopMode = newLoopMode;
	return true;
}

void UstepperS32::calibrateUnifiedDirection(void)
{
	if (this->shaftDirUnified)
	{
		this->driver.setShaftDirection(this->shaftDir);
		return;
	}
	// Use the electrical-angle calibration sign instead of moving the shaft.
	// TMC5130 positive step direction advances its electrical vector in the
	// same phase convention as TorqueController's direct-current vectors.
	// electroSign=+1 therefore corresponds to positive steps increasing raw
	// encoder angle (decreasing encoder angle-moved), which is the unified
	// direction convention; electroSign=-1 needs SHAFT_DIR inversion.
	this->shaftDir = (this->torque.getElectroSign() < 0) ? 1 : 0;
	this->driver.setShaftDirection(this->shaftDir);
	this->driver.setPositionCounter(0);
	this->driver.setPosition(0);
	this->shaftDirUnified = true;
	this->closedLoopMeasuredInvert = true;
}

void UstepperS32::enableClosedLoop(void)
{
	this->enablePid();
}

void UstepperS32::disableClosedLoop(void)
{
	this->disablePid();
}

void UstepperS32::setRPM(float rpm)
{
	if (!isfinite(rpm) || this->rpmToVelocity <= 0.0f)
	{
		rpm = 0.0f;
	}
	if (this->mode == TORQUE && this->torqueReady)
	{
		this->torque.setVelocityDegS(rpm * 6.0f);
		return;
	}

	// Clamp to the signed 24-bit VACTUAL range (0x7FFE00 is the register limit).
	float maxRpm = (float)0x7FFE00 / this->rpmToVelocity;
	if (rpm > maxRpm)
		rpm = maxRpm;
	else if (rpm < -maxRpm)
		rpm = -maxRpm;

	int32_t velocityDir = (int32_t)lrintf(rpmToVelocity * rpm);

	if (velocityDir > 0)
	{
		driver.setDirection(1);
	}
	else
	{
		driver.setDirection(0);
	}

	// The velocity cannot be signed
	uint32_t velocity = (uint32_t)(velocityDir >= 0 ? velocityDir : -velocityDir);

	driver.setVelocity((uint32_t)velocity);
}

bool UstepperS32::stopCompliant(void)
{
	if (!this->torqueReady)
	{
		// No torque calibration in this firmware; fall back to normal stop.
		this->stop(HARD);
		return false;
	}
	if (this->mode != TORQUE || this->loopMode != LOOP_COMPLIANT)
	{
		if (!this->setLoopMode(LOOP_COMPLIANT))
		{
			this->stop(HARD);
			return false;
		}
	}
	if (!this->torque.isOutputsEnabled())
	{
		// Do not silently re-arm a protection trip (encoder/driver/runaway);
		// leave the fault latched and the outputs disabled for explicit
		// clear-fault + enable. A plain freewheel has no fault bits and is OK.
		if ((this->torque.getFault() & 0x0B) != 0)
		{
			this->stop(HARD);
			return false;
		}
		this->enableTorqueOutputs();
		if (!this->torque.isOutputsEnabled())
		{
			// A latched protection fault refused the enable.
			this->stop(HARD);
			return false;
		}
	}
	float hold = this->torque.getPositionDeg();
	this->torque.setTorquePercent(0.0f); // leave velocity / direct-torque mode
	this->torque.setPositionDeg(hold);   // compliant hold at current position
	return true;
}

void UstepperS32::stop(bool mode)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		// Zero torque command (coils remain driven with zero current vector).
		// Use freewheelTorque() to release the outputs.
		this->torquePositionReachedLatch = false;
		this->torque.setTorquePercent(0.0f);
		return;
	}

	uint32_t t0 = millis();
	if (mode == HARD)
	{
		this->driver.setDeceleration(0xFFFE);
		this->driver.setAcceleration(0xFFFE);
		this->setRPM(0);
		while (this->driver.readRegister(VACTUAL) != 0 && (millis() - t0) < 2000)
			;
		this->driver.setDeceleration((uint32_t)(this->maxDeceleration));
		this->driver.setAcceleration((uint32_t)(this->maxAcceleration));
	}
	else
	{
		this->setRPM(0);
		while (this->driver.readRegister(VACTUAL) != 0 && (millis() - t0) < 2000)
			;
	}
	// Get current position
	int32_t current = this->driver.getPosition();
	// Set new position
	this->driver.setPosition(current);
}

float UstepperS32::moveToEnd(bool dir, float rpm, int8_t threshold, uint32_t timeOut)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		return 0.0f;
	}

	uint32_t timeOutStart = micros();
	// Lowest reliable speed for stallguard
	if (rpm < 10.0f)
		rpm = 10.0f;

	if (dir == CW)
		this->setRPM(fabsf(rpm));
	else
		this->setRPM(-fabsf(rpm));

	delay(100);

	// Remember any user StallGuard configuration so it can be restored.
	bool hadStall = this->stallEnabled;
	int8_t prevThreshold = this->stallThreshold;
	bool prevStop = this->stallStop;
	float prevRpm = this->stallRpm;

	// Configure the driver directly for homing (stop on stall) without
	// touching the library-level user setting.
	ptr->driver.enableStallguard(threshold, true, rpm);

	float length = this->encoder.getAngleMoved();

	// Poll status_sg (RAMP_STAT bit 13) directly: calling isStalled() here
	// must not reconfigure StallGuard with the library defaults.
	bool stalled = false;
	while (!stalled)
	{
		int32_t stats = ptr->driver.readRegister(RAMP_STAT);
		stalled = ((stats >> 13) & 1) != 0;
		if (stalled)
			break;
		delay(1);
		if ((micros() - timeOutStart) > (timeOut * 1000))
		{
			break; // TimeOut !! break out and exit
		}
	}
	this->stop();
	ptr->driver.clearStall();

	// Return to normal operation
	ptr->driver.disableStallguard();

	// Restore user StallGuard configuration if there was one.
	if (hadStall)
	{
		ptr->driver.enableStallguard(prevThreshold, prevStop, prevRpm);
	}
	this->stallThreshold = prevThreshold;
	this->stallStop = prevStop;
	this->stallRpm = prevRpm;
	this->stallEnabled = hadStall;

	length -= this->encoder.getAngleMoved();
	delay(1000);
	return fabsf(length);
}

float UstepperS32::getPidError(void)
{
	return this->currentPidError;
}

void UstepperS32::setHoldCurrent(double current)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		// In TORQUE mode IHOLD is the direct-mode current scale, owned by
		// the torque controller.
		return;
	}
	// The current needs to be in the range of 0-31
	if (current <= 100.0 && current >= 0.0)
	{
		// The current needs to be in the range of 0-31
		this->driver.holdCurrent = ceil(0.31 * current);
	}
	else
	{
		// If value is out of range, set default
		this->driver.holdCurrent = 16;
	}

	driver.updateCurrent();
}
extern "C" uint8_t getUstepperMode()
{
	return ptr->mode;
}

// ===================== Torque / compliant position API =====================

void UstepperS32::setTorque(float percent)
{
	if (this->torqueReady)
		this->torque.setTorquePercent(percent);
}

void UstepperS32::setTorqueLimit(float percent)
{
	if (this->torqueReady)
		this->torque.setTorqueLimit(percent);
}

void UstepperS32::setComplianceTorque(float percent)
{
	if (this->torqueReady)
		this->torque.setComplianceTorque(percent);
}

void UstepperS32::setTorqueYieldBand(float degrees)
{
	if (this->torqueReady)
		this->torque.setYieldBandDeg(degrees);
}

void UstepperS32::setCoggingEntry(uint16_t index, int16_t value)
{
	if (this->torqueReady)
		this->torque.setDetentEntry(index, value);
}

void UstepperS32::clearCoggingTable(void)
{
	if (this->torqueReady)
		this->torque.clearDetentTable();
}

void UstepperS32::setCoggingTableValid(bool valid)
{
	if (this->torqueReady)
		this->torque.setDetentTableValid(valid);
}

void UstepperS32::setCoggingScale(float scale)
{
	if (this->torqueReady)
		this->torque.setCoggingScale(scale);
}

void UstepperS32::freewheelTorque(void)
{
	this->torquePositionReachedLatch = false;
	if (this->torqueReady)
		this->torque.freewheel();
}

void UstepperS32::enableTorqueOutputs(void)
{
	if (this->torqueReady)
		this->torque.enableOutputsFresh();
}

void UstepperS32::setPosition(float degrees)
{
	if (this->torqueReady)
		this->torque.setPositionDeg(degrees);
}

void UstepperS32::setPositionGains(float kp, float kd, float ki)
{
	if (this->torqueReady)
		this->torque.setPositionGains(kp, kd, ki);
}

void UstepperS32::setCoggingComp(bool enable)
{
	if (this->torqueReady)
		this->torque.setCoggingComp(enable);
}

void UstepperS32::setStictionComp(float percent, float deadbandDeg, float rampDeg)
{
	if (this->torqueReady)
		this->torque.setStictionComp(percent, deadbandDeg, rampDeg);
}
void UstepperS32::setHoldBand(float enterDeg, float exitDeg)
{
	if (this->torqueReady)
		this->torque.setHoldBand(enterDeg, exitDeg);
}

void UstepperS32::setHoldBandSpeed(float enterDegPerSec, float exitDegPerSec)
{
	if (this->torqueReady)
		this->torque.setHoldBandSpeed(enterDegPerSec, exitDegPerSec);
}


bool UstepperS32::calibrateCogging(void)
{
	if (!this->torqueReady)
		return false;
	return this->torque.calibrateCogging();
}

void UstepperS32::zeroPosition(void)
{
	if (this->torqueReady)
		this->torque.zeroPosition();
}

void UstepperS32::setRatedTorqueCurrent(float ratedTorqueNm, float ratedCurrentA)
{
	if (this->torqueReady)
		this->torque.setRated(ratedTorqueNm, ratedCurrentA);
}

void UstepperS32::setMotorParameters(float ratedTorqueNm, float ratedCurrentA, uint16_t fullSteps)
{
	if (fullSteps > 0)
		this->setFullSteps(fullSteps);
	if (this->torqueReady)
		this->torque.setRated(ratedTorqueNm, ratedCurrentA);
}

void UstepperS32::setResponse(uint8_t level)
{
	this->torque.setResponse(level);
}

void UstepperS32::setFullSteps(uint16_t fullSteps)
{
	if (fullSteps == 0)
		return;

	this->fullSteps = fullSteps;
	this->updateConversionConstants();
	if (this->torqueReady)
	{
		this->torque.setFullSteps(fullSteps);
		this->torque.setMaxVelAcc(this->maxVelocityFPS * 360.0f / (float)this->fullSteps,
								  this->maxAccelerationFPS2 * 360.0f / (float)this->fullSteps);
	}
}

float UstepperS32::getTorque(void)
{
	return this->torqueReady ? this->torque.getTorquePercent() : 0.0f;
}

float UstepperS32::getCurrentA(void)
{
	return this->torqueReady ? this->torque.getCurrentA() : 0.0f;
}

float UstepperS32::getEffectiveYieldBandDeg(void)
{
	return this->torqueReady ? this->torque.getEffectiveYieldBandDeg() : 0.0f;
}

float UstepperS32::getFullScaleCurrentA(void)
{
	return this->torqueReady ? this->torque.getFullScaleCurrentA() : 0.0f;
}

bool UstepperS32::isCurrentSaturated(void)
{
	return this->torqueReady ? this->torque.isCurrentSaturated() : false;
}

bool UstepperS32::isOvertempWarning(void)
{
	return this->torqueReady ? this->torque.isOvertempWarning() : false;
}

uint8_t UstepperS32::getElectricalCalibrationFault(void)
{
	// Report the detailed TorqueController calibration reason (1..4) even when
	// boot calibration failed and torqueReady is false (torqueFault is only a
	// coarse 0/1 flag for the torque subsystem).
	return this->torque.getCalibrationFault();
}

float UstepperS32::getPositionDeg(void)
{
	return this->torqueReady ? this->torque.getPositionDeg() : 0.0f;
}

uint32_t UstepperS32::getLoopTimeUs(void)
{
	return this->torqueReady ? this->torque.getLoopTimeUs() : 0;
}

uint32_t UstepperS32::getMaxLoopTimeUs(void)
{
	return this->torqueReady ? this->torque.getMaxLoopTimeUs() : 0;
}

uint32_t UstepperS32::getLoopOverrunCount(void)
{
	return this->torqueReady ? this->torque.getOverrunCount() : 0;
}

int16_t UstepperS32::getMSCURACT_A(void)
{
	return this->torqueReady ? this->torque.getMSCURACT_A() : 0;
}

int16_t UstepperS32::getMSCURACT_B(void)
{
	return this->torqueReady ? this->torque.getMSCURACT_B() : 0;
}

uint16_t UstepperS32::getMSCNT(void)
{
	return this->torqueReady ? this->torque.getMSCNT() : 0;
}

// ========== Encoder Calibration Implementation ==========

bool UstepperS32::calibrateEncoder(uint8_t current)
{
	if (this->mode == TORQUE)
		return false;

	// Save caller state so every exit path (success, timeout, failure)
	// restores the library to a consistent state.
	uint8_t prevMode = this->mode;
	bool wasPidDisabled = this->pidDisabled;

	// Disable PID / drop-in handlers and any motion, run in NORMAL mode.
	this->mode = NORMAL;
	this->pidDisabled = 1;
	this->stop(HARD);
	delay(500);

	// Pause main timer to prevent interference with calibration sampling
	bool timerWasRunning = mainTimerIsRunning();
	mainTimerPause();

	// Set calibration current
	this->setCurrent((double)current);

	// Microsteps per full revolution
	int32_t stepsPerRev = (int32_t)this->fullSteps * (int32_t)this->microSteps;
	// Bin size in encoder counts
	const int32_t binSize = ENCODER_COUNTS_PER_REV / CALIBRATION_TABLE_SIZE; // 64
	// Half the revolutions in each direction
	const int32_t revsPerDir = CALIBRATION_NUM_REVOLUTIONS / 2;

	// Accumulator arrays for error averaging
	int32_t errorSum[CALIBRATION_TABLE_SIZE];
	uint16_t errorCount[CALIBRATION_TABLE_SIZE];
	memset(errorSum, 0, sizeof(errorSum));
	memset(errorCount, 0, sizeof(errorCount));

	// Zero the driver position counter
	this->driver.writeRegister(XACTUAL, 0);
	this->driver.writeRegister(XTARGET, 0);
	delay(200);

	uint32_t calVelocity = 5000;
	// Remember the ramp limits so they can be restored afterwards.
	uint16_t prevAmax = (uint16_t)(this->driver.readRegister(AMAX_REG) & 0xFFFF);
	uint16_t prevDmax = (uint16_t)(this->driver.readRegister(DMAX_REG) & 0xFFFF);
	this->driver.setAcceleration(500);
	this->driver.setDeceleration(500);

	auto restoreState = [&](void) {
		this->driver.setVelocity(0);
		delay(500);
		this->driver.setAcceleration(prevAmax);
		this->driver.setDeceleration(prevDmax);
		mainTimerSetRunning(timerWasRunning ? 1 : 0);
		this->mode = prevMode;
		this->pidDisabled = wasPidDisabled;
	};

	Serial.println(F("Calibration: bidirectional constant-speed sampling"));
	Serial.print(F("  Revolutions per direction: "));
	Serial.println(revsPerDir);

	uint32_t totalSamples = 0;
	uint32_t startTime = millis();

	// ===== FORWARD PASS =====
	Serial.println(F("  Forward pass..."));
	this->driver.writeRegister(XACTUAL, 0);
	delay(100);
	this->driver.setVelocity(calVelocity);
	this->driver.setRampMode(VELOCITY_MODE_POS);
	delay(2000);  // reach steady speed

	while (true)
	{
		if (millis() - startTime > 180000UL)
		{
			Serial.println(F("  Timeout!"));
			restoreState();
			return false;
		}

		int32_t xactual = this->driver.readRegister(XACTUAL);
		uint16_t encRaw = this->encoder.readAngleAbsolute();
		if (!this->encoder.wasLastAngleValid())
		{
			delayMicroseconds(1000);
			continue;
		}

		if (xactual >= stepsPerRev * revsPerDir)
			break;

		int32_t posInRev = xactual % stepsPerRev;
		if (posInRev < 0) posInRev += stepsPerRev;
		int32_t expectedEnc = (int32_t)((int64_t)posInRev * ENCODER_COUNTS_PER_REV / stepsPerRev);

		int32_t error = (int32_t)encRaw - expectedEnc;
		if (error > ENCODER_COUNTS_PER_REV / 2) error -= ENCODER_COUNTS_PER_REV;
		if (error < -ENCODER_COUNTS_PER_REV / 2) error += ENCODER_COUNTS_PER_REV;

		// Bin by the raw encoder angle: the linearization table is later
		// indexed by the raw encoder angle (EncoderCalibration::linearize()).
		uint16_t bin = (uint16_t)(encRaw / binSize);
		if (bin >= CALIBRATION_TABLE_SIZE) bin = CALIBRATION_TABLE_SIZE - 1;

		errorSum[bin] += error;
		errorCount[bin]++;
		totalSamples++;

		delayMicroseconds(1000);

		if ((totalSamples & 0x7FF) == 0)
		{
			int32_t rev100 = (int32_t)((int64_t)xactual * 100 / stepsPerRev);
			Serial.print(F("  Fwd "));
			Serial.print(rev100 / 100);
			Serial.print('.');
			Serial.print(rev100 % 100);
			Serial.print('/');
			Serial.print(revsPerDir);
			Serial.print(F("  samples="));
			Serial.println(totalSamples);
		}
	}

	// Stop and let motor settle before reversing
	this->driver.setVelocity(0);
	delay(2000);

	Serial.print(F("  Forward samples: "));
	Serial.println(totalSamples);

	// ===== REVERSE PASS =====
	Serial.println(F("  Reverse pass..."));
	// Record starting position for reverse tracking
	int32_t reverseStart = this->driver.readRegister(XACTUAL);
	this->driver.setVelocity(calVelocity);
	this->driver.writeRegister(RAMPMODE, VELOCITY_MODE_NEG);
	delay(2000);  // reach steady speed

	uint32_t revSamples = 0;
	while (true)
	{
		if (millis() - startTime > 180000UL)
		{
			Serial.println(F("  Timeout!"));
			restoreState();
			return false;
		}

		int32_t xactual = this->driver.readRegister(XACTUAL);
		uint16_t encRaw = this->encoder.readAngleAbsolute();
		if (!this->encoder.wasLastAngleValid())
		{
			delayMicroseconds(1000);
			continue;
		}

		// Motor moves in negative direction; check distance traveled
		int32_t traveled = reverseStart - xactual;
		if (traveled >= stepsPerRev * revsPerDir)
			break;

		int32_t posInRev = xactual % stepsPerRev;
		if (posInRev < 0) posInRev += stepsPerRev;
		int32_t expectedEnc = (int32_t)((int64_t)posInRev * ENCODER_COUNTS_PER_REV / stepsPerRev);

		int32_t error = (int32_t)encRaw - expectedEnc;
		if (error > ENCODER_COUNTS_PER_REV / 2) error -= ENCODER_COUNTS_PER_REV;
		if (error < -ENCODER_COUNTS_PER_REV / 2) error += ENCODER_COUNTS_PER_REV;

		uint16_t bin = (uint16_t)(encRaw / binSize);
		if (bin >= CALIBRATION_TABLE_SIZE) bin = CALIBRATION_TABLE_SIZE - 1;

		errorSum[bin] += error;
		errorCount[bin]++;
		totalSamples++;
		revSamples++;

		delayMicroseconds(1000);

		if ((revSamples & 0x7FF) == 0)
		{
			int32_t rev100 = (int32_t)((int64_t)traveled * 100 / stepsPerRev);
			Serial.print(F("  Rev "));
			Serial.print(rev100 / 100);
			Serial.print('.');
			Serial.print(rev100 % 100);
			Serial.print('/');
			Serial.print(revsPerDir);
			Serial.print(F("  samples="));
			Serial.println(totalSamples);
		}
	}

	// Stop motor
	this->driver.setVelocity(0);
	delay(1000);

	Serial.print(F("  Total samples: "));
	Serial.println(totalSamples);

	// Compute average error per bin - correction = -avgError
	uint16_t emptyBins = 0;
	for (uint16_t b = 0; b < CALIBRATION_TABLE_SIZE; b++)
	{
		if (errorCount[b] > 0)
		{
			int16_t avgError = (int16_t)(errorSum[b] / (int32_t)errorCount[b]);
			encoderCalibration.setCorrectionEntry(b, (int16_t)(-avgError));
		}
		else
		{
			encoderCalibration.setCorrectionEntry(b, 0);
			emptyBins++;
		}
	}

	if (emptyBins > 0)
	{
		Serial.print(F("  Warning: "));
		Serial.print(emptyBins);
		Serial.println(F(" bins had no samples"));
	}

	// Apply smoothing: 5-tap moving average
	int16_t tempBuf[CALIBRATION_TABLE_SIZE];
	const int16_t *corr = encoderCalibration.getCorrectionTable();
	for (uint16_t b = 0; b < CALIBRATION_TABLE_SIZE; b++)
	{
		int32_t sum = 0;
		for (int8_t k = -2; k <= 2; k++)
		{
			uint16_t idx = (b + k + CALIBRATION_TABLE_SIZE) % CALIBRATION_TABLE_SIZE;
			sum += corr[idx];
		}
		tempBuf[b] = (int16_t)(sum / 5);
	}
	for (uint16_t b = 0; b < CALIBRATION_TABLE_SIZE; b++)
	{
		encoderCalibration.setCorrectionEntry(b, tempBuf[b]);
	}

	// Finalize and save (saveToFlash sets calibrationReady only on success)
	encoderCalibration.finalizeCalibration();
	bool saved = encoderCalibration.saveToFlash();

	// Wire calibration into encoder for runtime use
	this->encoder.setCalibration(&encoderCalibration);

	// Restore driver ramp limits and timer state
	this->driver.setAcceleration(prevAmax);
	this->driver.setDeceleration(prevDmax);
	mainTimerSetRunning(timerWasRunning ? 1 : 0);

	// Re-home encoder now that linearization is active
	this->encoder.setHome();

	// Restore previous state
	this->mode = prevMode;
	this->pidDisabled = wasPidDisabled;

	Serial.println(saved ? F("Calibration saved to flash!") : F("Flash write FAILED!"));
	return saved;
}

bool UstepperS32::isEncoderCalibrated(void)
{
	return encoderCalibration.isCalibrated();
}

bool UstepperS32::eraseEncoderCalibration(void)
{
	if (this->mode == TORQUE && this->torqueReady)
	{
		// Erasing sector 5 stalls the CPU for 1.3-2.6 s. Make the motor safe
		// first: zero currents and disable the driver outputs.
		this->torque.freewheel();
	}
	uint8_t timerWasRunning = mainTimerIsRunning();
	mainTimerPause();
	bool ok = encoderCalibration.eraseCalibration();
	mainTimerSetRunning(timerWasRunning);
	if (this->mode == TORQUE && this->torqueReady)
	{
		// The timer pause is intentional; do not count it as a missed tick.
		this->torque.resetLoopOverrunBaseline();
	}
	if (ok)
	{
		this->encoder.setCalibration(nullptr);
	}
	return ok;
}
