#include "TorqueController.h"
#include "../UstepperS32.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

TorqueController::TorqueController()
{
}

int32_t TorqueController::wrapDelta15(int32_t d)
{
	// Map a difference of two 15-bit angles to [-16384, 16383].
	d &= 0x7FFF;
	if (d >= 16384)
		d -= 32768;
	return d;
}

void TorqueController::resetTrimPulse(bool resetBreakaway)
{
	trimBiasPct = 0.0f;
	trimState = 0;
	if (resetBreakaway)
		trimPulseCount = 0;
}

void TorqueController::init(UstepperS32 *p)
{
	parent = p;

	fastPeriodUs = (uint32_t)(1000000.0f / TORQUE_FAST_HZ);
	if (fastPeriodUs == 0)
		fastPeriodUs = 50;

	yieldBandDeg = 2.0f;
	kpPos = 10.0f;
	kdPos = 0.0f;
	kiPos = 0.0f;
	frictionCompPct = 0.0f;
	frictionDeadbandDeg = 0.1f;
	frictionRampDeg = 0.2f;
	holdEnterDeg = 0.15f;
	holdExitDeg = 0.30f;
	holdEnterVelDegS = 5.0f;
	holdExitVelDegS = 10.0f;
	holdLatched = false;
	useManualKp = false;
	responseLevel = 0;
	velocityMode = false;
	targetVelDegS = 0.0f;
	positionMode = false;
	torqueSetPct = 0.0f;
	torqueCmdPct = 0.0f;
	actTorquePct = 0.0f;
	compTorquePct = 0.0f;
	currentDirty = true;
	lastCurA = 0;
	lastCurB = 0;
	fault = 0;
	encoderFailures = 0;
	runawayTicks = 0;
	drvCheckDiv = 0;
	slowCounter = 0;
	loopTimeUs = 0;
	maxLoopTimeUs = 0;
	overrunCount = 0;
	lastEntryCycle = 0;
	calibrationFault = 0;
	effectiveYieldBandDeg = yieldBandDeg;
	otpwActive = false;
	currentSaturated = false;
	integralPct = 0.0f;
	refVelDegS = 0.0f;
	immediateRef = false;
	posVelDegS = 0.0f;
	currentA = 0.0f;
	outputsEnabled = false;
	running = false;
	compSaturated = false;
	updateCurrentScale();
	// Keep any loaded detent table across re-init; clear validity only if never loaded.

	if (parent)
	{
		parent->driver.configureDirect(irunMaxForRated);
		parent->driver.setDirectCurrents(0, 0);
		parent->driver.enableDriver(false);
	}
	initialized = true;
}

void TorqueController::updateCurrentScale(void)
{
	// TMC5130 formula: I_RMS = (CS+1)/32 * V_FS'/(R_SENSE+20mOhm) * 1/sqrt(2).
	// In direct mode the scale is set by IHOLD (written together with IRUN).
	float ir = (ratedCurrentA / TORQUE_DRIVER_MAX_CURRENT_A) * 32.0f - 1.0f;
	if (ir < 0.0f)
		ir = 0.0f;
	if (ir > 31.0f)
		ir = 31.0f;
	irunMaxForRated = (uint8_t)(ir + 0.5f);
	fullScaleCurrentA = TORQUE_DRIVER_MAX_CURRENT_A * ((float)(irunMaxForRated + 1) / 32.0f);
	// Amplitude (0..255) per percent of rated torque; >1 when rated current
	// exceeds what the driver can deliver (output saturates at 255).
	ampPerPercent = (ratedCurrentA * 0.01f / fullScaleCurrentA) * 255.0f;
}

void TorqueController::resetTrackingFromEncoder(void)
{
	if (parent == nullptr)
		return;
	uint16_t raw = parent->encoder.getAbsoluteAngleRaw();
	lastRawAbs = raw;
	mechCounts = (int32_t)raw;
	zeroCounts = (int32_t)raw;
	posVelDegS = 0.0f;
	posHatDeg = 0.0f;
	posHatInit = 1;
	dampPosHatDeg = 0.0f;
	dampVelDegS = 0.0f;
	integralPct = 0.0f;
	holdLatched = false;
	resetTrimPulse(true);
}

void TorqueController::start(void)
{
	if (parent == nullptr)
		return;
	parent->encoder.sample();
	resetTrackingFromEncoder();
	slowCounter = 0;
	refAngleDeg = 0.0f;
	targetAngleDeg = 0.0f;
	refVelDegS = 0.0f;
	immediateRef = false;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	torqueSetPct = 0.0f;
	torqueCmdPct = 0.0f;
	actTorquePct = 0.0f;
	compTorquePct = 0.0f;
	integralPct = 0.0f;
	holdLatched = false;
	compSaturated = false;
	currentSaturated = false;
	otpwActive = false;
	fault = 0;
	encoderFailures = 0;
	runawayTicks = 0;
	drvCheckDiv = 0;
	overrunCount = 0;
	lastEntryCycle = 0;
	lastCurA = 0;
	lastCurB = 0;
	parent->driver.setDirectCurrents(0, 0);
	parent->driver.enableDriver(true);
	outputsEnabled = true;
	currentDirty = true;
	running = true;
}

void TorqueController::resume(void)
{
	if (parent == nullptr)
		return;
	// Called after the driver was returned to step/direction mode. Restore
	// direct-current mode and keep the mechanical zero reference by integrating
	// the encoder delta since torque control was left.
	parent->driver.configureDirect(irunMaxForRated);
	parent->encoder.sample();
	uint16_t raw = parent->encoder.getAbsoluteAngleRaw();
	int32_t delta = wrapDelta15((int32_t)raw - (int32_t)lastRawAbs);
	mechCounts += delta;
	lastRawAbs = raw;
	slowCounter = 0;
	float pos = getPositionDeg();
	refAngleDeg = pos;
	targetAngleDeg = pos;
	refVelDegS = 0.0f;
	immediateRef = false;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	torqueSetPct = 0.0f;
	torqueCmdPct = 0.0f;
	actTorquePct = 0.0f;
	compTorquePct = 0.0f;
	integralPct = 0.0f;
	holdLatched = false;
	compSaturated = false;
	currentSaturated = false;
	otpwActive = false;
	encoderFailures = 0;
	runawayTicks = 0;
	drvCheckDiv = 0;
	lastEntryCycle = 0;
	lastCurA = 0;
	lastCurB = 0;
	posVelDegS = 0.0f;
	posHatInit = 0;
	fault &= ~(1 | 2 | 8);
	parent->driver.setDirectCurrents(0, 0);
	parent->driver.enableDriver(true);
	outputsEnabled = true;
	currentDirty = true;
	running = true;
}

void TorqueController::applyZeroCurrentsAndDisable(void)
{
	if (parent)
	{
		parent->driver.setDirectCurrents(0, 0);
		parent->driver.enableDriver(false);
	}
	lastCurA = 0;
	lastCurB = 0;
	currentDirty = true;
	actTorquePct = 0.0f;
	compTorquePct = 0.0f;
	torqueCmdPct = 0.0f;
	currentA = 0.0f;
	outputsEnabled = false;
}

void TorqueController::stop(void)
{
	running = false;
	outputsEnabled = false;
	torqueSetPct = 0.0f;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	immediateRef = false;
	lastEntryCycle = 0;
	applyZeroCurrentsAndDisable();
}

void TorqueController::freewheel(void)
{
	outputsEnabled = false;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	immediateRef = false;
	torqueSetPct = 0.0f;
	applyZeroCurrentsAndDisable();
}

void TorqueController::enableOutputs(void)
{
	if (parent == nullptr)
		return;
	if (!running)
	{
		parent->encoder.sample();
		resetTrackingFromEncoder();
		running = true;
	}
	parent->driver.setDirectCurrents(0, 0);
	parent->driver.enableDriver(true);
	lastCurA = 0;
	lastCurB = 0;
	currentDirty = true;
	outputsEnabled = true;
	lastEntryCycle = 0;
	otpwActive = false;
	fault &= ~(1 | 2 | 8);
	encoderFailures = 0;
	runawayTicks = 0;
	holdLatched = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
}

void TorqueController::tripOutputs(uint8_t bit)
{
	fault |= bit;
	running = false;
	lastEntryCycle = 0;
	// Re-arm safely: never resume an old torque/target command after a
	// protection trip. The application has to command a new torque/position
	// after enableOutputs().
	torqueSetPct = 0.0f;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	immediateRef = false;
	integralPct = 0.0f;
	holdLatched = false;
	applyZeroCurrentsAndDisable();
}

void TorqueController::clearFault(void)
{
	fault = 0;
	encoderFailures = 0;
	runawayTicks = 0;
}

void TorqueController::setDirectVectorCurrents(float torquePct, uint16_t rawAbs)
{
	// theta_e increases with the sensor raw angle when electroSign=+1, with the
	// calibrated offset such that the rotor aligns with stator vector angle 0
	// when theta_e = 0. Positive torque uses the current vector at theta_e+90deg.
	float thetaE = (float)electroSign * (float)polePeriods * (2.0f * (float)M_PI) *
					   ((float)rawAbs / 32768.0f) +
				   elecOffsetRad;
	float s = sinf(thetaE);
	float c = cosf(thetaE);
	float amp = torquePct * ampPerPercent; // 1 % rated torque -> ampPerPercent (clamped to +/-255)
	int32_t a = (int32_t)lroundf(-amp * s);
	int32_t b = (int32_t)lroundf(amp * c);
	if (a > 255)
		a = 255;
	else if (a < -255)
		a = -255;
	if (b > 255)
		b = 255;
	else if (b < -255)
		b = -255;

	if (a != lastCurA || b != lastCurB || currentDirty)
	{
		parent->driver.setDirectCurrents((int16_t)a, (int16_t)b);
		lastCurA = (int16_t)a;
		lastCurB = (int16_t)b;
		currentDirty = false;
	}
}

/* -------------------------------------------------------------------------- */
/* Fast loop: encoder tracking + direct current vector update                 */
/* -------------------------------------------------------------------------- */
void TorqueController::fastLoop(void)
{
	if (!running || parent == nullptr)
		return;

#if defined(ARDUINO_ARCH_STM32)
	uint32_t entryCycle = DWT->CYCCNT;
	uint32_t periodCycles = SystemCoreClock / (uint32_t)TORQUE_FAST_HZ;
	if (lastEntryCycle != 0)
	{
		uint32_t elapsed = entryCycle - lastEntryCycle;
		// A tick arriving later than 1.5 periods means at least one 5 kHz
		// update was missed (long ISR, blocked interrupts, flash operation).
		if (elapsed > periodCycles + (periodCycles >> 1))
		{
			overrunCount++;
		}
	}
	lastEntryCycle = entryCycle;
	uint32_t t0 = entryCycle;
#endif

	if (!parent->encoder.sample())
	{
		if (outputsEnabled && ++encoderFailures > 20)
		{
			tripOutputs(1);
		}
		return;
	}
	encoderFailures = 0;

	uint16_t raw = parent->encoder.getAbsoluteAngleRaw();
	int32_t delta = wrapDelta15((int32_t)raw - (int32_t)lastRawAbs);
	mechCounts += delta;
	lastRawAbs = raw;

	if (outputsEnabled)
	{
		setDirectVectorCurrents(actTorquePct, raw);
	}

	if (++slowCounter >= TORQUE_SLOW_DIV)
	{
		slowCounter = 0;
		slowLoop();
	}

#if defined(ARDUINO_ARCH_STM32)
	loopTimeUs = (DWT->CYCCNT - t0) / (SystemCoreClock / 1000000UL);
	if (loopTimeUs > maxLoopTimeUs)
		maxLoopTimeUs = loopTimeUs;
#endif
}

float TorqueController::lookupDetentPct(uint16_t rawAbs) const
{
	// 2048 bins over 32768 raw counts -> 16 counts per bin.
	uint16_t idx = rawAbs >> 4;
	uint16_t frac = rawAbs & 15;
	uint16_t idx2 = (uint16_t)((idx + 1) & (TORQUE_DETENT_BINS - 1));
	float v1 = (float)detentTable[idx];
	float v2 = (float)detentTable[idx2];
	float v = v1 + (v2 - v1) * ((float)frac * (1.0f / 16.0f));
	return v * TORQUE_DETENT_LSB_PCT * detentScale;
}

/* -------------------------------------------------------------------------- */
/* Slow loop: strict position/torque policy + compensation                    */
/* -------------------------------------------------------------------------- */
void TorqueController::slowLoop(void)
{
	if (parent == nullptr || !running)
		return;

	const float dt = (float)TORQUE_SLOW_DIV / TORQUE_FAST_HZ;
	float pos = getPositionDeg();

	// Alpha-beta observer for a low-noise velocity estimate. The observer
	// predicts position from velocity, then corrects both states from the
	// encoder position. At 5 kHz, alpha=0.2/0.02 gives ~112 Hz bandwidth
	// with ~0.3 deg/s quantization noise (vs. several deg/s for differentiating
	// a single quantized sample).
	if (!posHatInit)
	{
		posHatDeg = pos;
		posVelDegS = 0.0f;
		dampPosHatDeg = pos;
		dampVelDegS = 0.0f;
		posHatInit = 1;
	}
	else
	{
		posHatDeg += posVelDegS * dt;
		float residual = pos - posHatDeg;
		posHatDeg += 0.2f * residual;
		posVelDegS += 0.02f * residual / dt;

		// Wide-bandwidth observer for derivative feedback. At 5 kHz,
		// alpha=0.8 / beta=0.2 gives ~356 Hz natural frequency (zeta ~0.89).
		dampPosHatDeg += dampVelDegS * dt;
		float dampResidual = pos - dampPosHatDeg;
		dampPosHatDeg += 0.8f * dampResidual;
		dampVelDegS += 0.2f * dampResidual / dt;
	}

	// Runaway supervision. In position mode the shaft may legitimately be
	// forced externally at high speed; never shut the driver off for that.
	// Only monitor torque-only mode, with a high threshold and 200 ms
	// persistence, to catch a genuine out-of-control commutation fault.
	if (outputsEnabled && !positionMode && fabsf(posVelDegS) > 5000.0f)
	{
		if (++runawayTicks > 1000)
		{
			tripOutputs(8);
			return;
		}
	}
	else
	{
		runawayTicks = 0;
	}

	// Driver fault supervision at 10 Hz while outputs are active.
	if (outputsEnabled && ++drvCheckDiv >= 500)
	{
		drvCheckDiv = 0;
		uint32_t ds = (uint32_t)parent->driver.readRegister(DRV_STATUS);
		if (ds & ((1UL << 25) | (1UL << 27) | (1UL << 28)))
		{
			tripOutputs(2);
			return;
		}
		otpwActive = (ds & (1UL << 26)) != 0;
		if (otpwActive)
		{
			fault |= 4; // overtemperature pre-warning (torque is derated below)
		}
	}

	if (!outputsEnabled)
	{
		torqueCmdPct = 0.0f;
		actTorquePct = 0.0f;
		compTorquePct = 0.0f;
		currentA = 0.0f;
		compSaturated = false;
		return;
	}

	float netTorque = 0.0f;
	float compFade = 1.0f;
	uint16_t rawAbs = lastRawAbs;

	if (positionMode)
	{
		if (!immediateRef)
		{
			if (velocityMode)
			{
				float desiredVel = targetVelDegS;
				if (desiredVel > maxVelDegS)
					desiredVel = maxVelDegS;
				else if (desiredVel < -maxVelDegS)
					desiredVel = -maxVelDegS;
				float dv = desiredVel - refVelDegS;
				float maxdv = maxAccDegS2 * dt;
				if (dv > maxdv)
					dv = maxdv;
				else if (dv < -maxdv)
					dv = -maxdv;
				refVelDegS += dv;
				refAngleDeg += refVelDegS * dt;
				targetAngleDeg = refAngleDeg;
			}
			else
			{
			// Velocity/acceleration-limited reference trajectory.
			float perr = targetAngleDeg - refAngleDeg;
			float desiredVel = perr * 20.0f;
			if (desiredVel > maxVelDegS)
				desiredVel = maxVelDegS;
			else if (desiredVel < -maxVelDegS)
				desiredVel = -maxVelDegS;

			float dv = desiredVel - refVelDegS;
			float maxdv = maxAccDegS2 * dt;
			if (dv > maxdv)
				dv = maxdv;
			else if (dv < -maxdv)
				dv = -maxdv;
			refVelDegS += dv;

			float newRef = refAngleDeg + refVelDegS * dt;
			if ((targetAngleDeg - refAngleDeg) * (targetAngleDeg - newRef) < 0.0f)
			{
				newRef = targetAngleDeg;
				refVelDegS = 0.0f;
			}
			refAngleDeg = newRef;
			}
		}
		else
		{
			refVelDegS = 0.0f;
		}

		float err = refAngleDeg - pos;
		float tlim = complianceLimitPct;
		if (torqueLimitPct < tlim)
			tlim = torqueLimitPct;
		if (tlim < 0.0f)
			tlim = 0.0f;

		float y = yieldBandDeg;
		if (y < 0.001f)
			y = 0.001f;
		// Automatic stiffness is limited to AUTO_KP_MAX. Above ~4.5 %/deg the
		// unloaded rotor's ~100 Hz mechanical resonance is essentially undamped
		// (the old 8 %/deg cap produced a sustained +/-1 deg limit cycle on the
		// bench unit). Higher torque limits widen the effective yield band so
		// the plateau still starts at exactly tlim.
		if (!useManualKp)
		{
			float yMin = tlim / AUTO_KP_MAX;
			if (y < yMin)
				y = yMin;
		}
		else if (kpPos > 0.01f)
		{
			// Manual gains stay continuous: the spring saturates at tlim here.
			y = tlim / kpPos;
			if (y < 0.02f)
				y = 0.02f;
		}
		float kp = useManualKp ? kpPos : (tlim / y);
		effectiveYieldBandDeg = y;

		if (fabsf(err) > y)
		{
			// Constant-torque plateau toward the reference. No velocity or
			// integrator contribution is allowed here.
			netTorque = (err > 0.0f) ? tlim : -tlim;
			holdLatched = false;
			compFade = 1.0f;
			// Freeze the integrator, but bleed it slowly so stale trim does not
			// upset the transition back into the yield band.
			integralPct *= 0.998f;
		}
		else
		{
			float ae = fabsf(err);
			float absVel = fabsf(posVelDegS);
			bool velocityMoving = velocityMode && targetVelDegS != 0.0f;

			if (trimEnabled)
			{
				// Precision trim replaces the zero-torque quiet-hold relay.
				// The spring/damping torque below stays continuous. A bounded
				// bias is an adaptive friction trim: it ramps slowly while the
				// shaft is stuck outside the deadband, then bleeds away while
				// the shaft is moving instead of charging to breakaway and
				// releasing all at once. Inside the deadband it is held (so a
				// detent does not have to be fought with a periodic relay).
				holdLatched = false;
				bool targetSettled = !velocityMode && !immediateRef &&
									 fabsf(targetAngleDeg - refAngleDeg) < 0.002f &&
									 fabsf(refVelDegS) < 0.05f;
				float dir = (err > 0.0f) ? 1.0f : -1.0f;
				float biasCap = trimMaxPct;
				if (tlim < biasCap)
					biasCap = tlim;
				auto bleedBias = [this, dt](float ratePctPerSec)
				{
					float step = ratePctPerSec * dt;
					if (trimBiasPct > step)
						trimBiasPct -= step;
					else if (trimBiasPct < -step)
						trimBiasPct += step;
					else
						trimBiasPct = 0.0f;
				};

				if (!targetSettled || ae > trimEnterDeg)
				{
					bleedBias(trimBleedPctPerSec);
					trimState = 0;
				}
				else
				{
					bool moving = absVel > trimMoveVelDegS;
					if (ae <= trimExitDeg)
					{
						// Hold the learned bias inside the deadband (hysteresis
						// band); only bleed if the shaft is actually moving.
						if (moving)
							bleedBias(trimBleedPctPerSec);
						trimState = 0;
					}
					else if (trimBiasPct * dir < 0.0f)
					{
						// Bias points the wrong way (overshoot): unwind quickly.
						bleedBias(trimBleedPctPerSec * (moving ? 4.0f : 2.0f));
						trimState = 1;
					}
					else if (!moving)
					{
						if (trimBiasPct == 0.0f)
							trimPulseCount++;
						float rate = trimRampPctPerSec + kiPos * ae;
						trimBiasPct += dir * rate * dt;
						if (trimBiasPct > biasCap)
							trimBiasPct = biasCap;
						else if (trimBiasPct < -biasCap)
							trimBiasPct = -biasCap;
						trimState = 1;
					}
					else
					{
						// Moving: stop charging and bleed the bias so kinetic
						// friction does not carry the shaft through the target.
						float bleedRate = trimBleedPctPerSec;
						if (absVel > 20.0f)
							bleedRate *= 4.0f;
						bleedBias(bleedRate);
						trimState = 1;
					}
				}
			}
			else
			{
				// Legacy quiet hold: zero drive inside enterDeg/enter speed until
				// the error or speed leaves the exit thresholds.
				if (!velocityMoving && !holdLatched && ae <= holdEnterDeg && absVel < holdEnterVelDegS)
				{
					holdLatched = true;
					integralPct = 0.0f;
				}
				else if (holdLatched && (ae > holdExitDeg || absVel > holdExitVelDegS))
				{
					holdLatched = false;
				}
			}

			if (holdLatched)
			{
				netTorque = 0.0f;
				integralPct = 0.0f;
				compFade = 0.0f;
			}
			else
			{
				float spring = kp * err;
				if (spring > tlim)
					spring = tlim;
				else if (spring < -tlim)
					spring = -tlim;

				float fric = 0.0f;
				if (frictionCompPct > 0.0f && ae > frictionDeadbandDeg)
				{
					float ramp = frictionRampDeg;
					if (ramp < 0.005f)
						ramp = 0.005f;
					float s = (ae - frictionDeadbandDeg) / ramp;
					if (s > 1.0f)
						s = 1.0f;
					fric = (err > 0.0f ? 1.0f : -1.0f) * frictionCompPct * s;
				}

				// Conditional integration: only while clearly outside the quiet
				// hold band, below 5 deg/s, and with spring headroom. With trim
				// enabled the slow creep pulse is the only trim inside
				// trimEnterDeg, so the old integrator is bled out there.
				bool integratorAllowed = !trimEnabled || ae > trimEnterDeg;
				if (kiPos > 0.0001f && integratorAllowed && ae > holdEnterDeg &&
					fabsf(spring) < tlim * 0.90f && fabsf(posVelDegS) < 5.0f)
				{
					integralPct += kiPos * err * dt;
					if (integralPct > integralLimitPct)
						integralPct = integralLimitPct;
					else if (integralPct < -integralLimitPct)
						integralPct = -integralLimitPct;
				}
				if (trimEnabled && ae <= trimEnterDeg)
					integralPct *= 0.999f;
				float damp = kdPos * dampVelDegS;
				netTorque = spring + fric - damp + integralPct + trimBiasPct;
				if (netTorque > tlim)
					netTorque = tlim;
				else if (netTorque < -tlim)
					netTorque = -tlim;

				// Fade detent compensation near the reference: full strength
				// on the plateau, smoothly zero at the reference.
				float s = ae / y;
				if (s > 1.0f)
					s = 1.0f;
				compFade = s * s * (3.0f - 2.0f * s);
			}
		}
	}
	else
	{
		netTorque = torqueSetPct;
		if (netTorque > torqueLimitPct)
			netTorque = torqueLimitPct;
		else if (netTorque < -torqueLimitPct)
			netTorque = -torqueLimitPct;
	}

	// Angle-indexed detent compensation changes coil current, not the net
	// commanded shaft torque. The actuator current is capped at 100 % rated.
	float comp = 0.0f;
	if (detentCompEnabled && detentTableValid)
		comp = lookupDetentPct(rawAbs) * compFade;

	float act = netTorque + comp;
	compSaturated = false;
	// Over-temperature pre-warning derates the maximum coil command to 70 %.
	float actMax = otpwActive ? TORQUE_OTPW_DERATE_PCT : 100.0f;
	if (act > actMax)
	{
		act = actMax;
		compSaturated = true;
	}
	else if (act < -actMax)
	{
		act = -actMax;
		compSaturated = true;
	}

	torqueCmdPct = netTorque;
	compTorquePct = comp;
	actTorquePct = act;
	// Actual coil current: requested % of rated current, limited by the
	// driver's full-scale current set by IRUN/IHOLD.
	float requestedA = fabsf(act) * 0.01f * ratedCurrentA;
	currentSaturated = (requestedA > (fullScaleCurrentA + 0.0005f));
	currentA = (requestedA > fullScaleCurrentA) ? fullScaleCurrentA : requestedA;
}

/* -------------------------------------------------------------------------- */
/* Calibration                                                                */
/* -------------------------------------------------------------------------- */
bool TorqueController::calibrateElectricalOffset(void)
{
	if (parent == nullptr)
		return false;

	// Pause timer context (if any) and take direct control of the driver.
	parent->driver.setDirectCurrents(0, 0);
	parent->driver.enableDriver(true);
	delay(5);

	const float ampPct = 40.0f; // 40 % of rated current (mapped through the real driver scale)
	int32_t amp = (int32_t)lroundf(ampPct * ampPerPercent);
	if (amp > 255) amp = 255;
	if (amp < -255) amp = -255;
	calibrationFault = 0;
	calR0 = -1;
	calRp = -1;
	calRn = -1;
	calDp = 0;
	calDn = 0;

	// Read an averaged absolute angle; wrap-safe around the first sample.
	auto readAngleAvg = [this]() -> int32_t
	{
		int32_t first = 0;
		int n = 0;
		int32_t sum = 0;
		for (int i = 0; i < 20; i++)
		{
			if (parent->encoder.sample())
			{
				int32_t r = (int32_t)parent->encoder.getAbsoluteAngleRaw();
				if (n == 0)
					first = r;
				sum += wrapDelta15(r - first);
				n++;
			}
			delay(4);
		}
		if (n == 0)
			return -1;
		int32_t avg = first + (int32_t)lroundf((float)sum / (float)n);
		avg %= 32768;
		if (avg < 0)
			avg += 32768;
		return avg;
	};

	// Hold three fixed stator current vectors: 0, +90 and -90 electrical.
	// The +/-90 equilibria must lie on opposite sides of the 0 equilibrium
	// with comparable magnitude; otherwise refuse torque mode.
	parent->driver.setDirectCurrents((int16_t)amp, 0);
	delay(350);
	int32_t r0 = readAngleAvg();

	parent->driver.setDirectCurrents(0, (int16_t)amp);
	delay(350);
	int32_t rp = readAngleAvg();

	// Move from +90 deg to -90 deg electrical the short way round (through 0
	// and -180) in 45 deg steps. Jumping straight by 180 deg leaves the rotor
	// equidistant between the backward and forward equilibria; on a free motor
	// it often takes the forward branch (+3 full steps instead of -1), which
	// physically walks the shaft forward and used to fail the sign test.
	int32_t q = (int32_t)lroundf((float)amp * 0.70710678f);
	parent->driver.setDirectCurrents((int16_t)q, (int16_t)q);
	delay(120);
	parent->driver.setDirectCurrents((int16_t)amp, 0);
	delay(120);
	parent->driver.setDirectCurrents((int16_t)q, (int16_t)(-q));
	delay(120);
	parent->driver.setDirectCurrents(0, (int16_t)(-amp));
	delay(350);
	int32_t rn = readAngleAvg();

	calR0 = r0;
	calRp = rp;
	calRn = rn;
	calDp = (r0 >= 0 && rp >= 0) ? wrapDelta15(rp - r0) : 0;
	calDn = (r0 >= 0 && rn >= 0) ? wrapDelta15(rn - r0) : 0;

	parent->driver.setDirectCurrents(0, 0);
	delay(5);
	parent->driver.enableDriver(false);

	if (r0 < 0 || rp < 0 || rn < 0)
	{
		calibrationFault = 1; // encoder read failed
		return false;
	}

	int32_t dpRaw = wrapDelta15(rp - r0);
	int32_t dnRaw = wrapDelta15(rn - r0);
	int32_t fullSteps = (parent->fullSteps > 0) ? (int32_t)parent->fullSteps : 200;
	int32_t expectedPolePeriods = fullSteps / 4;
	if (expectedPolePeriods < 1)
		expectedPolePeriods = 50;
	// An electrical cycle spans four full steps. The -90 deg vector applied
	// from the +90 deg equilibrium is 180 deg electrical away, so the rotor can
	// reach the same electrical equilibrium two full steps backward OR two full
	// steps forward (+3 full steps from the 0 equilibrium). The latter used to
	// fail the sign test even though the commutation angle is identical modulo
	// one electrical cycle. Unwrap both measured deltas to the branch nearest
	// their expected +/- one-full-step equilibrium.
	int32_t elecPeriodCounts = 32768 / expectedPolePeriods;
	int32_t fullStepCounts = 32768 / fullSteps;
	auto unwrapToExpected = [elecPeriodCounts](int32_t d, int32_t expectedDelta) -> int32_t
	{
		int32_t best = d;
		int32_t bestErr = abs(d - expectedDelta);
		for (int32_t k = -2; k <= 2; k++)
		{
			if (k == 0)
				continue;
			int32_t cand = d + k * elecPeriodCounts;
			int32_t e = abs(cand - expectedDelta);
			if (e < bestErr)
			{
				best = cand;
				bestErr = e;
			}
		}
		return best;
	};
	int32_t dp = unwrapToExpected(dpRaw, fullStepCounts);
	int32_t dn = unwrapToExpected(dnRaw, -fullStepCounts);
	int32_t expected = 32768 / fullSteps;
	int32_t minMove = expected / 5; // 0.2 full step minimum
	if (minMove < 8)
		minMove = 8;

	// Check movement before the sign test so a stuck rotor reports "did not
	// move enough" (3) instead of being mislabelled as a wrong-side result (2).
	if (abs(dp) < minMove || abs(dn) < minMove)
	{
		calibrationFault = 3; // rotor did not move enough
		return false;
	}
	// Opposite signs and balanced magnitudes (0.35..2.8 ratio) reject a stuck,
	// one-sided or ambiguous rotor.
	if ((dp > 0) == (dn > 0))
	{
		calibrationFault = 2; // rotor did not settle on opposite sides
		return false;
	}
	int32_t magMax = (abs(dp) > abs(dn)) ? abs(dp) : abs(dn);
	int32_t magMin = (abs(dp) < abs(dn)) ? abs(dp) : abs(dn);
	if ((float)magMin < 0.35f * (float)magMax)
	{
		calibrationFault = 4; // asymmetric +/-90 deg response
		return false;
	}

	// Estimate the true zero from the 0-vector reading and the midpoint of
	// the two +/-90 readings (on their unwrapped branches) to reduce
	// friction/detent bias.
	int32_t rpAdj = r0 + dp;
	int32_t rnAdj = r0 + dn;
	int32_t mid = rpAdj + wrapDelta15(rnAdj - rpAdj) / 2;
	mid %= 32768;
	if (mid < 0)
		mid += 32768;
	int32_t centerDelta = wrapDelta15(mid - r0);
	int32_t center = r0 + centerDelta / 2;
	center %= 32768;
	if (center < 0)
		center += 32768;

	polePeriods = expectedPolePeriods;
	// Quiet hold band scaled to the motor geometry: 0.18 full step enter,
	// 0.27 full step exit (0.324/0.486 deg for a 200-step motor).
	if (parent->fullSteps > 0)
	{
		holdEnterDeg = 0.18f * 360.0f / (float)parent->fullSteps;
		holdExitDeg = 1.5f * holdEnterDeg;
	}
	elecZeroRaw = (uint16_t)center;
	electroSign = (dp > 0) ? 1 : -1;
	elecOffsetRad = -(float)electroSign * (float)polePeriods * (2.0f * (float)M_PI) *
					((float)center / 32768.0f);
	// Normalise offset to [-pi, pi) for numerical cleanliness.
	while (elecOffsetRad >= (float)M_PI)
		elecOffsetRad -= 2.0f * (float)M_PI;
	while (elecOffsetRad < -(float)M_PI)
		elecOffsetRad += 2.0f * (float)M_PI;

	resetTrackingFromEncoder();
	return true;
}

bool TorqueController::calibrateCogging(void)
{
	if (parent == nullptr || !running || !outputsEnabled || positionMode == false)
		return false;
	if (!parent->encoder.sample())
		return false;

	static int32_t sum[TORQUE_DETENT_BINS];
	static uint16_t cnt[TORQUE_DETENT_BINS];
	memset(sum, 0, sizeof(sum));
	memset(cnt, 0, sizeof(cnt));

	bool savedComp = detentCompEnabled;
	detentCompEnabled = false;

	// Slow self-driven forward/reverse sweeps. The signed average of the
	// commanded torque at the same absolute angle cancels Coulomb friction
	// and leaves the angle-periodic load torque. This is a fallback for an
	// uncoupled motor; the rig calibration uses the coupling torque sensor.
	float startPos = getPositionDeg();
	const float sweepDeg = 720.0f;
	const float rateDegS = 30.0f;
	const uint32_t stepUs = 1000;
	const uint32_t stepsFwd = (uint32_t)(sweepDeg / rateDegS * 1000.0f);
	uint32_t lastStep = micros();

	// Save state
	float savedMaxVel = maxVelDegS;
	float savedMaxAcc = maxAccDegS2;
	float savedCompliance = complianceLimitPct;
	float savedKi = kiPos;
	bool savedImmediate = immediateRef;
	immediateRef = true;
	kiPos = 0.0f;
	maxVelDegS = 1000.0f;
	maxAccDegS2 = 100000.0f;
	complianceLimitPct = 50.0f;

	float ref = startPos;
	setPositionImmediate(ref);
	delay(200);

	for (int pass = 0; pass < 2; pass++)
	{
		float dir = (pass == 0) ? 1.0f : -1.0f;
		float target = startPos + dir * sweepDeg;
		lastStep = micros();
		while ((target - ref) * dir > 0.0f)
		{
			uint32_t now = micros();
			if ((uint32_t)(now - lastStep) >= stepUs)
			{
				lastStep = now;
				ref += dir * rateDegS * 0.001f;
				setPositionImmediate(ref);
			}
			// Record once the reference has ramped away from the endpoints.
			if (fabsf(ref - startPos) > 5.0f && fabsf(ref - target) > 5.0f)
			{
				int16_t q = (int16_t)(torqueCmdPct * 10.0f);
				uint16_t idx = (uint16_t)(lastRawAbs >> 4) & (TORQUE_DETENT_BINS - 1);
				if (cnt[idx] < 60000)
				{
					sum[idx] += q;
					cnt[idx]++;
				}
			}
		}
		delay(150);
	}

	// Build table with coverage check.
	uint16_t covered = 0;
	int64_t total = 0;
	int64_t totalCnt = 0;
	for (uint16_t i = 0; i < TORQUE_DETENT_BINS; i++)
	{
		if (cnt[i] >= 4)
		{
			covered++;
			total += sum[i];
			totalCnt += cnt[i];
		}
	}
	bool ok = (covered > (TORQUE_DETENT_BINS * 3 / 4));
	if (ok)
	{
		float meanQ = (float)total / (float)totalCnt; // in 0.1 % units
		// Circular 3-bin smoothing through a small temporary line buffer.
		static int16_t tmp[TORQUE_DETENT_BINS];
		memset(tmp, 0, sizeof(tmp));
		for (uint16_t i = 0; i < TORQUE_DETENT_BINS; i++)
		{
			if (cnt[i] >= 4)
			{
				int16_t q = (int16_t)((float)sum[i] / (float)cnt[i]);
				int16_t compQ = (int16_t)lroundf(-((float)q - meanQ));
				tmp[i] = compQ;
			}
			else
			{
				tmp[i] = 0;
			}
		}
		for (uint16_t i = 0; i < TORQUE_DETENT_BINS; i++)
		{
			uint16_t im = (uint16_t)((i + TORQUE_DETENT_BINS - 1) & (TORQUE_DETENT_BINS - 1));
			uint16_t ip = (uint16_t)((i + 1) & (TORQUE_DETENT_BINS - 1));
			if (cnt[i] >= 4)
			{
				float v = ((float)tmp[im] + 2.0f * (float)tmp[i] + (float)tmp[ip]) * 0.25f;
				detentTable[i] = (int16_t)lroundf(v * 10.0f); // 0.1 % -> 0.01 %
			}
		}
		detentTableValid = true;
	}

	detentCompEnabled = savedComp && ok ? savedComp : false;
	// Restore state
	immediateRef = savedImmediate;
	maxVelDegS = savedMaxVel;
	maxAccDegS2 = savedMaxAcc;
	complianceLimitPct = savedCompliance;
	kiPos = savedKi;
	integralPct = 0.0f;
	targetAngleDeg = refAngleDeg = startPos;
	return ok;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */
void TorqueController::setTorquePercent(float percent)
{
	if (percent > 100.0f)
		percent = 100.0f;
	else if (percent < -100.0f)
		percent = -100.0f;
	positionMode = false;
	velocityMode = false;
	targetVelDegS = 0.0f;
	immediateRef = false;
	torqueSetPct = percent;
	resetTrimPulse(true);
}

void TorqueController::setVelocityDegS(float degPerSec)
{
	if (!isfinite(degPerSec))
		degPerSec = 0.0f;
	if (degPerSec > maxVelDegS)
		degPerSec = maxVelDegS;
	else if (degPerSec < -maxVelDegS)
		degPerSec = -maxVelDegS;
	if (!positionMode || !velocityMode)
	{
		positionMode = true;
		velocityMode = true;
		immediateRef = false;
		float pos = getPositionDeg();
		refAngleDeg = pos;
		targetAngleDeg = pos;
		refVelDegS = 0.0f;
		integralPct = 0.0f;
		holdLatched = false;
	}
	resetTrimPulse(true);
	targetVelDegS = degPerSec;
}

void TorqueController::setTorqueLimit(float percent)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	torqueLimitPct = percent;
}

void TorqueController::setComplianceTorque(float percent)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	if (fabsf(percent - complianceLimitPct) > 0.001f)
	{
		complianceLimitPct = percent;
		integralPct = 0.0f; // bump-less limit changes: drop old trim
		resetTrimPulse(false);
	}
}

void TorqueController::setPositionDeg(float degrees)
{
	if (!positionMode || velocityMode)
	{
		positionMode = true;
		velocityMode = false;
		targetVelDegS = 0.0f;
		refAngleDeg = getPositionDeg();
		refVelDegS = 0.0f;
		integralPct = 0.0f;
	}
	immediateRef = false;
	holdLatched = false;
	resetTrimPulse(true);
	targetAngleDeg = degrees;
}

void TorqueController::setPositionImmediate(float degrees)
{
	if (!positionMode || velocityMode)
	{
		positionMode = true;
		velocityMode = false;
		targetVelDegS = 0.0f;
		refAngleDeg = getPositionDeg();
		refVelDegS = 0.0f;
		integralPct = 0.0f;
	}
	immediateRef = true;
	holdLatched = false;
	resetTrimPulse(true);
	targetAngleDeg = degrees;
	refAngleDeg = degrees;
	refVelDegS = 0.0f;
}

void TorqueController::setPositionGains(float kp, float kd, float ki)
{
	kpPos = kp;
	kdPos = kd;
	kiPos = ki;
	useManualKp = true;
	responseLevel = 0; // manual gains, no automatic preset active
}

void TorqueController::setResponse(uint8_t level)
{
	if (level < 1)
		level = 1;
	if (level > 5)
		level = 5;

	// Automatic stiffness (T_limit / yield band) with preset integral trim and
	// a small wide-band derivative term. With AUTO_KP_MAX the rotor resonance
	// is stable; the derivative term damps the residual approach overshoot.
	static const float kiTable[5] = {2.0f, 3.5f, 5.0f, 6.5f, 8.0f};
	static const float kdTable[5] = {0.012f, 0.012f, 0.012f, 0.012f, 0.012f};
	useManualKp = false;
	kiPos = kiTable[level - 1];
	kdPos = kdTable[level - 1];
	responseLevel = level;
}

void TorqueController::setCoggingComp(bool enable)
{
	detentCompEnabled = enable;
}

void TorqueController::setCoggingScale(float scale)
{
	detentScale = scale;
}

void TorqueController::setStictionComp(float percent, float deadbandDeg, float rampDeg)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	if (deadbandDeg < 0.0f)
		deadbandDeg = 0.0f;
	if (deadbandDeg > 5.0f)
		deadbandDeg = 5.0f;
	if (rampDeg < 0.005f)
		rampDeg = 0.005f;
	frictionCompPct = percent;
	frictionDeadbandDeg = deadbandDeg;
	frictionRampDeg = rampDeg;
}

void TorqueController::setHoldBand(float enterDeg, float exitDeg)
{
	if (enterDeg < 0.0f)
		enterDeg = 0.0f;
	if (enterDeg > 2.0f)
		enterDeg = 2.0f;
	if (exitDeg < 0.0f)
		exitDeg = enterDeg * 2.0f;
	if (exitDeg < enterDeg)
		exitDeg = enterDeg;
	holdEnterDeg = enterDeg;
	holdExitDeg = exitDeg;
}

void TorqueController::setHoldBandSpeed(float enterDegPerSec, float exitDegPerSec)
{
	if (enterDegPerSec < 0.0f)
		enterDegPerSec = 0.0f;
	if (exitDegPerSec < enterDegPerSec)
		exitDegPerSec = enterDegPerSec;
	holdEnterVelDegS = enterDegPerSec;
	holdExitVelDegS = exitDegPerSec;
}

void TorqueController::setTrimEnabled(bool enable)
{
	trimEnabled = enable;
	holdLatched = false;
	resetTrimPulse(true);
}

void TorqueController::setTrimParams(float deadbandDeg, float exitDeg, float enterDeg,
									 float rampPctPerSec, float maxPct)
{
	if (deadbandDeg < 0.0f)
		deadbandDeg = 0.0f;
	if (exitDeg < deadbandDeg)
		exitDeg = deadbandDeg;
	if (enterDeg < exitDeg)
		enterDeg = exitDeg;
	if (rampPctPerSec < 0.05f)
		rampPctPerSec = 0.05f;
	if (rampPctPerSec > 100.0f)
		rampPctPerSec = 100.0f;
	if (maxPct < 0.1f)
		maxPct = 0.1f;
	if (maxPct > 100.0f)
		maxPct = 100.0f;
	trimDeadbandDeg = deadbandDeg;
	trimExitDeg = exitDeg;
	trimEnterDeg = enterDeg;
	trimRampPctPerSec = rampPctPerSec;
	trimMaxPct = maxPct;
	resetTrimPulse(false);
}

void TorqueController::zeroPosition(void)
{
	if (parent == nullptr)
		return;
	noInterrupts();
	zeroCounts = mechCounts;
	targetAngleDeg = 0.0f;
	refAngleDeg = 0.0f;
	refVelDegS = 0.0f;
	velocityMode = false;
	targetVelDegS = 0.0f;
	immediateRef = false;
	integralPct = 0.0f;
	posVelDegS = 0.0f;
	posHatDeg = 0.0f;
	posHatInit = 1;
	dampPosHatDeg = 0.0f;
	dampVelDegS = 0.0f;
	holdLatched = false;
	resetTrimPulse(true);
	interrupts();
}

void TorqueController::setMaxVelAcc(float velDegPerSec, float accDegPerSec2)
{
	maxVelDegS = fabsf(velDegPerSec);
	maxAccDegS2 = fabsf(accDegPerSec2);
}

void TorqueController::setRated(float t, float i)
{
	if (t > 0.0f)
		ratedTorqueNm = t;
	if (i > 0.0f)
		ratedCurrentA = i;

	uint8_t oldIrun = irunMaxForRated;
	updateCurrentScale();
	if (irunMaxForRated != oldIrun && initialized && parent != nullptr)
	{
		parent->driver.setDirectCurrentLimit(irunMaxForRated);
	}
}

void TorqueController::setYieldBandDeg(float deg)
{
	if (deg < 0.02f)
		deg = 0.02f;
	yieldBandDeg = deg;
}
void TorqueController::setFullSteps(uint16_t fullSteps)
{
	if (fullSteps < 4)
		return;
	int32_t newPolePeriods = (int32_t)fullSteps / 4;
	if (newPolePeriods < 1 || newPolePeriods == polePeriods)
		return;
	polePeriods = newPolePeriods;
	// Keep the calibrated rotor electrical zero: recompute the phase offset
	// for the new pole count using the raw angle recorded at calibration.
	elecOffsetRad = -(float)electroSign * (float)polePeriods * (2.0f * (float)M_PI) *
					((float)elecZeroRaw / 32768.0f);
	while (elecOffsetRad >= (float)M_PI)
		elecOffsetRad -= 2.0f * (float)M_PI;
	while (elecOffsetRad < -(float)M_PI)
		elecOffsetRad += 2.0f * (float)M_PI;
}

void TorqueController::setDetentEntry(uint16_t idx, int16_t value)
{
	if (idx < TORQUE_DETENT_BINS)
		detentTable[idx] = value;
}

void TorqueController::clearDetentTable(void)
{
	memset(detentTable, 0, sizeof(detentTable));
	detentTableValid = false;
}

void TorqueController::setDetentTableValid(bool valid)
{
	detentTableValid = valid;
}

float TorqueController::getPositionDeg(void)
{
	return (float)((int32_t)mechCounts - zeroCounts) * (360.0f / 32768.0f);
}

float TorqueController::getTargetErrorDeg(void)
{
	return targetAngleDeg - getPositionDeg();
}

float TorqueController::getElectricalAngleDeg(void) const
{
	float thetaE = (float)electroSign * (float)polePeriods * (2.0f * (float)M_PI) *
					   ((float)lastRawAbs / 32768.0f) +
				   elecOffsetRad;
	float deg = thetaE * (180.0f / (float)M_PI);
	deg = fmodf(deg, 360.0f);
	if (deg < 0.0f)
		deg += 360.0f;
	return deg;
}

int16_t TorqueController::getMSCURACT_A(void)
{
	return parent ? parent->driver.getMSCURACT_A() : 0;
}

int16_t TorqueController::getMSCURACT_B(void)
{
	return parent ? parent->driver.getMSCURACT_B() : 0;
}

uint16_t TorqueController::getMSCNT(void)
{
	return parent ? parent->driver.readMSCNT() : 0;
}
