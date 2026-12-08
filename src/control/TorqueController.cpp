#include "TorqueController.h"
#include "../UstepperS32.h"
#include <math.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

TorqueController::TorqueController()
	: stepPin(LL_GPIO_PIN_9, 9, GPIOA),
	  dirPin(LL_GPIO_PIN_10, 10, GPIOA)
{
}

void TorqueController::init(UstepperS32 *p)
{
	parent = p;

	stepPin.configureOutput();
	dirPin.configureOutput();
	stepPin.reset();
	dirPin.reset();

#if defined(ARDUINO_ARCH_STM32)
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

	fastPeriodUs = (uint32_t)(1000000.0f / TORQUE_FAST_HZ);
	if (fastPeriodUs == 0)
		fastPeriodUs = 50;

	// Put the driver in STEP/DIR mode with 1/16 microsteps.
	parent->driver.configureStepDir(4);
	parent->driver.setIRUN(0);

	running = false;
	CP = 0;
	RP = 0;
	targetLAT = 0;
	torqueSetPct = 0.0f;
	torqueCmdPct = 0.0f;
	positionMode = false;
	elecSign = 1;
	dirSign = 1;
	elecOffsetRaw = 0;
	irun = 0;
	start();
}

void TorqueController::start(void)
{
	CP = 0;
	RP = 0;
	targetLAT = 0;
	slowCounter = 0;
	posZeroOffsetDeg = parent ? parent->encoder.getAngleMoved() : 0.0f;
	lastPosDeg = 0.0f;
	posVelDegS = 0.0f;
	refAngleDeg = 0.0f;
	refVelDegS = 0.0f;
	integralDeg = 0.0f;
	running = true;
}

void TorqueController::stop(void)
{
	running = false;
	targetLAT = 0;
	torqueSetPct = 0.0f;
	torqueCmdPct = 0.0f;
	positionMode = false;
	if (parent)
		parent->driver.setIRUN(0);
}

/* -------------------------------------------------------------------------- */
/* Fast commutation loop (called from the TIM4 interrupt)                     */
/* -------------------------------------------------------------------------- */
void TorqueController::fastLoop(void)
{
	if (!running || parent == nullptr)
		return;

#if defined(ARDUINO_ARCH_STM32)
	uint32_t t0 = DWT->CYCCNT;
#endif

	parent->encoder.sample();

	int32_t raw = (int32_t)parent->encoder.getAngleRaw();
	int32_t r = raw - elecOffsetRaw;
	r %= 32768;
	if (r < 0)
		r += 32768;

	int32_t elecStepsPerRev = (int32_t)parent->fullSteps * TORQUE_N_M;
	int32_t rp = (int32_t)(((int64_t)r * elecStepsPerRev) / 32768);
	rp %= TORQUE_ELECTRICAL_STEPS;
	if (elecSign < 0 && rp != 0)
		rp = TORQUE_ELECTRICAL_STEPS - rp;
	RP = rp;

	int32_t err = targetLAT + RP - CP;
	err = wrapElectrical(err);

	if (err > TORQUE_MAX_BURST)
		err = TORQUE_MAX_BURST;
	if (err < -TORQUE_MAX_BURST)
		err = -TORQUE_MAX_BURST;

	if (err != 0)
	{
		emitSteps(err > 0 ? err : -err, err > 0);
		CP = CP + err;
		CP %= TORQUE_ELECTRICAL_STEPS;
		if (CP < 0)
			CP += TORQUE_ELECTRICAL_STEPS;
	}

	int32_t la = wrapElectrical(CP - RP);
	loadAngleDeg = la * (90.0f / (float)TORQUE_N_M);

	if (++slowCounter >= TORQUE_SLOW_DIV)
	{
		slowCounter = 0;
		slowLoop();
	}

#if defined(ARDUINO_ARCH_STM32)
	loopTimeUs = (DWT->CYCCNT - t0) / (SystemCoreClock / 1000000UL);
#endif
}

/* -------------------------------------------------------------------------- */
/* Slow torque / position loop (called every TORQUE_SLOW_DIV fast cycles)     */
/* -------------------------------------------------------------------------- */
void TorqueController::slowLoop(void)
{
	if (parent == nullptr)
		return;

	const float dt = (float)TORQUE_SLOW_DIV / TORQUE_FAST_HZ;
	float pos = getPositionDeg();
	float rawVel = (pos - lastPosDeg) / dt;
	lastPosDeg = pos;
	// Heavily low-pass the velocity: encoder quantization is 0.011 deg/count,
	// which is ~11 deg/s of noise at the 1 kHz slow-loop rate.
	posVelDegS = 0.98f * posVelDegS + 0.02f * rawVel;

	float torque;

	if (positionMode)
	{
		// Velocity-limited reference trajectory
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

		float err = refAngleDeg - pos;
		integralDeg += err * dt;
		if (kiPos > 0.0001f)
		{
			float ilim = torqueLimitPct / kiPos;
			if (integralDeg > ilim)
				integralDeg = ilim;
			else if (integralDeg < -ilim)
				integralDeg = -ilim;
		}
		else
		{
			integralDeg = 0.0f;
		}

		torque = kpPos * err - kdPos * posVelDegS + kiPos * integralDeg;

		if (fabsf(err) < deadbandDeg && fabsf(posVelDegS) < 1.0f)
		{
			torque = 0.0f;
			integralDeg = 0.0f;
		}

		if (torque > complianceLimitPct)
			torque = complianceLimitPct;
		else if (torque < -complianceLimitPct)
			torque = -complianceLimitPct;

		float springTorque = torque;

		// Continuous Coulomb-friction compensation: while the shaft is
		// stationary and a position error remains, add a torque in the error
		// direction to break static friction. This can exceed the compliance
		// limit but is capped by the safety torque limit below.
		if (!calAccumulate && frictionCompPct > 0.0f &&
			fabsf(err) > 0.2f && fabsf(posVelDegS) < 3.0f)
		{
			float fric = (err > 0.0f ? 1.0f : -1.0f) * frictionCompPct;
			if (fabsf(fric) > fabsf(torque))
				torque = fric;
		}

		if (calAccumulate &&
			fabsf(refVelDegS) > 18.0f &&
			fabsf(targetAngleDeg - refAngleDeg) > 15.0f &&
			fabsf(err) < 10.0f)
		{
			int32_t idx = electricalIndexFromRaw(parent->encoder.getAngleRaw());
			calSum[idx] += (int32_t)(torque * 10.0f);
			if (calCount[idx] < 60000)
				calCount[idx]++;
		}

		// Optional stiction-break assist: when the loop is saturated at the
		// compliance limit, the shaft is stationary and a position error
		// remains, briefly allow extra torque (capped by torqueLimitPct).
		if (!calAccumulate && frictionCompPct <= 0.0f &&
			kickPercent > complianceLimitPct + 0.01f)
		{
			if (kickCooldown > 0)
				kickCooldown--;

			bool saturated = fabsf(springTorque) >= complianceLimitPct * 0.98f;
			bool stationary = fabsf(posVelDegS) < 3.0f;
			bool need = fabsf(err) > 0.2f;

			if (kickTicks == 0 && kickCooldown == 0 && saturated && stationary && need)
			{
				kickTicks = kickMs;
				if (kickTicks == 0)
					kickTicks = 1;
			}

			if (kickTicks > 0)
			{
				float kick = (torque >= 0.0f ? 1.0f : -1.0f) * kickPercent;
				if (fabsf(kick) > fabsf(torque))
					torque = kick;
				kickTicks--;
				if (kickTicks == 0)
					kickCooldown = 200; // 200 ms cooldown
			}
		}
		else
		{
			kickTicks = 0;
			kickCooldown = 0;
		}
	}
	else
	{
		torque = torqueSetPct;
	}

	// Cogging feed-forward
	if (coggingCompEnabled && coggingReady)
	{
		int32_t idx = electricalIndexFromRaw(parent->encoder.getAngleRaw());
		torque += (coggingTable[idx] / 10.0f) * coggingScale;
	}

	if (torque > torqueLimitPct)
		torque = torqueLimitPct;
	else if (torque < -torqueLimitPct)
		torque = -torqueLimitPct;

	torqueCmdPct = torque;

	bool forceFloor = positionMode;
	if (coggingCompEnabled && minCurrentPct > 0.0f)
		forceFloor = true;

	updateCurrentMapping(torque, forceFloor);

	// Telemetry at ~10 Hz (the SPI reads extend one fast-loop interrupt)
	if (++telemetryDiv >= 100)
	{
		telemetryDiv = 0;
		mscurA = parent->driver.getMSCURACT_A();
		mscurB = parent->driver.getMSCURACT_B();
		mscnt = parent->driver.readMSCNT();
	}
}

/* -------------------------------------------------------------------------- */
/* Current / load-angle mapping                                               */
/* -------------------------------------------------------------------------- */
void TorqueController::updateCurrentMapping(float torquePct, bool forceFloor)
{
	float absPct = fabsf(torquePct);
	bool needCurrent = (absPct > 0.01f) || forceFloor;

	uint8_t newIrun = 0;
	int32_t lat = 0;

	if (needCurrent)
	{
		float ireq = (absPct / 100.0f) * ratedCurrentA;

		int i = (int)ceilf((ireq / ratedCurrentA) * (float)irunMaxForRated);
		int imin = (int)ceilf((minCurrentPct / 100.0f) * (float)irunMaxForRated);
		if (i < imin)
			i = imin;
		if (i < 1)
			i = 1;
		if (i > (int)irunMaxForRated)
			i = irunMaxForRated;

		float iavail = ((float)i / (float)irunMaxForRated) * ratedCurrentA;
		float sinL = 0.0f;
		if (iavail > 0.0f)
			sinL = ireq / iavail;
		if (sinL > 1.0f)
			sinL = 1.0f;

		lat = (int32_t)(asinf(sinL) * ((float)TORQUE_N_M / (float)(M_PI / 2.0)) + 0.5f);
		if (lat > TORQUE_N_M)
			lat = TORQUE_N_M;
		if (torquePct < 0.0f)
			lat = -lat;

		newIrun = (uint8_t)i;
	}

	if (newIrun != irun)
	{
		parent->driver.setIRUN(newIrun);
		irun = newIrun;
	}

	currentA = ((float)irun / (float)irunMaxForRated) * ratedCurrentA;
	targetLAT = lat;
}

/* -------------------------------------------------------------------------- */
/* Step pulse generation                                                      */
/* -------------------------------------------------------------------------- */
void TorqueController::setDirection(bool dirHigh)
{
	if (dirHigh)
		dirPin.set();
	else
		dirPin.reset();
}

void TorqueController::dwtDelayCycles(uint32_t cycles)
{
#if defined(ARDUINO_ARCH_STM32)
	uint32_t start = DWT->CYCCNT;
	while ((DWT->CYCCNT - start) < cycles)
	{
	}
#else
	(void)cycles;
#endif
}

void TorqueController::emitSteps(int32_t count, bool dirHigh)
{
	if (count <= 0)
		return;

	setDirection(dirHigh);

#if defined(ARDUINO_ARCH_STM32)
	uint32_t half = SystemCoreClock / 2000000UL; // 0.5 us
	if (half < 8)
		half = 8;
#else
	uint32_t half = 0;
#endif

	for (int32_t i = 0; i < count; i++)
	{
		stepPin.set();
		dwtDelayCycles(half);
		stepPin.reset();
		dwtDelayCycles(half);
	}
}

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */
int32_t TorqueController::wrapElectrical(int32_t value) const
{
	int32_t v = value % TORQUE_ELECTRICAL_STEPS;
	if (v > 32)
		v -= TORQUE_ELECTRICAL_STEPS;
	else if (v < -32)
		v += TORQUE_ELECTRICAL_STEPS;
	return v;
}

int32_t TorqueController::electricalIndexFromRaw(uint16_t raw) const
{
	if (parent == nullptr)
		return 0;
	int32_t period = 32768 / (parent->fullSteps / 4);
	if (period <= 0)
		return 0;
	int32_t m = (int32_t)raw % period;
	if (m < 0)
		m += period;
	int32_t idx = (m * COGGING_TABLE_SIZE) / period;
	if (idx >= (int32_t)COGGING_TABLE_SIZE)
		idx = COGGING_TABLE_SIZE - 1;
	return idx;
}

/* -------------------------------------------------------------------------- */
/* Calibration                                                                */
/* -------------------------------------------------------------------------- */
bool TorqueController::calibrateElectricalOffset(void)
{
	if (parent == nullptr)
		return false;

	// Hold phase 0 with a modest current and let the rotor settle.
	parent->driver.setIRUN(6);
	parent->driver.setPositionCounter(0);
	parent->driver.writeRegister(XTARGET, 0);
	delay(500);

	int32_t sum = 0;
	int n = 0;
	for (int i = 0; i < 20; i++)
	{
		if (parent->encoder.sample())
		{
			sum += (int32_t)parent->encoder.getAngleRaw();
			n++;
		}
		delay(5);
	}

	if (n == 0)
	{
		parent->driver.setIRUN(0);
		return false;
	}

	elecOffsetRaw = sum / n;

	// Establish the encoder sign: move 8 microsteps in the positive direction
	// and see which way the encoder moved.
	int32_t before = (int32_t)parent->encoder.getAngleRaw();
	emitSteps(8, true);
	delay(300);
	parent->encoder.sample();
	int32_t after = (int32_t)parent->encoder.getAngleRaw();
	int32_t delta = after - before;
	if (delta > 16384)
		delta -= 32768;
	else if (delta < -16384)
		delta += 32768;

	elecSign = (delta >= 0) ? 1 : -1;

	// Step back to phase 0 and settle.
	emitSteps(8, false);
	delay(400);

	parent->driver.setIRUN(0);
	CP = 0;
	RP = 0;
	targetLAT = 0;
	irun = 0;
	loadAngleDeg = 0.0f;
	return true;
}

bool TorqueController::calibrateCogging(void)
{
	if (parent == nullptr || !running)
		return false;

	memset(calSum, 0, sizeof(calSum));
	memset(calCount, 0, sizeof(calCount));

	// Save state
	bool wasPosition = positionMode;
	float savedMaxVel = maxVelDegS;
	float savedMaxAcc = maxAccDegS2;
	float savedCompliance = complianceLimitPct;
	float savedKp = kpPos;
	float savedKd = kdPos;
	float savedKi = kiPos;
	float savedTarget = targetAngleDeg;
	float savedRef = refAngleDeg;
	float savedRefVel = refVelDegS;
	float savedIntegral = integralDeg;
	bool savedComp = coggingCompEnabled;

	// Slow position trajectory; the torque needed to follow it contains the
	// cogging ripple. Forward and reverse passes are averaged so friction
	// cancels and the position-dependent cogging remains.
	coggingCompEnabled = false;
	positionMode = true;
	maxVelDegS = 25.0f;
	maxAccDegS2 = 150.0f;
	complianceLimitPct = 50.0f;
	kpPos = 5.0f;
	kdPos = 0.2f;
	kiPos = 0.0f;

	float start = getPositionDeg();
	refAngleDeg = start;
	refVelDegS = 0.0f;
	integralDeg = 0.0f;
	targetAngleDeg = start + 720.0f;

	delay(500);
	calAccumulate = true;
	uint32_t calStart = millis();
	while (fabsf(getPositionDeg() - targetAngleDeg) > 5.0f && (millis() - calStart) < 60000UL)
	{
		delay(5);
	}
	calAccumulate = false;
	bool forwardOk = fabsf(getPositionDeg() - targetAngleDeg) < 15.0f;
	delay(500);

	targetAngleDeg = start;
	calAccumulate = true;
	calStart = millis();
	while (fabsf(getPositionDeg() - targetAngleDeg) > 5.0f && (millis() - calStart) < 60000UL)
	{
		delay(5);
	}
	calAccumulate = false;
	bool reverseOk = fabsf(getPositionDeg() - targetAngleDeg) < 15.0f;
	delay(500);

	int32_t total = 0;
	int32_t count = 0;
	for (uint16_t i = 0; i < COGGING_TABLE_SIZE; i++)
	{
		if (calCount[i] > 2)
		{
			calTable[i] = (int16_t)(calSum[i] / (int32_t)calCount[i]);
			total += calTable[i];
			count++;
		}
		else
		{
			calTable[i] = 0;
		}
	}

	bool ok = forwardOk && reverseOk && (count > 0);
	if (ok)
	{
		int32_t mean = total / count;
		for (uint16_t i = 0; i < COGGING_TABLE_SIZE; i++)
		{
			coggingTable[i] = (int16_t)(-(calTable[i] - mean));
		}
		coggingReady = true;
		// Leave compensation disabled until explicitly enabled by the user.
		coggingCompEnabled = false;
	}

	// Restore state
	positionMode = wasPosition;
	maxVelDegS = savedMaxVel;
	maxAccDegS2 = savedMaxAcc;
	complianceLimitPct = savedCompliance;
	kpPos = savedKp;
	kdPos = savedKd;
	kiPos = savedKi;
	targetAngleDeg = savedTarget;
	refAngleDeg = savedRef;
	refVelDegS = savedRefVel;
	integralDeg = savedIntegral;
	if (!ok)
		coggingCompEnabled = savedComp;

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
	torqueSetPct = percent;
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
	complianceLimitPct = percent;
}

void TorqueController::setMinCurrent(float percent)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	minCurrentPct = percent;
}

void TorqueController::setPositionDeg(float degrees)
{
	if (!positionMode)
	{
		positionMode = true;
		lastPosDeg = getPositionDeg();
		refAngleDeg = lastPosDeg;
		refVelDegS = 0.0f;
		integralDeg = 0.0f;
	}
	targetAngleDeg = degrees;
}

void TorqueController::setPositionGains(float kp, float kd, float ki)
{
	kpPos = kp;
	kdPos = kd;
	kiPos = ki;
}

void TorqueController::setCoggingComp(bool enable)
{
	coggingCompEnabled = enable && coggingReady;
}

void TorqueController::setCoggingScale(float scale)
{
	coggingScale = scale;
}

void TorqueController::setStictionKick(float percent, uint16_t milliseconds)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	kickPercent = percent;
	kickMs = (milliseconds == 0) ? 1 : milliseconds;
	kickTicks = 0;
	kickCooldown = 0;
}

void TorqueController::setFrictionComp(float percent)
{
	if (percent < 0.0f)
		percent = 0.0f;
	if (percent > 100.0f)
		percent = 100.0f;
	frictionCompPct = percent;
}

void TorqueController::zeroPosition(void)
{
	if (parent == nullptr)
		return;
	posZeroOffsetDeg = parent->encoder.getAngleMoved();
	targetAngleDeg = 0.0f;
	refAngleDeg = 0.0f;
	refVelDegS = 0.0f;
	integralDeg = 0.0f;
	lastPosDeg = 0.0f;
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
	Kt = ratedTorqueNm / ratedCurrentA;
}

float TorqueController::getPositionDeg(void)
{
	if (parent == nullptr)
		return 0.0f;
	return parent->encoder.getAngleMoved() - posZeroOffsetDeg;
}

float TorqueController::getTargetErrorDeg(void)
{
	return targetAngleDeg - getPositionDeg();
}

int16_t TorqueController::getMSCURACT_A(void)
{
	return parent ? mscurA : 0;
}

int16_t TorqueController::getMSCURACT_B(void)
{
	return parent ? mscurB : 0;
}

uint16_t TorqueController::getMSCNT(void)
{
	return parent ? mscnt : 0;
}
