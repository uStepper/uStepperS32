#ifndef __TORQUECONTROLLER_H_
#define __TORQUECONTROLLER_H_

#include <Arduino.h>
#include "../HAL/gpio.h"

class UstepperS32;
class TMC5130;
class TLE5012B;

/** Fast current-vector update rate (Hz). */
#define TORQUE_FAST_HZ 5000.0f
/** Slow torque/position loop divider (5 kHz, same as fast loop). */
#define TORQUE_SLOW_DIV 1
/** Driver full-scale current used to convert a motor's rated current to IHOLD/IRUN. */
#define TORQUE_DRIVER_MAX_CURRENT_A 2.5f
/** Number of detent-map bins over one mechanical revolution (by sensor absolute angle). */
#define TORQUE_DETENT_BINS 2048
/** Torque unit of one detent-map LSB in percent of rated torque. */
#define TORQUE_DETENT_LSB_PCT 0.01f

class TorqueController
{
  public:
	TorqueController();

	void init(UstepperS32 *parent);
	void start(void);
	void stop(void);
	void fastLoop(void);
	void slowLoop(void);

	// Torque / position API
	void setTorquePercent(float percent);
	void setTorqueLimit(float percent);
	void setComplianceTorque(float percent);
	void setMinCurrent(float percent);
	void setPositionDeg(float degrees);
	/** Immediate reference update used by rig/calibration sweeps (no trajectory ramp). */
	void setPositionImmediate(float degrees);
	void setPositionGains(float kp, float kd, float ki);
	void setResponse(uint8_t level);
	void setCoggingComp(bool enable);
	void setCoggingScale(float scale);
	void setStictionKick(float percent, uint16_t milliseconds);
	void setFrictionComp(float percent, uint16_t milliseconds = 2);
	/** Continuous Coulomb friction feed-forward inside the yield band.
	 *  percent: torque assist in % of rated torque;
	 *  deadbandDeg: zero-torque hold band around the reference;
	 *  rampDeg: smooth ramp width outside the deadband. */
	void setStictionComp(float percent, float deadbandDeg = 0.1f, float rampDeg = 0.2f);
	/** Quiet hold band: once inside enterDeg and slower than a small speed,
	 *  drive is set to zero until |error| exceeds exitDeg. */
	void setHoldBand(float enterDeg, float exitDeg = -1.0f);
	void zeroPosition(void);
	void setMaxVelAcc(float velDegPerSec, float accDegPerSec2);
	void setRated(float ratedTorqueNm, float ratedCurrentA);
	/** Yield band in mechanical degrees: spring up to limit inside, constant torque outside. */
	void setYieldBandDeg(float deg);
	float getYieldBandDeg(void) const { return yieldBandDeg; }
	/** Update the electrical pole count after a runtime full-steps change. */
	void setFullSteps(uint16_t fullSteps);

	// Outputs / passive state
	/** Zero coil currents and disable the driver outputs (true freewheel/high-Z). */
	void freewheel(void);
	/** Re-enable the driver outputs with zero current. */
	void enableOutputs(void);
	bool isOutputsEnabled(void) const { return outputsEnabled; }

	// Calibration
	bool calibrateElectricalOffset(void);
	bool calibrateCogging(void);
	bool isCoggingReady(void) const { return detentTableValid; }
	bool isCoggingCompEnabled(void) const { return detentCompEnabled && detentTableValid; }
	int16_t getCoggingEntry(uint16_t idx) const { return (idx < TORQUE_DETENT_BINS) ? detentTable[idx] : 0; }
	uint16_t getCoggingSize(void) const { return TORQUE_DETENT_BINS; }
	/** Load a full-revolution detent compensation table (0.01 % of rated torque per LSB). */
	void setDetentEntry(uint16_t idx, int16_t value);
	void clearDetentTable(void);
	void setDetentTableValid(bool valid);

	// Telemetry
	float getTorquePercent(void) const { return torqueCmdPct; }
	float getComplianceTorquePct(void) const { return complianceLimitPct; }
	float getActuatorTorquePercent(void) const { return actTorquePct; }
	float getCompTorquePercent(void) const { return compTorquePct; }
	float getLoadAngleDeg(void) const { return loadAngleDeg; }
	float getCurrentA(void) const { return currentA; }
	float getPositionDeg(void);
	float getTargetErrorDeg(void);
	float getVelocityDegPerSec(void) const { return posVelDegS; }
	uint16_t getRawAbsolute(void) const { return lastRawAbs; }
	float getElectricalAngleDeg(void) const;
	int32_t getCP(void) const { return 0; }
	int32_t getRP(void) const { return 0; }
	int32_t getTargetLAT(void) const { return 0; }
	uint8_t getIRUN(void) const { return irunMaxForRated; }
	uint32_t getLoopTimeUs(void) const { return loopTimeUs; }
	uint32_t getMaxLoopTimeUs(void) const { return maxLoopTimeUs; }
	int16_t getMSCURACT_A(void);
	int16_t getMSCURACT_B(void);
	uint16_t getMSCNT(void);
	bool isPositionMode(void) const { return positionMode; }
	uint8_t getFault(void) const { return fault; }
	bool isRunning(void) const { return running; }
	void clearFault(void);
	bool isCompSaturated(void) const { return compSaturated; }

  private:
	UstepperS32 *parent = nullptr;

	// Configuration
	float ratedTorqueNm = 0.42f;
	float ratedCurrentA = 1.7f;
	uint8_t irunMaxForRated = 21;
	float minCurrentPct = 15.0f;
	float torqueLimitPct = 100.0f;
	volatile float complianceLimitPct = 40.0f;
	float detentScale = 1.0f;
	volatile float yieldBandDeg = 2.0f;
	volatile float kpPos = 10.0f;
	volatile float kdPos = 0.0f;
	volatile float kiPos = 0.0f;
	volatile float frictionCompPct = 0.0f;
	volatile float frictionDeadbandDeg = 0.1f;
	volatile float frictionRampDeg = 0.2f;
	volatile float holdEnterDeg = 0.15f;
	volatile float holdExitDeg = 0.30f;
	volatile bool holdLatched = false;
	volatile bool useManualKp = false;
	float integralLimitPct = 15.0f;
	volatile float maxVelDegS = 360.0f;
	volatile float maxAccDegS2 = 3600.0f;

	// State
	volatile bool running = false;
	volatile bool outputsEnabled = false;
	volatile bool initialized = false;
	volatile int8_t electroSign = 1;
	int32_t polePeriods = 50;
	uint16_t elecZeroRaw = 0;
	float elecOffsetRad = 0.0f;
	volatile uint16_t lastRawAbs = 0;
	volatile int32_t mechCounts = 0; // increases with raw absolute sensor angle
	int32_t zeroCounts = 0;
	uint32_t slowCounter = 0;
	uint32_t fastPeriodUs = 50;
	volatile uint32_t loopTimeUs = 0;
	volatile uint32_t maxLoopTimeUs = 0;

	// Outputs
	volatile float torqueCmdPct = 0.0f; // net commanded shaft torque
	volatile float actTorquePct = 0.0f; // actuator current-vector torque command
	volatile float compTorquePct = 0.0f;
	volatile float currentA = 0.0f;
	volatile float loadAngleDeg = 90.0f;
	volatile float torqueSetPct = 0.0f;
	volatile bool compSaturated = false;
	int16_t lastCurA = 0;
	int16_t lastCurB = 0;
	volatile bool currentDirty = true;

	// Faults
	/** Fault bits: 1 encoder, 2 driver short/overtemp, 4 otpw warning, 8 runaway. */
	volatile uint8_t fault = 0;
	uint16_t encoderFailures = 0;
	uint16_t runawayTicks = 0;
	uint16_t drvCheckDiv = 0;

	// Position / compliance mode
	volatile bool positionMode = false;
	volatile float targetAngleDeg = 0.0f;
	volatile float refAngleDeg = 0.0f;
	volatile float refVelDegS = 0.0f;
	volatile bool immediateRef = false;
	volatile float posVelDegS = 0.0f;
	/** Alpha-beta position/velocity observer state (deg, deg/s). */
	float posHatDeg = 0.0f;
	uint8_t posHatInit = 0;
	volatile float integralPct = 0.0f;

	// Detent table over one mechanical revolution
	int16_t detentTable[TORQUE_DETENT_BINS];
	volatile bool detentTableValid = false;
	volatile bool detentCompEnabled = false;

	// Helpers
	static int32_t wrapDelta15(int32_t d);
	void resetTrackingFromEncoder(void);
	void applyZeroCurrentsAndDisable(void);
	void tripOutputs(uint8_t bit);
	float lookupDetentPct(uint16_t rawAbs) const;
	void setDirectVectorCurrents(float torquePct, uint16_t rawAbs);
};

#endif
