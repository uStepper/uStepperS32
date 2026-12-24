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
/** TMC5130A BGC full-scale current of the uStepper S32 board:
 *  VSENSE=0 (V_FS=0.32 V), I_SCALE_ANALOG=1, AIN divider 47k/(47k+22k+10k) from
 *  3V3 -> V_AIN = 1.963 V, R_SENSE = 0.10 Ohm + 0.02 Ohm internal.
 *  I_RMS(IRUN=31) = V_FS'/(R_SENSE+20mOhm)/sqrt(2) = 1.481 A. */
#define TORQUE_DRIVER_RSENSE_OHM 0.10f
#define TORQUE_DRIVER_RINT_OHM 0.02f
#define TORQUE_DRIVER_VFS_V 0.32f
#define TORQUE_DRIVER_VAIN_V (3.3f * 47.0f / (47.0f + 22.0f + 10.0f))
#define TORQUE_DRIVER_MAX_CURRENT_A ((TORQUE_DRIVER_VFS_V * (TORQUE_DRIVER_VAIN_V / 2.5f)) / (TORQUE_DRIVER_RSENSE_OHM + TORQUE_DRIVER_RINT_OHM) / 1.41421356f)
/** Over-temperature pre-warning torque derating (percent of rated torque). */
#define TORQUE_OTPW_DERATE_PCT 70.0f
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
	/** Re-enter torque control after a runtime loop-mode switch while keeping
	 *  the calibrated electrical angle and mechanical zero reference. */
	void resume(void);
	void stop(void);
	void fastLoop(void);
	void slowLoop(void);

	// Torque / position API
	void setTorquePercent(float percent);
	/** Continuous velocity reference in deg/s (used by the position loop as a
	 *  moving target, so compliance torque limits still apply). */
	void setVelocityDegS(float degPerSec);
	void setTorqueLimit(float percent);
	void setComplianceTorque(float percent);
	void setPositionDeg(float degrees);
	/** Immediate reference update used by rig/calibration sweeps (no trajectory ramp). */
	void setPositionImmediate(float degrees);
	void setPositionGains(float kp, float kd, float ki);
	void setResponse(uint8_t level);
	void setCoggingComp(bool enable);
	void setCoggingScale(float scale);
	/** Continuous Coulomb friction feed-forward inside the yield band.
	 *  percent: torque assist in % of rated torque;
	 *  deadbandDeg: zero-torque hold band around the reference;
	 *  rampDeg: smooth ramp width outside the deadband. */
	void setStictionComp(float percent, float deadbandDeg = 0.1f, float rampDeg = 0.2f);
	/** Legacy quiet hold band (only when precision trim is disabled): once
	 *  inside enterDeg and slower than the enter speed, drive is set to zero
	 *  until |error| exceeds exitDeg or the exit speed. */
	void setHoldBand(float enterDeg, float exitDeg = -1.0f);
	void setHoldBandSpeed(float enterDegPerSec, float exitDegPerSec);
	/** Precision trim: replaces the zero-torque quiet-hold relay with small
	 *  closed-loop creep pulses near a settled reference. Torque stays
	 *  continuous (spring + damping) and the pulse bias is bounded. */
	void setTrimEnabled(bool enable);
	bool isTrimEnabled(void) const { return trimEnabled; }
	void setTrimParams(float deadbandDeg, float exitDeg, float enterDeg,
					   float rampPctPerSec, float maxPct);
	uint8_t getTrimState(void) const { return trimState; }
	float getTrimBiasPct(void) const { return trimBiasPct; }
	float getDampingVelocityDegPerSec(void) const { return dampVelDegS; }
	uint16_t getTrimPulseCount(void) const { return trimPulseCount; }
	/** Largest small-signal stiffness used by the automatic response presets
	 *  (percent rated torque per mechanical degree). */
	static constexpr float AUTO_KP_MAX = 4.5f;
	void zeroPosition(void);
	void setMaxVelAcc(float velDegPerSec, float accDegPerSec2);
	void setRated(float ratedTorqueNm, float ratedCurrentA);
	/** Yield band in mechanical degrees: spring up to limit inside, constant torque outside. */
	void setYieldBandDeg(float deg);
	float getYieldBandDeg(void) const { return yieldBandDeg; }
	/** Effective yield band after the stability limit (T_limit/AUTO_KP_MAX
	 *  or manual T_limit/Kp) has been applied. */
	float getEffectiveYieldBandDeg(void) const { return effectiveYieldBandDeg; }
	/** Update the electrical pole count after a runtime full-steps change. */
	void setFullSteps(uint16_t fullSteps);

	// Outputs / passive state
	/** Zero coil currents and disable the driver outputs (true freewheel/high-Z). */
	void freewheel(void);
	/** Re-enable the driver outputs with zero current. */
	void enableOutputs(void);
	bool isOutputsEnabled(void) const { return outputsEnabled; }

	// Calibration
	/** Calibrate the electrical angle offset. Failure reasons are available
	 *  through getCalibrationFault(). */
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
	/** Net commanded shaft torque in % of rated torque (excludes detent compensation). */
	float getTorquePercent(void) const { return torqueCmdPct; }
	float getComplianceTorquePct(void) const { return complianceLimitPct; }
	float getTorqueLimitPct(void) const { return torqueLimitPct; }
	float getHoldBandEnterDeg(void) const { return holdEnterDeg; }
	float getHoldBandExitDeg(void) const { return holdExitDeg; }
	float getPositionKp(void) const { return kpPos; }
	float getPositionKd(void) const { return kdPos; }
	float getPositionKi(void) const { return kiPos; }
	uint8_t getResponseLevel(void) const { return responseLevel; }
	/** Diagnostic accessors for the quiet-hold/integral state. */
	bool isHoldLatched(void) const { return holdLatched; }
	float getIntegralPct(void) const { return integralPct; }
	float getRefAngleDeg(void) const { return refAngleDeg; }
	/** Electrical calibration sign (+1/-1) relating raw encoder angle to electrical angle. */
	int8_t getElectroSign(void) const { return electroSign; }
	float getActuatorTorquePercent(void) const { return actTorquePct; }
	float getCompTorquePercent(void) const { return compTorquePct; }
	/** Actual coil current corresponding to the applied vector, in A (RMS). */
	float getCurrentA(void) const { return currentA; }
	/** Rated-current-equivalent current at IRUN/IHOLD = irunMaxForRated (A RMS). */
	float getFullScaleCurrentA(void) const { return fullScaleCurrentA; }
	/** True when the requested torque needs more current than the driver can deliver. */
	bool isCurrentSaturated(void) const { return currentSaturated; }
	/** Fault bits: 1 encoder, 2 driver short/over-temp, 4 otpw warning, 8 runaway. */
	float getPositionDeg(void);
	float getTargetAngleDeg(void) const { return targetAngleDeg; }
	float getTargetErrorDeg(void);
	float getVelocityDegPerSec(void) const { return posVelDegS; }
	uint16_t getRawAbsolute(void) const { return lastRawAbs; }
	float getElectricalAngleDeg(void) const;
	uint8_t getIRUN(void) const { return irunMaxForRated; }
	uint8_t getCalibrationFault(void) const { return calibrationFault; }
	/** Raw encoder readings (0, +90, -90 electrical) and signed deltas from
	 *  the last electrical calibration attempt, in 15-bit encoder counts. */
	int32_t getCalibrationR0(void) const { return calR0; }
	int32_t getCalibrationRp(void) const { return calRp; }
	int32_t getCalibrationRn(void) const { return calRn; }
	int32_t getCalibrationDp(void) const { return calDp; }
	int32_t getCalibrationDn(void) const { return calDn; }
	bool isOvertempWarning(void) const { return otpwActive; }
	bool isThermalDerated(void) const { return otpwActive; }
	uint32_t getLoopTimeUs(void) const { return loopTimeUs; }
	uint32_t getMaxLoopTimeUs(void) const { return maxLoopTimeUs; }
	uint32_t getOverrunCount(void) const { return overrunCount; }
	/** Restart the missed-tick baseline (after deliberately pausing the timer). */
	void resetLoopOverrunBaseline(void) { lastEntryCycle = 0; }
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
	float fullScaleCurrentA = TORQUE_DRIVER_MAX_CURRENT_A * (22.0f / 32.0f);
	float ampPerPercent = 4.26f;
	float torqueLimitPct = 100.0f;
	volatile float complianceLimitPct = 40.0f;
	float detentScale = 1.0f;
	volatile float yieldBandDeg = 2.0f;
	volatile float effectiveYieldBandDeg = 2.0f;
	volatile float kpPos = 10.0f;
	volatile float kdPos = 0.0f;
	volatile float kiPos = 0.0f;
	volatile float frictionCompPct = 0.0f;
	volatile float frictionDeadbandDeg = 0.1f;
	volatile float frictionRampDeg = 0.2f;
	volatile float holdEnterDeg = 0.15f;
	volatile float holdExitDeg = 0.30f;
	volatile float holdEnterVelDegS = 5.0f;
	volatile float holdExitVelDegS = 10.0f;
	volatile bool holdLatched = false;
	volatile bool useManualKp = false;
	volatile bool trimEnabled = true;
	// Precision trim configuration / state.
	float trimDeadbandDeg = 0.012f;      // ~1 encoder count at 15 bit
	float trimExitDeg = 0.022f;          // ~2 counts: restart only beyond this
	float trimEnterDeg = 1.0f;           // active window around a settled target
	float trimRampPctPerSec = 1.0f;      // minimum creep bias ramp rate (%/s)
	float trimMaxPct = 15.0f;            // trim bias ceiling (% rated torque)
	float trimMoveVelDegS = 10.0f;       // moving threshold (low-noise observer)
	float trimBleedPctPerSec = 20.0f;    // bias bleed while moving / outside trim
	volatile float trimBiasPct = 0.0f;   // adaptive creep / friction bias
	volatile uint8_t trimState = 0;      // 0 idle/hold, 1 creeping
	volatile uint16_t trimPulseCount = 0;
	volatile bool velocityMode = false;
	volatile float targetVelDegS = 0.0f;
	uint8_t responseLevel = 0;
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
	volatile uint32_t overrunCount = 0;
	uint32_t lastEntryCycle = 0;
	uint8_t calibrationFault = 0;
	int32_t calR0 = -1;
	int32_t calRp = -1;
	int32_t calRn = -1;
	int32_t calDp = 0;
	int32_t calDn = 0;

	// Outputs
	volatile float torqueCmdPct = 0.0f; // net commanded shaft torque
	volatile float actTorquePct = 0.0f; // actuator current-vector torque command
	volatile float compTorquePct = 0.0f;
	volatile float currentA = 0.0f;
	volatile float torqueSetPct = 0.0f;
	volatile bool compSaturated = false;
	volatile bool currentSaturated = false;
	volatile bool otpwActive = false;
	int16_t lastCurA = 0;
	int16_t lastCurB = 0;
	volatile bool currentDirty = true;

	// Faults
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
	/** Low-noise alpha-beta position/velocity observer state (deg, deg/s). */
	float posHatDeg = 0.0f;
	uint8_t posHatInit = 0;
	/** Wide-bandwidth alpha-beta observer used only for active damping. The
	 *  low-noise observer (~112 Hz) lags ~70 deg at the ~80 Hz mechanical
	 *  resonance, which turns derivative feedback into extra stiffness. */
	float dampPosHatDeg = 0.0f;
	float dampVelDegS = 0.0f;
	volatile float integralPct = 0.0f;

	// Detent table over one mechanical revolution
	int16_t detentTable[TORQUE_DETENT_BINS];
	volatile bool detentTableValid = false;
	volatile bool detentCompEnabled = false;

	// Helpers
	static int32_t wrapDelta15(int32_t d);
	void resetTrimPulse(bool resetBreakaway);
	void resetTrackingFromEncoder(void);
	void applyZeroCurrentsAndDisable(void);
	void tripOutputs(uint8_t bit);
	void updateCurrentScale(void);
	float lookupDetentPct(uint16_t rawAbs) const;
	void setDirectVectorCurrents(float torquePct, uint16_t rawAbs);
};

#endif
