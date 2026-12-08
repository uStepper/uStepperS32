#ifndef __TORQUECONTROLLER_H_
#define __TORQUECONTROLLER_H_

#include <Arduino.h>
#include "../HAL/gpio.h"

class UstepperS32;
class TMC5130;
class TLE5012B;

/** Number of microstep positions on one electrical revolution (4 full steps x N_M). */
#define TORQUE_ELECTRICAL_STEPS 64
/** Target load angle for maximum torque, in microsteps (90 electrical degrees). */
#define TORQUE_N_M 16
/** Fast loop divider for the slow (torque/position) loop. */
#define TORQUE_SLOW_DIV 20
/** Maximum number of step pulses issued in one fast cycle. */
#define TORQUE_MAX_BURST 8
#ifndef TORQUE_FAST_HZ
#define TORQUE_FAST_HZ 20000.0f
#endif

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
	void setPositionGains(float kp, float kd, float ki);
	void setCoggingComp(bool enable);
	void setCoggingScale(float scale);
	void setStictionKick(float percent, uint16_t milliseconds);
	void setFrictionComp(float percent);
	void zeroPosition(void);
	void setMaxVelAcc(float velDegPerSec, float accDegPerSec2);
	void setRated(float ratedTorqueNm, float ratedCurrentA);

	// Calibration
	bool calibrateElectricalOffset(void);
	bool calibrateCogging(void);
	bool isCoggingReady(void) const { return coggingReady; }
	bool isCoggingCompEnabled(void) const { return coggingCompEnabled; }
	int16_t getCoggingEntry(uint16_t idx) const { return (idx < COGGING_TABLE_SIZE) ? coggingTable[idx] : 0; }
	uint16_t getCoggingSize(void) const { return COGGING_TABLE_SIZE; }

	// Telemetry
	float getTorquePercent(void) const { return torqueCmdPct; }
	float getLoadAngleDeg(void) const { return loadAngleDeg; }
	float getCurrentA(void) const { return currentA; }
	float getPositionDeg(void);
	float getTargetErrorDeg(void);
	float getVelocityDegPerSec(void) const { return posVelDegS; }
	int32_t getCP(void) const { return CP; }
	int32_t getRP(void) const { return RP; }
	int32_t getTargetLAT(void) const { return targetLAT; }
	uint8_t getIRUN(void) const { return irun; }
	uint32_t getLoopTimeUs(void) const { return loopTimeUs; }
	int16_t getMSCURACT_A(void);
	int16_t getMSCURACT_B(void);
	uint16_t getMSCNT(void);
	bool isPositionMode(void) const { return positionMode; }

  private:
	UstepperS32 *parent = nullptr;

	GPIO stepPin;
	GPIO dirPin;

	// Configuration
	float ratedTorqueNm = 0.42f;
	float ratedCurrentA = 1.7f;
	float Kt = 0.42f / 1.7f;
	uint8_t irunMaxForRated = 21; // IRUN at rated current (safe default for 2.5 A driver / 1.7 A motor)
	float minCurrentPct = 10.0f;
	float torqueLimitPct = 100.0f;
	volatile float complianceLimitPct = 30.0f;
	float coggingScale = 1.0f;
	/** Optional stiction-break assist (0 = disabled). */
	volatile float kickPercent = 0.0f;
	volatile uint16_t kickMs = 100;
	uint16_t kickTicks = 0;
	uint16_t kickCooldown = 0;
	/** Continuous Coulomb-friction compensation while stationary (0 = off). */
	volatile float frictionCompPct = 0.0f;

	// State
	volatile bool running = false;
	volatile int8_t elecSign = 1;
	volatile int8_t dirSign = 1;
	int32_t elecOffsetRaw = 0;
	volatile int32_t targetLAT = 0;
	volatile int32_t CP = 0;
	volatile int32_t RP = 0;
	volatile float loadAngleDeg = 0.0f;
	volatile float torqueCmdPct = 0.0f;
	volatile float torqueSetPct = 0.0f;
	volatile float currentA = 0.0f;
	volatile uint8_t irun = 0;
	volatile uint32_t loopTimeUs = 0;
	uint32_t slowCounter = 0;
	uint32_t fastPeriodUs = 50;

	// Position / compliance mode
	volatile bool positionMode = false;
	volatile float targetAngleDeg = 0.0f;
	float refAngleDeg = 0.0f;
	float refVelDegS = 0.0f;
	float lastPosDeg = 0.0f;
	volatile float posVelDegS = 0.0f;
	float integralDeg = 0.0f;
	volatile float kpPos = 2.0f;   // percent per degree
	volatile float kdPos = 0.02f;  // percent per (deg/s)
	volatile float kiPos = 0.0f;   // percent per (deg*s)
	float deadbandDeg = 0.02f;
	float posZeroOffsetDeg = 0.0f;
	volatile float maxVelDegS = 360.0f;
	volatile float maxAccDegS2 = 3600.0f;

	// Telemetry (updated at 100 Hz)
	int16_t mscurA = 0;
	int16_t mscurB = 0;
	uint16_t mscnt = 0;
	uint32_t telemetryDiv = 0;

	// Cogging table over one electrical period
	static const uint16_t COGGING_TABLE_SIZE = 256;
	int16_t coggingTable[COGGING_TABLE_SIZE];
	volatile bool coggingReady = false;
	volatile bool coggingCompEnabled = false;

	// Cogging calibration state
	volatile bool calAccumulate = false;
	int32_t calSum[256];
	uint16_t calCount[256];
	int16_t calTable[256];

	// Helpers
	void emitSteps(int32_t count, bool dirHigh);
	void setDirection(bool dirHigh);
	static void dwtDelayCycles(uint32_t cycles);
	int32_t wrapElectrical(int32_t value) const;
	int32_t electricalIndexFromRaw(uint16_t raw) const;
	void updateCurrentMapping(float torquePct, bool forceFloor);
};

#endif
