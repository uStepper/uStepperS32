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
/** Driver full-scale current used to convert a motor's rated current to IRUN. */
#define TORQUE_DRIVER_MAX_CURRENT_A 2.5f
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
	void setResponse(uint8_t level);
	void setCoggingComp(bool enable);
	void setCoggingScale(float scale);
	void setStictionKick(float percent, uint16_t milliseconds);
	void setFrictionComp(float percent, uint16_t milliseconds = 2);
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
	uint8_t getFault(void) const { return fault; }
	bool isRunning(void) const { return running; }
	void clearFault(void) { fault = 0; encoderFailures = 0; runawayTicks = 0; }

  private:
	UstepperS32 *parent = nullptr;

	GPIO stepPin;
	GPIO dirPin;

	// Configuration
	float ratedTorqueNm = 0.42f;
	float ratedCurrentA = 1.7f;
	uint8_t irunMaxForRated = 21; // IRUN at rated current (safe default for 2.5 A driver / 1.7 A motor)
	float minCurrentPct = 15.0f;
	float torqueLimitPct = 100.0f;
	volatile float complianceLimitPct = 40.0f;
	float coggingScale = 1.0f;
	/** Commanded load angle is capped below 90 deg so there is stiffness margin. */
	uint8_t maxLatSteps = 14; // 14/16 * 90 deg = 78.75 deg
	/** Optional stiction-break assist (0 = disabled). */
	volatile float kickPercent = 0.0f;
	volatile uint16_t kickMs = 100;
	uint16_t kickTicks = 0;
	uint16_t kickCooldown = 0;
	/** Short Coulomb-friction pulse while stationary (0 = off). */
	volatile float frictionCompPct = 0.0f;
	uint16_t frictionMs = 2;
	uint16_t frictionTicks = 0;
	uint16_t frictionCooldown = 0;
	/** Fast velocity estimate used to switch stiction assists off quickly. */
	volatile float fastVelDegS = 0.0f;

	// State
	volatile bool running = false;
	volatile int8_t elecSign = 1;
	volatile int8_t positionSign = 1;
	int32_t elecOffsetRaw = 0;
	int8_t mscntOffset = 0;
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
	/** Fault bits: 1 encoder, 2 driver short/overtemp, 4 otpw warning, 8 runaway. */
	volatile uint8_t fault = 0;
	uint16_t encoderFailures = 0;
	uint16_t runawayTicks = 0;
	uint16_t drvCheckDiv = 0;
	uint16_t cpCheckDiv = 0;
	uint16_t stallPulseTicks = 0;
	uint16_t stallCooldownTicks = 0;

	// Position / compliance mode
	volatile bool positionMode = false;
	volatile float targetAngleDeg = 0.0f;
	float refAngleDeg = 0.0f;
	float refVelDegS = 0.0f;
	float lastPosDeg = 0.0f;
	volatile float posVelDegS = 0.0f;
	float integralDeg = 0.0f;
	/** Maximum torque the integrator may contribute (percent of rated). */
	float integralLimitPct = 10.0f;
	volatile float kpPos = 10.0f;  // percent per degree
	volatile float kdPos = 0.0f;   // percent per (deg/s); off by default (encoder noise)
	volatile float kiPos = 0.5f;   // percent per (deg*s)
	float deadbandDeg = 0.1f;
	float posZeroOffsetDeg = 0.0f;
	volatile float maxVelDegS = 360.0f;
	volatile float maxAccDegS2 = 3600.0f;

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
	void emitStepsSlow(int32_t count, bool dirHigh);
	void setDirection(bool dirHigh);
	static void dwtDelayCycles(uint32_t cycles);
	int32_t wrapElectrical(int32_t value) const;
	int32_t electricalIndexFromRaw(uint16_t raw) const;
	void updateCurrentMapping(float torquePct, bool forceFloor);
};

#endif
