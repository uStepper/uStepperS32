/**
 * Bench sketch for compliant-position diagnostics and tuning (uStepper S32).
 *
 * Boots in TORQUE mode with the production-like compliant defaults and prints
 * the electrical-calibration result. Serial commands (115200 baud, newline):
 *   p<deg>              position reference
 *   z                   zero coordinate at current shaft angle
 *   l<pct>              compliance torque limit
 *   y<deg>              yield band
 *   g<1..5>             response preset
 *   k<kp>,<kd>,<ki>     manual position gains
 *   b<enter>,<exit>     quiet hold band (deg)
 *   v<enter>,<exit>     quiet hold speed gates (deg/s)
 *   f / e               freewheel outputs / re-enable outputs
 *   c                   one-line status with calibration diagnostics
 *   q1 / q0             start/stop 100 Hz CSV telemetry ("$..." lines)
 *   s                   status
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char line[96];
static uint8_t len = 0;
static bool streamOn = false;
static uint32_t streamPeriodUs = 10000UL;
static uint32_t lastStream = 0;
static uint32_t lastStatus = 0;
static uint8_t responseLevel = 3;

static void printCal()
{
	Serial.print(F("cal ready=")); Serial.print(stepper.isTorqueReady() ? 1 : 0);
	Serial.print(F(" fault=")); Serial.print(stepper.getElectricalCalibrationFault());
	Serial.print(F(" r0=")); Serial.print(stepper.torque.getCalibrationR0());
	Serial.print(F(" rp=")); Serial.print(stepper.torque.getCalibrationRp());
	Serial.print(F(" rn=")); Serial.print(stepper.torque.getCalibrationRn());
	Serial.print(F(" dp=")); Serial.print(stepper.torque.getCalibrationDp());
	Serial.print(F(" dn=")); Serial.print(stepper.torque.getCalibrationDn());
	Serial.print(F(" dpDeg=")); Serial.print(stepper.torque.getCalibrationDp() * 360.0f / 32768.0f, 3);
	Serial.print(F(" dnDeg=")); Serial.println(stepper.torque.getCalibrationDn() * 360.0f / 32768.0f, 3);
}

static void printStatus()
{
	Serial.print(F("status pos=")); Serial.print(stepper.getPositionDeg(), 3);
	Serial.print(F(" ref=")); Serial.print(stepper.torque.getRefAngleDeg(), 3);
	Serial.print(F(" target=")); Serial.print(stepper.torque.getTargetAngleDeg(), 3);
	Serial.print(F(" vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 2);
	Serial.print(F(" torque=")); Serial.print(stepper.getTorque(), 3);
	Serial.print(F(" act=")); Serial.print(stepper.torque.getActuatorTorquePercent(), 3);
	Serial.print(F(" comp=")); Serial.print(stepper.torque.getCompTorquePercent(), 3);
	Serial.print(F(" int=")); Serial.print(stepper.torque.getIntegralPct(), 3);
	Serial.print(F(" hold=")); Serial.print(stepper.torque.isHoldLatched() ? 1 : 0);
	Serial.print(F(" trim=")); Serial.print(stepper.torque.isTrimEnabled() ? 1 : 0);
	Serial.print(F(" tstate=")); Serial.print(stepper.torque.getTrimState());
	Serial.print(F(" tbias=")); Serial.print(stepper.torque.getTrimBiasPct(), 3);
	Serial.print(F(" pulses=")); Serial.print(stepper.torque.getTrimPulseCount());
	Serial.print(F(" dampVel=")); Serial.print(stepper.torque.getDampingVelocityDegPerSec(), 1);
	Serial.print(F(" yEff=")); Serial.print(stepper.getEffectiveYieldBandDeg(), 3);
	Serial.print(F(" lim=")); Serial.print(stepper.torque.getComplianceTorquePct(), 2);
	Serial.print(F(" cur=")); Serial.print(stepper.getCurrentA(), 3);
	Serial.print(F(" sat=")); Serial.print(stepper.isCurrentSaturated() ? 1 : 0);
	Serial.print(F(" out=")); Serial.print(stepper.torque.isOutputsEnabled() ? 1 : 0);
	Serial.print(F(" loopUs=")); Serial.print(stepper.getLoopTimeUs());
	Serial.print(F(" maxUs=")); Serial.print(stepper.getMaxLoopTimeUs());
	Serial.print(F(" ovr=")); Serial.println(stepper.getLoopOverrunCount());
}

static void printSample()
{
	uint32_t t = millis();
	Serial.print('$');
	Serial.print(t); Serial.print(',');
	Serial.print(stepper.getPositionDeg(), 4); Serial.print(',');
	Serial.print(stepper.torque.getRefAngleDeg(), 4); Serial.print(',');
	Serial.print(stepper.torque.getTargetAngleDeg(), 4); Serial.print(',');
	Serial.print(stepper.torque.getVelocityDegPerSec(), 3); Serial.print(',');
	Serial.print(stepper.getTorque(), 3); Serial.print(',');
	Serial.print(stepper.torque.getActuatorTorquePercent(), 3); Serial.print(',');
	Serial.print(stepper.torque.getCompTorquePercent(), 3); Serial.print(',');
	Serial.print(stepper.torque.getIntegralPct(), 3); Serial.print(',');
	Serial.print(stepper.torque.isHoldLatched() ? 1 : 0); Serial.print(',');
	Serial.print(stepper.torque.getFault()); Serial.print(',');
	Serial.print(stepper.torque.getTrimState()); Serial.print(',');
	Serial.print(stepper.torque.getTrimBiasPct(), 3); Serial.print(',');
	Serial.print(stepper.torque.getDampingVelocityDegPerSec(), 2); Serial.println();
}

static void handle(char *s)
{
	while (*s == ' ')
		s++;
	if (!*s)
		return;
	char c = *s++;
	switch (c)
	{
	case 'p':
		stepper.setPosition(atof(s));
		break;
	case 'z':
		stepper.zeroPosition();
		Serial.println(F("zeroed"));
		break;
	case 'l':
		stepper.setComplianceTorque(atof(s));
		break;
	case 'y':
		stepper.setTorqueYieldBand(atof(s));
		break;
	case 'g':
	{
		uint8_t level = (uint8_t)atoi(s);
		if (level < 1) level = 1;
		if (level > 5) level = 5;
		responseLevel = level;
		stepper.setResponse(level);
		Serial.print(F("response=")); Serial.println(level);
		break;
	}
	case 'k':
	{
		char *p1 = strchr(s, ',');
		char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
		if (p1)
		{
			float kp = atof(s);
			float kd = atof(p1 + 1);
			float ki = p2 ? atof(p2 + 1) : 0.0f;
			stepper.setPositionGains(kp, kd, ki);
			responseLevel = 0;
			Serial.print(F("gains=")); Serial.print(kp); Serial.print(',');
			Serial.print(kd); Serial.print(','); Serial.println(ki);
		}
		break;
	}
	case 'b':
	{
		char *p1 = strchr(s, ',');
		if (p1)
		{
			stepper.setHoldBand(atof(s), atof(p1 + 1));
			Serial.println(F("holdband set"));
		}
		break;
	}
	case 'v':
	{
		char *p1 = strchr(s, ',');
		if (p1)
		{
			stepper.setHoldBandSpeed(atof(s), atof(p1 + 1));
			Serial.println(F("holdspeed set"));
		}
		break;
	}
	case 'T':
		stepper.torque.setTrimEnabled(atoi(s) != 0);
		Serial.print(F("trim=")); Serial.println(stepper.torque.isTrimEnabled() ? 1 : 0);
		break;
	case 'w':
	{
		float a, b, c, d, e;
		if (sscanf(s, "%f,%f,%f,%f,%f", &a, &b, &c, &d, &e) == 5)
		{
			stepper.torque.setTrimParams(a, b, c, d, e);
			Serial.println(F("trim params set"));
		}
		break;
	}
	case 'f':
		stepper.freewheelTorque();
		Serial.println(F("freewheel"));
		break;
	case 'e':
		stepper.enableTorqueOutputs();
		Serial.println(F("outputs enabled"));
		break;
	case 'c':
		printCal();
		break;
	case 'r':
		stepper.freewheelTorque();
		Serial.println(F("resetting"));
		Serial.flush();
		delay(20);
		NVIC_SystemReset();
		break;
	case 's':
		printStatus();
		break;
	case 'q':
	{
		int rate = atoi(s);
		streamOn = (rate != 0);
		streamPeriodUs = (rate == 2) ? 2000UL : 10000UL;
		lastStream = micros();
		Serial.print(F("stream=")); Serial.println(rate);
		break;
	}
	default:
		break;
	}
}

static void printHelp()
{
	Serial.println(F("uStepper S32 compliant trim bench"));
	Serial.println(F("p<deg> z l<pct> y<deg> g<1..5> k<kp>,<kd>,<ki> b<enter>,<exit> v<enter>,<exit>"));
	Serial.println(F("T<0|1> trim enable | w<dead>,<exit>,<enter>,<ramp>,<max> | f e c s q1 q2 q0"));
}

void setup()
{
	Serial.begin(115200);
	uint32_t t0 = millis();
	while (!Serial && (millis() - t0) < 2000)
		delay(1);

	stepper.setup(TORQUE, 200);
	printCal();
	if (!stepper.isTorqueReady())
	{
		Serial.println(F("TORQUE calibration failed; motor inactive."));
		return;
	}
	stepper.setMotorParameters(0.42f, 1.7f, 200);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(40.0f);
	stepper.setTorqueYieldBand(2.0f);
	stepper.setResponse(3);
	stepper.setMaxVelocity(40.0f);
	stepper.setMaxAcceleration(300.0f);
	stepper.zeroPosition();
	stepper.setPosition(0.0f);
	printHelp();
	printStatus();
}

void loop()
{
	while (Serial.available())
	{
		char c = (char)Serial.read();
		if (c == '\r')
			continue;
		if (c == '\n')
		{
			line[len] = 0;
			handle(line);
			len = 0;
		}
		else if (len < sizeof(line) - 1)
		{
			line[len++] = c;
		}
	}

	if (streamOn)
	{
		uint32_t now = micros();
		if ((uint32_t)(now - lastStream) >= streamPeriodUs)
		{
			lastStream += streamPeriodUs;
			printSample();
		}
	}
	if (millis() - lastStatus > 2000UL)
	{
		lastStatus = millis();
		if (!streamOn)
		{
			// keep the link alive but quiet; no periodic text needed
		}
	}
}
