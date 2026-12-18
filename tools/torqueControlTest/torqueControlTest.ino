/**
 * ADVANCED torque / compliant position test harness for uStepper S32.
 *
 * This is a development/test tool, not a getting-started example. Use
 * examples/02_Control/BasicTorque or examples/02_Control/CompliantPosition for normal use.
 *
 * Serial protocol (115200 baud, USB CDC):
 *   t<pct>        torque command, -100..+100 % of rated torque
 *   p<deg>        absolute position reference (compliant position mode)
 *   l<pct>        compliance torque limit (percent)
 *   m<pct>        safety torque limit (percent)
 *   i<pct>        minimum current floor (percent)
 *   k<kp>,<kd>,<ki>  position gains
 *   o<0|1>        cogging compensation on/off
 *   c             run cogging calibration (unloaded, blocking)
 *   z             zero position at current shaft angle
 *   s             print status
 *   r             print MSCNT / MSCURACT
 *   q<0|1>        stream telemetry
 *   h             help
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char lineBuf[96];
static uint8_t lineLen = 0;
static bool streaming = false;
static uint32_t lastPrint = 0;

static float parseFloat(const char *s)
{
	return atof(s);
}

static void printHelp()
{
	Serial.println(F("t<pct> torque | p<deg> position | l<m> compliance | m<m> limit | i<m> min current"));
	Serial.println(F("k<kp>,<kd>,<ki> gains | o<0|1> cogging | w<scale> cogging sign | v<fullsteps/s> max vel | a<fullsteps/s2> max acc"));
	Serial.println(F("j<kick%>,<ms> stiction break | f<pct> friction comp | c calibrate cogging | z zero | s status | r read | d regs | g table | q<0|1> stream"));
}

static void printStatus()
{
	Serial.println(F("--- status ---"));
	Serial.print(F("mode=")); Serial.print(getUstepperMode());
	Serial.print(F(" ready=")); Serial.print(stepper.isTorqueReady() ? 1 : 0);
	Serial.print(F(" fault=")); Serial.println(stepper.getTorqueFault());
	Serial.print(F(" pos=")); Serial.print(stepper.getPositionDeg(), 4);
	Serial.print(F(" vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 2);
	Serial.print(F(" torque=")); Serial.println(stepper.getTorque(), 2);
	Serial.print(F(" loadAngle=")); Serial.print(stepper.getLoadAngleDeg(), 3);
	Serial.print(F(" current=")); Serial.print(stepper.getCurrentA(), 3);
	Serial.print(F(" irun=")); Serial.println(stepper.torque.getIRUN());
	Serial.print(F(" rp=")); Serial.print(stepper.torque.getRP());
	Serial.print(F(" cp=")); Serial.print(stepper.torque.getCP());
	Serial.print(F(" lat=")); Serial.println(stepper.torque.getTargetLAT());
	Serial.print(F(" loopUs=")); Serial.print(stepper.getLoopTimeUs());
	Serial.print(F(" cogging=")); Serial.print(stepper.torque.isCoggingReady() ? 1 : 0);
	Serial.print(F(" cal=")); Serial.print(stepper.isEncoderCalibrated() ? 1 : 0);
	Serial.print(F(" raw=")); Serial.print(stepper.encoder.getAngleRaw());
	Serial.print(F(" angleMoved=")); Serial.println(stepper.encoder.getAngleMoved(), 2);
}

static void handleLine(char *s)
{
	while (*s == ' ')
		s++;
	if (*s == 0)
		return;

	char cmd = *s++;
	switch (cmd)
	{
	case 't':
		stepper.setTorque(parseFloat(s));
		break;
	case 'p':
		stepper.setPosition(parseFloat(s));
		break;
	case 'l':
		stepper.setComplianceTorque(parseFloat(s));
		break;
	case 'm':
		stepper.setTorqueLimit(parseFloat(s));
		break;
	case 'i':
		stepper.setMinCurrent(parseFloat(s));
		break;
	case 'k':
	{
		char *p = strchr(s, ',');
		if (p)
		{
			*p++ = 0;
			char *q = strchr(p, ',');
			float kp = parseFloat(s);
			float kd = parseFloat(p);
			float ki = q ? parseFloat(q + 1) : 0.0f;
			stepper.setPositionGains(kp, kd, ki);
		}
		break;
	}
	case 'o':
		stepper.setCoggingComp(parseFloat(s) != 0.0f);
		break;
	case 'w':
		stepper.torque.setCoggingScale(parseFloat(s));
		break;
	case 'v':
		stepper.setMaxVelocity(parseFloat(s));
		break;
	case 'a':
		stepper.setMaxAcceleration(parseFloat(s));
		break;
	case 'j':
	{
		char *p = strchr(s, ',');
		float pct = parseFloat(s);
		uint16_t ms = p ? (uint16_t)parseFloat(p + 1) : 100;
		stepper.setStictionKick(pct, ms);
		break;
	}
	case 'f':
		stepper.setFrictionComp(parseFloat(s));
		break;
	case 'c':
		Serial.println(F("cogging calibration started (unloaded)..."));
		Serial.println(stepper.calibrateCogging() ? F("cogging calibration OK") : F("cogging calibration FAILED"));
		break;
	case 'z':
		stepper.zeroPosition();
		break;
	case 'x':
		Serial.println(stepper.eraseEncoderCalibration() ? F("encoder calibration erased") : F("erase failed"));
		break;
	case 's':
		printStatus();
		break;
	case 'r':
		Serial.print(F("MSCNT=")); Serial.print(stepper.getMSCNT());
		Serial.print(F(" A=")); Serial.print(stepper.getMSCURACT_A());
		Serial.print(F(" B=")); Serial.println(stepper.getMSCURACT_B());
		break;
	case 'd':
		Serial.print(F("GCONF=0x")); Serial.println((uint32_t)stepper.driver.readRegister(GCONF), HEX);
		Serial.print(F("CHOPCONF=0x")); Serial.println((uint32_t)stepper.driver.readRegister(CHOPCONF), HEX);
		Serial.print(F("IHOLD_IRUN=0x")); Serial.println((uint32_t)stepper.driver.readRegister(IHOLD_IRUN), HEX);
		Serial.print(F("TPOWERDOWN=0x")); Serial.println((uint32_t)stepper.driver.readRegister(TPOWERDOWN), HEX);
		Serial.print(F("DRV_STATUS=0x")); Serial.println((uint32_t)stepper.driver.readRegister(DRV_STATUS), HEX);
		break;
	case 'g':
	{
		int16_t mn = 32767, mx = -32768;
		int32_t sum = 0;
		uint16_t n = stepper.torque.getCoggingSize();
		for (uint16_t i = 0; i < n; i++)
		{
			int16_t v = stepper.torque.getCoggingEntry(i);
			if (v < mn) mn = v;
			if (v > mx) mx = v;
			sum += v;
		}
		Serial.print(F("cogging n=")); Serial.print(n);
		Serial.print(F(" min=")); Serial.print(mn);
		Serial.print(F(" max=")); Serial.print(mx);
		Serial.print(F(" mean=")); Serial.println(n ? (float)sum / n : 0.0f, 3);
		for (uint16_t i = 0; i < n; i += 32)
		{
			Serial.print(i); Serial.print(':'); Serial.println(stepper.torque.getCoggingEntry(i));
		}
		break;
	}
	case 'q':
		streaming = (parseFloat(s) != 0.0f);
		break;
	case 'h':
		printHelp();
		break;
	default:
		break;
	}
}

void setup()
{
	Serial.begin(115200);
	uint32_t t0 = millis();
	while (!Serial && (millis() - t0) < 2000)
	{
		delay(1);
	}

	Serial.println(F("uStepper S32 torque control test"));

	stepper.setup(TORQUE, 200);
	if (!stepper.isTorqueReady())
	{
		Serial.println(F("TORQUE calibration failed: keep the shaft free and stationary, then reset."));
		return;
	}
	stepper.setRatedTorqueCurrent(0.42f, 1.7f);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(100.0f);
	stepper.setMinCurrent(15.0f);
	stepper.setPositionGains(10.0f, 0.0f, 0.5f);
	stepper.setFrictionComp(0.0f);
	stepper.setStictionKick(0.0f, 0);
	stepper.setMaxVelocity(40.0f);
	stepper.setMaxAcceleration(300.0f);
	stepper.setTorque(0.0f);

	Serial.println(F("ready"));
	printHelp();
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
			lineBuf[lineLen] = 0;
			handleLine(lineBuf);
			lineLen = 0;
		}
		else if (lineLen < sizeof(lineBuf) - 1)
		{
			lineBuf[lineLen++] = c;
		}
	}

	if (streaming && (millis() - lastPrint) >= 20)
	{
		lastPrint = millis();
		Serial.print(millis()); Serial.print(',');
		Serial.print(stepper.getPositionDeg(), 3); Serial.print(',');
		Serial.print(stepper.torque.getVelocityDegPerSec(), 2); Serial.print(',');
		Serial.print(stepper.getTorque(), 2); Serial.print(',');
		Serial.print(stepper.torque.getIRUN()); Serial.print(',');
		Serial.print(stepper.getLoadAngleDeg(), 2); Serial.print(',');
		Serial.print(stepper.torque.getRP()); Serial.print(',');
		Serial.print(stepper.torque.getCP()); Serial.print(',');
		Serial.print(stepper.getMSCURACT_A()); Serial.print(',');
		Serial.print(stepper.getMSCURACT_B()); Serial.print(',');
		Serial.print(stepper.getMSCNT()); Serial.print(',');
		Serial.println(stepper.getLoopTimeUs());
	}
}
