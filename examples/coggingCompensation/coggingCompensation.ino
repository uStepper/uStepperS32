/**
 * uStepper S32 - cogging calibration / compensation example
 *
 * The motor must be UNLOADED during calibration. The routine turns the shaft
 * forward and back at a slow speed and builds a 2048-entry position-dependent
 * torque table over one mechanical revolution. Compensation is then available
 * as a feed-forward term. For the highest accuracy, measure the table on a
 * back-to-back test stand at the torque level of interest (see tools/torqueRig
 * and tools/torque_rig.py).
 *
 * Serial commands (115200 baud, newline):
 *   c        calibrate cogging (shaft unloaded, ~50 s)
 *   o<0|1>   enable/disable compensation
 *   w<scale> compensation sign/scale (w1 or w-1)
 *   m<steps>,<torqueNm>,<currentA>  motor (default 200,0.42,1.7)
 *   r<1..5>  response preset (1 soft ... 5 stiff; default 3)
 *   g        table summary
 *   s        status
 *   h        help
 *
 * After calibration, enable compensation with `o1`, then turn the shaft by
 * hand and compare `o0` / `o1`. If `o1` feels worse, try `w-1`.
 * The table is indexed by the absolute 15-bit encoder angle; it is loaded in
 * RAM and is not stored in flash (re-calibrate or upload it after a reset).
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char line[64];
static uint8_t len = 0;

static void printStatus()
{
	Serial.print(F("pos=")); Serial.print(stepper.getPositionDeg(), 2);
	Serial.print(F(" deg  torque=")); Serial.print(stepper.getTorque(), 1);
	Serial.print(F(" %  coggingReady=")); Serial.print(stepper.torque.isCoggingReady() ? 1 : 0);
	Serial.print(F("  comp=")); Serial.println(stepper.torque.isCoggingCompEnabled() ? 1 : 0);
}

static void printTable()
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
}

static void help()
{
	Serial.println(F("Commands: c calibrate (unloaded) | o<0|1> compensation | w<scale> sign | g table | s status | h help"));
	Serial.println(F("          m<steps>,<torqueNm>,<currentA> motor | r<1..5> response (1 soft .. 5 stiff)"));
	Serial.println(F("After calibration, turn the shaft by hand and compare o0/o1."));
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
	case 'c':
		Serial.println(F("calibrating (shaft must be free/unloaded)..."));
		Serial.println(stepper.calibrateCogging() ? F("calibration OK") : F("calibration FAILED"));
		printTable();
		break;
	case 'o':
		stepper.setCoggingComp(atof(s) != 0.0f);
		break;
	case 'w':
		stepper.torque.setCoggingScale(atof(s));
		break;
	case 'm':
	{
		char *p1 = strchr(s, ',');
		char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
		if (p1 && p2)
		{
			uint16_t steps = (uint16_t)atoi(s);
			float ratedTorque = atof(p1 + 1);
			float ratedCurrent = atof(p2 + 1);
			stepper.setMotorParameters(ratedTorque, ratedCurrent, steps);
			Serial.print(F("motor set: ")); Serial.print(steps);
			Serial.print(F(" steps, ")); Serial.print(ratedTorque);
			Serial.print(F(" N.m, ")); Serial.print(ratedCurrent);
			Serial.println(F(" A"));
		}
		break;
	}
	case 'r':
	{
		uint8_t level = (uint8_t)atoi(s);
		if (level < 1)
			level = 1;
		if (level > 5)
			level = 5;
		stepper.setResponse(level);
		Serial.print(F("response preset ")); Serial.println(level);
		break;
	}
	case 'g':
		printTable();
		break;
	case 's':
		printStatus();
		break;
	case 'h':
		help();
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
		delay(1);

	Serial.println(F("uStepper S32 cogging example"));
	stepper.setup(TORQUE, 200);
	if (!stepper.isTorqueReady())
	{
		Serial.println(F("TORQUE calibration failed: keep the shaft free and stationary, then reset."));
		return;
	}
	stepper.setMotorParameters(0.42f, 1.7f, 200);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(100.0f);
	stepper.setMinCurrent(15.0f);
	stepper.setResponse(3);
	stepper.setMaxVelocity(40.0f);
	stepper.setMaxAcceleration(300.0f);
	stepper.setTorque(0.0f);
	stepper.zeroPosition();
	help();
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
}
