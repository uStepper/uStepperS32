/**
 * uStepper S32 — cogging calibration / compensation example
 *
 * The motor must be UNLOADED during calibration. The routine turns the shaft
 * two revolutions forward and back at a slow speed and builds a position-
 * dependent torque table over one electrical period. Compensation is then
 * available as a feed-forward term.
 *
 * Serial commands (115200 baud, newline):
 *   c             calibrate cogging (unloaded, ~60 s)
 *   o<0|1>        enable/disable compensation
 *   w<scale>      compensation sign/scale (w1 or w-1)
 *   g             table summary
 *   p<deg>        position reference (for a slow manual/visual check)
 *   v<fullsteps/s> max velocity for position moves (e.g. v10 = ~18 deg/s)
 *   l<pct>        compliance torque limit
 *   s             status
 *   h             help
 *
 * After calibration, enable compensation with `o1`, then slowly turn the
 * shaft by hand (or command a slow position move) and compare `o0` / `o1`.
 * If `o1` feels worse, try `w-1`.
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
	Serial.println(F("Commands: c calibrate (unloaded) | o<0|1> comp | w<scale> sign | g table"));
	Serial.println(F("          p<deg> position | v<fullsteps/s> velocity | l<pct> compliance | s status | h help"));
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
	case 'g':
		printTable();
		break;
	case 'p':
		stepper.setPosition(atof(s));
		break;
	case 'v':
		stepper.setMaxVelocity(atof(s));
		break;
	case 'l':
		stepper.setComplianceTorque(atof(s));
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
	stepper.setRatedTorqueCurrent(0.42f, 1.7f);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(20.0f);
	stepper.setMinCurrent(20.0f);
	stepper.setPositionGains(5.0f, 0.2f, 0.0f);
	stepper.setPosition(0.0f);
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
