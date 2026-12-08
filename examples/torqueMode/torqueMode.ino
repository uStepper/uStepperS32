/**
 * uStepper S32 - torque mode example
 *
 * Applies a torque command in percent of rated torque (-100 .. +100).
 * 0 % means free (no torque). The motor is unloaded, so any positive or
 * negative torque will accelerate the shaft; use a small value or a load.
 *
 * Serial commands (115200 baud, newline):
 *   t<pct>   set torque, -100..100 % of rated torque
 *   m<pct>   safety torque limit (default 50 %)
 *   s        print status
 *   z        zero the reported position
 *   h        help
 *
 * Rated torque/current defaults: 0.42 N.m / 1.7 A. Change them to match your
 * motor with setRatedTorqueCurrent().
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char line[64];
static uint8_t len = 0;
static uint32_t lastPrint = 0;

static void printStatus()
{
	Serial.print(F("torque=")); Serial.print(stepper.getTorque(), 1);
	Serial.print(F(" %  current=")); Serial.print(stepper.getCurrentA(), 3);
	Serial.print(F(" A  loadAngle=")); Serial.print(stepper.getLoadAngleDeg(), 1);
	Serial.print(F(" deg  pos=")); Serial.print(stepper.getPositionDeg(), 2);
	Serial.print(F(" deg  vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 1);
	Serial.println(F(" deg/s"));
}

static void help()
{
	Serial.println(F("Commands: t<pct> torque | m<pct> limit | s status | z zero | h help"));
	Serial.println(F("Example: t20 applies +20 % of rated torque"));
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
	case 't':
		stepper.setTorque(atof(s));
		printStatus();
		break;
	case 'm':
		stepper.setTorqueLimit(atof(s));
		break;
	case 's':
		printStatus();
		break;
	case 'z':
		stepper.zeroPosition();
		Serial.println(F("position zeroed"));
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

	Serial.println(F("uStepper S32 torque mode example"));
	stepper.setup(TORQUE, 200);
	stepper.setRatedTorqueCurrent(0.42f, 1.7f);
	stepper.setTorqueLimit(50.0f);   // start conservative
	stepper.setMinCurrent(20.0f);
	stepper.setTorque(0.0f);         // free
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

	if (millis() - lastPrint > 1000)
	{
		lastPrint = millis();
		// Uncomment to print periodically:
		// printStatus();
	}
}
