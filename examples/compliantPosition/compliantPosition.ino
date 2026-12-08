/**
 * uStepper S32 - compliant position example
 *
 * Holds a position reference with a torque limit. Push the shaft: it yields
 * when your force exceeds the limit and returns when released. The controller
 * uses an internal damped spring with a small, capped integral, so there are
 * no gains to tune for normal use. If the shaft sticks at a heavy detent with
 * the spring saturated, the controller applies a short automatic torque pulse
 * in the error direction.
 *
 * Serial commands (115200 baud, newline):
 *   p<deg>   position reference (default 0)
 *   l<pct>   compliance torque limit (default 100 % of rated)
 *   m<steps>,<torqueNm>,<currentA>  motor (default 200,0.42,1.7)
 *   g<1..5>  response preset (1 soft ... 5 stiff; default 3)
 *   k<kp>,<ki>  custom gains (Kd off; advanced)
 *   z        zero position at the current shaft angle
 *   t0       release torque (free)
 *   s        status
 *   h        help
 *
 * Rated torque/current defaults: 0.42 N.m / 1.7 A.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char line[64];
static uint8_t len = 0;
static uint32_t lastPrint = 0;
static uint8_t responseLevel = 3;

static void printStatus()
{
	Serial.print(F("pos=")); Serial.print(stepper.getPositionDeg(), 2);
	Serial.print(F(" deg  vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 1);
	Serial.print(F(" deg/s  torque=")); Serial.print(stepper.getTorque(), 1);
	Serial.print(F(" %  current=")); Serial.print(stepper.getCurrentA(), 3);
	Serial.print(F(" A  loadAngle=")); Serial.print(stepper.getLoadAngleDeg(), 1);
	Serial.print(F(" deg  g=")); Serial.println(responseLevel);
}

static void help()
{
	Serial.println(F("Commands: p<deg> position | l<pct> compliance | z zero | t0 free | s status | h help"));
	Serial.println(F("          m<steps>,<torqueNm>,<currentA> motor | g<1..5> response (1 soft .. 5 stiff)"));
	Serial.println(F("Advanced: k<kp>,<ki> custom gains (Kd off). Default: 200 steps, 0.42 N.m, 1.7 A, response 3, compliance 100 %."));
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
	case 'l':
		stepper.setComplianceTorque(atof(s));
		break;
	case 't':
		stepper.setTorque(0.0f); // t0 releases the torque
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
	case 'g':
	{
		uint8_t level = (uint8_t)atoi(s);
		if (level < 1)
			level = 1;
		if (level > 5)
			level = 5;
		responseLevel = level;
		stepper.setResponse(level);
		Serial.print(F("response preset ")); Serial.println(level);
		break;
	}
	case 'k':
	{
		char *p = strchr(s, ',');
		if (p)
		{
			float kp = atof(s);
			float ki = atof(p + 1);
			stepper.setPositionGains(kp, 0.0f, ki);
			responseLevel = 0;
			Serial.print(F("custom gains: kp=")); Serial.print(kp);
			Serial.print(F(" ki=")); Serial.println(ki);
		}
		break;
	}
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

	Serial.println(F("uStepper S32 compliant position example"));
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
	// Response presets 1 (soft) .. 5 (stiff); can be changed at runtime with g.
	stepper.setResponse(3);
	stepper.setMaxVelocity(40.0f);
	stepper.setMaxAcceleration(300.0f);
	stepper.zeroPosition();
	stepper.setPosition(0.0f);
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

	if (millis() - lastPrint > 500)
	{
		lastPrint = millis();
		printStatus();
	}
}
