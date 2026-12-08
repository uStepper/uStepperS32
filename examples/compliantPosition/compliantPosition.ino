/**
 * uStepper S32 - compliant position example
 *
 * Holds a position reference with a torque limit. Push the shaft: it yields
 * when your force exceeds the limit and returns when released. A continuous
 * friction compensation term breaks static friction so the spring returns to
 * the reference; Kp/Kd/Ki shape the spring stiffness and damping.
 *
 * Serial commands (115200 baud, newline):
 *   p<deg>        position reference (default 0)
 *   l<pct>        compliance torque limit (default 30 % of rated)
 *   f<pct>        friction compensation (default 35 %; f0 disables)
 *   k<kp>,<kd>,<ki> position gains (default 5,0.3,0.5)
 *   j<pct>,<ms>   optional pulse kick (ignored while f>0)
 *   t<pct>        switch to direct torque mode (t0 = free); p<deg> returns
 *   s             status
 *   z             zero position at the current shaft angle
 *   h             help
 *
 * Rated torque/current defaults: 0.42 N.m / 1.7 A.
 * Pure spring/damper without friction return: k5,0.3,0 and f0.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

static char line[64];
static uint8_t len = 0;
static uint32_t lastPrint = 0;

static void printStatus()
{
	Serial.print(F("pos=")); Serial.print(stepper.getPositionDeg(), 2);
	Serial.print(F(" deg  vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 1);
	Serial.print(F(" deg/s  torque=")); Serial.print(stepper.getTorque(), 1);
	Serial.print(F(" %  current=")); Serial.print(stepper.getCurrentA(), 3);
	Serial.print(F(" A  loadAngle=")); Serial.print(stepper.getLoadAngleDeg(), 1);
	Serial.println(F(" deg"));
}

static void help()
{
	Serial.println(F("Commands: p<deg> position | l<pct> compliance | f<pct> friction comp | j<pct>,<ms> kick | k<kp>,<kd>,<ki> gains"));
	Serial.println(F("          t<pct> direct torque (t0 free) | s status | z zero | h help"));
	Serial.println(F("Defaults: l30, k5,0.3,0.5, f35 (spring/damper with friction return)"));
	Serial.println(F("For a pure spring/damper: k5,0.3,0 and f0"));
	Serial.println(F("Push the shaft and release it to feel the compliant hold."));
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
	case 'j':
	{
		char *comma = strchr(s, ',');
		float pct = atof(s);
		uint16_t ms = comma ? (uint16_t)atof(comma + 1) : 100;
		stepper.setStictionKick(pct, ms);
		break;
	}
	case 'f':
		stepper.setFrictionComp(atof(s));
		break;
	case 'k':
	{
		char *comma = strchr(s, ',');
		if (comma)
		{
			*comma++ = 0;
			char *comma2 = strchr(comma, ',');
			float kp = atof(s);
			float kd = atof(comma);
			float ki = comma2 ? atof(comma2 + 1) : 0.0f;
			stepper.setPositionGains(kp, kd, ki);
		}
		break;
	}
	case 't':
		stepper.setTorque(atof(s));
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

	Serial.println(F("uStepper S32 compliant position example"));
	stepper.setup(TORQUE, 200);
	stepper.setRatedTorqueCurrent(0.42f, 1.7f);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(30.0f);
	stepper.setMinCurrent(20.0f);
	// Kp = spring stiffness, Kd = damping, Ki removes the friction deadband.
	stepper.setPositionGains(5.0f, 0.3f, 0.5f);
	// Continuous Coulomb-friction compensation: breaks stiction and lets the
	// spring return to the reference even at low compliance limits.
	stepper.setFrictionComp(35.0f);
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
