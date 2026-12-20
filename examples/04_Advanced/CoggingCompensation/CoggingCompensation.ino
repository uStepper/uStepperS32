/**
 * uStepper S32 - cogging / detent compensation (advanced)
 *
 * The motor must be UNLOADED during calibration. Send 'c' to run the
 * self-driven calibration (about 50 s). It builds a 2048-entry torque table
 * over one mechanical revolution. Then turn the shaft by hand and compare
 * 'o0' (off) and 'o1' (on).
 *
 * Commands (115200 baud, newline):
 *   c        calibrate (shaft unloaded / uncoupled)
 *   o<0|1>   enable/disable compensation (default off)
 *   s        status / summary
 *   h        help
 *
 * The table is stored in RAM only and is not saved to flash. Results are
 * specific to this motor and mechanical assembly; compare o0/o1 before relying
 * on it. Motor defaults: 200 steps, 0.42 N.m, 1.7 A.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

#define FULL_STEPS_PER_REV 200
#define RATED_TORQUE_NM    0.42f
#define RATED_CURRENT_A    1.7f

static char line[32];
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
	Serial.println(F("Commands: c calibrate (unloaded) | o<0|1> compensation | s status | h help"));
	Serial.println(F("After calibration, turn the shaft by hand and compare o0/o1."));
}

static void handle(char *s)
{
	while (*s == ' ') s++;
	if (!*s) return;
	char c = *s++;
	switch (c)
	{
		case 'c':
			Serial.println(F("calibrating (shaft must be unloaded) ..."));
			Serial.println(stepper.calibrateCogging() ? F("calibration OK") : F("calibration FAILED"));
			printTable();
			break;
		case 'o':
			stepper.setCoggingComp(atoi(s) != 0);
			printStatus();
			break;
		case 's':
			printStatus();
			printTable();
			break;
		case 'h':
		default:
			help();
			break;
	}
}

void setup()
{
	Serial.begin(115200);
	uint32_t t0 = millis();
	while (!Serial && (millis() - t0) < 2000) delay(1);

	Serial.println(F("uStepper S32 cogging compensation (advanced)"));
	stepper.setup(TORQUE, FULL_STEPS_PER_REV);
	if (!stepper.isTorqueReady())
	{
		Serial.println(F("TORQUE calibration failed: keep the shaft free and stationary, then reset."));
		return;
	}
	stepper.setMotorParameters(RATED_TORQUE_NM, RATED_CURRENT_A, FULL_STEPS_PER_REV);
	stepper.setTorqueLimit(100.0f);
	stepper.setComplianceTorque(100.0f);
	stepper.setResponse(3);
	stepper.setMaxVelocity(40.0f);
	stepper.setMaxAcceleration(300.0f);
	// cogging calibration requires position mode (and the shaft unloaded)
	stepper.setTorque(0.0f);
	stepper.setPosition(0.0f);
	stepper.zeroPosition();
	help();
}

void loop()
{
	while (Serial.available())
	{
		char c = (char)Serial.read();
		if (c == '\r') continue;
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
