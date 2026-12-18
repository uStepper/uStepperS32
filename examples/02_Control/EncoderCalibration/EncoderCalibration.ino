/**
 * Encoder linearization calibration for uStepper S32.
 *
 * Run once (with the motor unloaded). The result is stored in flash and
 * applied by the library in NORMAL/DROPIN modes.
 * Torque-mode control uses the raw encoder for stability, so this table does
 * not change torque/compliant-position behavior.
 *
 * After this completes, upload BasicTorque or CompliantPosition if desired.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

void setup()
{
	Serial.begin(115200);
	uint32_t t0 = millis();
	while (!Serial && (millis() - t0) < 2000)
	{
		delay(1);
	}

	Serial.println(F("uStepper S32 encoder calibration"));
	stepper.setup(NORMAL, 200);

	if (stepper.isEncoderCalibrated())
	{
		Serial.println(F("already calibrated (send 'c' to redo, 'e' to erase)"));
	}
	else
	{
		Serial.println(F("not calibrated - send 'c' to start"));
	}
}

void loop()
{
	if (!Serial.available())
		return;

	char c = (char)Serial.read();
	if (c == 'c' || c == 'C')
	{
		Serial.println(F("calibrating (motor turns ~4 revolutions)..."));
		bool ok = stepper.calibrateEncoder(30);
		Serial.println(ok ? F("calibration OK, saved to flash") : F("calibration FAILED"));
	}
	else if (c == 'e' || c == 'E')
	{
		Serial.println(stepper.eraseEncoderCalibration() ? F("erased") : F("erase failed"));
	}
	else if (c == 's' || c == 'S')
	{
		Serial.print(F("calibrated=")); Serial.println(stepper.isEncoderCalibrated() ? 1 : 0);
		Serial.print(F("angle=")); Serial.println(stepper.encoder.getAngleMoved(), 3);
	}
}
