/**
 * uStepper S32 - Microstepping
 *
 * Shows how to select the microstepping resolution before setup(), read it
 * back and inspect the applied ramp limits. Lower microstepping values allow
 * higher fullstep acceleration because the TMC5130 acceleration register has a
 * fixed 16-bit limit. No serial commands are required.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

#define FULL_STEPS_PER_REV       200
#define MICROSTEPS_PER_FULL_STEP 64
#define MOVE_DEGREES             90.0f
#define MAX_ACCEL_REV_S2         100.0f
#define MAX_VELOCITY_FULLSTEPS_S 1000.0f

void setup()
{
  Serial.begin(115200);

  // Valid values: 1, 2, 4, 8, 16, 32, 64, 128, 256 (default 256).
  // Call before setup() to configure the driver and all conversions cleanly.
  if (!stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP))
  {
    Serial.println(F("Unsupported microstepping value, keeping default"));
  }

  stepper.setup(NORMAL, FULL_STEPS_PER_REV);

  bool accelOk = stepper.setMaxAcceleration(MAX_ACCEL_REV_S2 * FULL_STEPS_PER_REV);
  bool velOk = stepper.setMaxVelocity(MAX_VELOCITY_FULLSTEPS_S);

  Serial.print(F("Microsteps/full step: "));
  Serial.println(stepper.getMicrostepping());
  Serial.print(F("Applied max acceleration (fullsteps/s^2): "));
  Serial.print(stepper.getMaxAcceleration(), 1);
  Serial.println(accelOk ? F("") : F(" (clamped)"));
  Serial.print(F("Applied max velocity (fullsteps/s): "));
  Serial.print(stepper.getMaxVelocity(), 1);
  Serial.println(velOk ? F("") : F(" (clamped)"));

  stepper.moveAngle(MOVE_DEGREES);
}

void loop()
{
  Serial.print(F("Shaft angle: "));
  Serial.print(stepper.encoder.getAngleMoved(), 1);
  Serial.println(F(" deg"));
  delay(500);
}
