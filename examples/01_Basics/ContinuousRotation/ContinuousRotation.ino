/**
 * uStepper S32 - Continuous rotation
 *
 * Runs the motor continuously in one direction and prints the angle. Change
 * RUN_RPM to reverse or change speed, then upload again. No serial commands
 * are required.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <UstepperS32.h>

UstepperS32 stepper;

#define FULL_STEPS_PER_REV       200
#define MICROSTEPS_PER_FULL_STEP 64
#define RUN_RPM                  -100.0f   // negative reverses direction

void setup()
{
  Serial.begin(115200);

  // Optional microstepping resolution (default is 256).
  stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);

  stepper.setup(NORMAL, FULL_STEPS_PER_REV);
  stepper.setRPM(RUN_RPM);
}

void loop()
{
  Serial.print(F("Shaft angle: "));
  Serial.print(stepper.encoder.getAngleMoved(), 1);
  Serial.println(F(" deg"));
  delay(500);
}
