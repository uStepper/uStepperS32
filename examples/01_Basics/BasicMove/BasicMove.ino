/**
 * uStepper S32 - Basic move
 *
 * Simplest motion example: initializes the board, commands one fixed move and
 * prints the shaft angle. Change MOVE_DEGREES and upload again to try another
 * movement. No serial commands are required.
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

void setup()
{
  Serial.begin(115200);

  // Optional: 1, 2, 4, 8, 16, 32, 64, 128 or 256 microsteps/full step.
  stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);

  // NORMAL mode uses the TMC5130 step/dir motion controller.
  stepper.setup(NORMAL, FULL_STEPS_PER_REV);
  stepper.setMaxAcceleration(2000);  // fullsteps/s^2
  stepper.setMaxVelocity(500);       // fullsteps/s

  // One fixed relative move. Use moveToAngle() for an absolute target.
  stepper.moveAngle(MOVE_DEGREES);
}

void loop()
{
  Serial.print(F("Shaft angle: "));
  Serial.print(stepper.encoder.getAngleMoved(), 1);
  Serial.println(F(" deg"));
  delay(500);
}
