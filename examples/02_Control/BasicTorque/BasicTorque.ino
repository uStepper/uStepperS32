/**
 * uStepper S32 - Basic torque
 *
 * Applies a small torque in each direction, then releases the motor. The
 * motor should be free to turn (unloaded) for this test; keep TORQUE_PERCENT
 * small. Change the values below and upload again to experiment.
 *
 * Before uploading, keep the shaft free and stationary: setup(TORQUE) runs
 * the electrical-angle calibration at boot.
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
#define TORQUE_PERCENT     10.0f   // % of rated torque; keep small when unloaded
#define HOLD_MS            1000

void setup()
{
  Serial.begin(115200);

  stepper.setup(TORQUE, FULL_STEPS_PER_REV);
  if (!stepper.isTorqueReady())
  {
    Serial.println(F("Torque calibration failed: keep the shaft free and reset."));
    return;
  }

  stepper.setMotorParameters(RATED_TORQUE_NM, RATED_CURRENT_A, FULL_STEPS_PER_REV);
  stepper.setTorqueLimit(50.0f);           // safety limit, % of rated torque

  stepper.setTorque(TORQUE_PERCENT);
  delay(HOLD_MS);
  stepper.setTorque(-TORQUE_PERCENT);
  delay(HOLD_MS);
  stepper.setTorque(0.0f);                 // no electromagnetic torque
}

void loop()
{
  Serial.print(F("Position: "));
  Serial.print(stepper.getPositionDeg(), 1);
  Serial.print(F(" deg  current: "));
  Serial.print(stepper.getCurrentA(), 2);
  Serial.println(F(" A"));
  delay(500);
}
