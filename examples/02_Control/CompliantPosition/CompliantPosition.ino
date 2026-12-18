/**
 * uStepper S32 - Compliant position
 *
 * Holds a position reference with a strict maximum counter-torque. Push the
 * shaft by hand: inside the yield band it behaves like a spring, outside it
 * applies a constant counter-torque toward the reference and returns when
 * released. Upload, push the shaft, and watch it return. Change TARGET_DEG and
 * upload again to test a position command.
 *
 * No serial commands are required. Before uploading/reset, keep the shaft free
 * and stationary: setup(TORQUE) calibrates the electrical angle at boot.
 *
 * Advanced interactive tuning is available in 04_Advanced/CompliantPositionTuning.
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
#define MAX_TORQUE_PCT     40.0f   // strict counter-torque limit, % rated torque
#define YIELD_BAND_DEG     2.0f    // spring/servo region around the reference
#define TARGET_DEG         0.0f    // try 90.0f to watch a position command
#define RESPONSE_LEVEL     3       // 1 soft .. 5 stiff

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
  stepper.setTorqueLimit(100.0f);            // safety cap
  stepper.setComplianceTorque(MAX_TORQUE_PCT); // strict position counter-torque cap
  stepper.setTorqueYieldBand(YIELD_BAND_DEG);
  stepper.setResponse(RESPONSE_LEVEL);

  stepper.zeroPosition();
  stepper.setPosition(TARGET_DEG);
}

void loop()
{
  Serial.print(F("pos=")); Serial.print(stepper.getPositionDeg(), 2);
  Serial.print(F(" deg  torque=")); Serial.print(stepper.getTorque(), 1);
  Serial.print(F(" %  current=")); Serial.print(stepper.getCurrentA(), 2);
  Serial.println(F(" A"));
  delay(500);
}
