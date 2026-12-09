/**
 * uStepper S32 - Gyro balance
 *
 * Uses a gyro/accelerometer (uStepper Gyro Shield) as feedback for the
 * closed-loop controller.
 *
 * The MPU6050 sources are derived from the TinyMPU6050 library; see
 * LICENSE_TinyMPU6050.
 *
 * Version: 2.3.0
 * Author:  Mogens Groth Nicolaisen
 *
 * Documentation:
 *   http://ustepper.com/docs/usteppers/html/index.html
 *
 * (C) 2023 uStepper ApS - www.ustepper.com - administration@ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International. Provided without warranty; use at your own risk. uStepper
 * ApS and the author are not liable for any damage caused by this code.
 */

#include <UstepperS32.h>
UstepperS32 stepper;
#include "TinyMPU6050.h"

MPU6050 mpu;

void setup(){
  Serial.begin(115200);            // USB CDC, needed for automatic HID upload
  stepper.setup(CLOSEDLOOP,200);   //Initialize uStepper S32 to use closed loop control with 200 steps per revolution motor - i.e. 1.8 deg stepper
  stepper.checkOrientation(30.0);  //Check orientation of motor connector with +/- 30 microsteps movement
  stepper.setMaxAcceleration(500); //Use an acceleration of 500 fullsteps/s^2
  stepper.setMaxVelocity(500);     //Max velocity of 500 fullsteps/s
  mpu.Initialize();				   // Initialization of MPU
  mpu.Calibrate();				   // Calibration - LED will blink until calibration is done !
  stepper.encoder.setHome(-mpu.GetAngZ());
}

void loop(){
  mpu.Execute();
  stepper.moveToAngle(-mpu.GetAngZ());
}