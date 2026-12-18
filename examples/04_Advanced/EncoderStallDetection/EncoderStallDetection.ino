/**
 * uStepper S32 - Encoder stall detection
 *
 * Runs at 100 RPM and stops when the encoder detects a stall. The stall
 * sensitivity is set with encoderStallDetectSensitivity (-10..1).
 *
 * Note: Stallguard is an alternative; see limitDetection and
 * stallguardIsStalled. Stallguard is very sensitive and depends on speed,
 * current and load; encoder stall detection is less sensitive but more
 * independent of those conditions.
 *
 * Version: 1.0.0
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

void setup(){
  stepper.setup();											//Initialize uStepper S32
  stepper.checkOrientation(30.0);       					//Check orientation of motor connector with +/- 30 microsteps movement
  stepper.setRPM(100);										//Set speed 
  stepper.encoder.encoderStallDetectSensitivity = -0.25;	//Encoder stalldetect sensitivity - From -10 to 1 where lower number is less sensitive and higher is more sensitive. -0.25 works for most.
  stepper.encoder.encoderStallDetectEnable = 1; 			//Enable the encoder stall detect
  Serial.begin(9600);
}

void loop() {
  bool stall = stepper.encoder.encoderStallDetect;//Read the stall decision
  Serial.println(stall);// Print out the result - 1 = stall detected
  if(stall)// Look for stall
    {
      stepper.stop();// Stop motor !
      while(1);// Stop program
    }
}
