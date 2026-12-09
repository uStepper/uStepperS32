/**
 * uStepper S32 - Continuous rotation
 *
 * Runs the motor continuously in either direction and stops an ongoing move.
 *
 * Serial commands (9600 baud):
 *   1  continuous clockwise
 *   2  continuous counter-clockwise
 *   3  stop
 *
 * Version: 2.3.0
 * Author:  Thomas H. Olsen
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
  stepper.setup();					 //Initialize uStepper S32
  stepper.checkOrientation(30.0);    //Check orientation of motor connector with +/- 30 microsteps movement
  Serial.begin(9600);
  stepper.setRPM(-100);				 //Set speed to -100
}

void loop() {
  char cmd;

  // put your main code here, to run repeatedly:
  while(!Serial.available());
  Serial.println("ACK!");
  cmd = Serial.read();
  if(cmd == '1')                      //Run continous clockwise
  {
    stepper.setRPM(-100);
  }
  
  else if(cmd == '2')                 //Run continous counter clockwise
  {
    stepper.setRPM(100);
  }
  
  else if(cmd == '3')                 //Stop without deceleration and block motor
  {
    stepper.stop();
  }
}