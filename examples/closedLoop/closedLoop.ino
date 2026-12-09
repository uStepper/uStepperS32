/**
 * uStepper S32 - Closed-loop position control
 *
 * Shows how to enable closed-loop position control: select CLOSEDLOOP in
 * setup() with the full steps per revolution, then command moves normally.
 * The sketch turns one revolution and prints the encoder angle.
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

void setup(void){
  stepper.setup(CLOSEDLOOP,200);     	//Initialize uStepper S32 to use closed loop control with 200 steps per revolution motor - i.e. 1.8 deg stepper  
  stepper.checkOrientation(30.0);       //Check orientation of motor connector with +/- 30 microsteps movement
  // For the closed loop position control the acceleration and velocity parameters define the response of the control:
  stepper.setMaxAcceleration(2000);     //use an acceleration of 2000 fullsteps/s^2
  stepper.setMaxVelocity(800);          //Max velocity of 800 fullsteps/s
  stepper.setControlThreshold(15);		//Adjust the control threshold - here set to 15 microsteps before making corrective action
  stepper.moveSteps(51200);             //Turn shaft 51200 steps, counterClockWise (equal to one revolution with the TMC native 1/256 microstepping)
  Serial.begin(9600);
}

void loop(void)
{
  Serial.println(stepper.encoder.getAngleMoved());    //Print out the current angle of the motor shaft.
}