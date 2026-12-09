/**
 * uStepper S32 - Bounce
 *
 * Moves the shaft back and forth between +360 and -360 degrees and prints
 * the encoder angle on the serial monitor.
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
float angle = 360.0; //amount of degrees to move

void setup(){
	stepper.setup();				  //Initialize uStepper S32
	stepper.checkOrientation(30.0);   //Check orientation of motor connector with +/- 30 microsteps movement
	stepper.setMaxAcceleration(2000); //use an acceleration of 2000 fullsteps/s^2
	stepper.setMaxVelocity(500);	  //Max velocity of 500 fullsteps/s
	Serial.begin(9600);
}

void loop()
{
	if (!stepper.getMotorState()) //If motor is at standstill
	{
		delay(1000);
		stepper.moveAngle(angle); //start new movement
		angle = -angle;			  //invert angle variable, so the next move is in opposite direction
	}
	Serial.print("Angle: ");
	float angle = stepper.encoder.getAngleMoved();
	Serial.print(angle); //print out angle moved since last reset
	Serial.println(" Degrees");
}