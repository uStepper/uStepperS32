/**
 * uStepper S32 - Limit detection with Stallguard
 *
 * Detects hard limits without endstop switches. The motor moves to each end
 * and uses Stallguard to stop at the load; the rail length is printed.
 *
 * Safety: place the motor on a solid surface where it cannot harm anyone
 * during the test.
 *
 * Note: Stallguard is very sensitive and depends on speed, current and load;
 * encoder stall detection is less sensitive but more independent of those
 * conditions.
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

#define STEPSPERREV 200 //Number of steps pr revolution. 200 for a 1.8deg motor, 400 for a 0.9deg motor
#define RES (STEPSPERREV *256)/360.0//calculate microstep pr. degree
#define STEPPRMM 53.55//full step pr. mm for the rail used in the demo
#define MMPRSTEP 1/(STEPPRMM*256)//mm pr. microstep
#define MMPRDEG MMPRSTEP*RES//mm pr. degree
#define STALLSENSITIVITY 2//sensitivity of the stall detection, between -64 and 63 - higher number is less sensitive

// Desired rpm for homing
int16_t rpm = 50;

void setup(){
  stepper.setup(NORMAL, STEPSPERREV); 	//Initialize uStepper S32
  stepper.checkOrientation(30.0);       //Check orientation of motor connector with +/- 30 microsteps movement
  stepper.setMaxAcceleration(2000);		//Use an acceleration of 2000 fullsteps/s^2
  stepper.setMaxVelocity(500);			//Max velocity of 500 fullsteps/s
  Serial.begin(9600);
}

void loop() {
  float railLength;

  railLength = stepper.moveToEnd(CW, rpm, STALLSENSITIVITY);      //Reset to CW endpoint
  Serial.println(railLength*MMPRDEG);//find end positions and read out the recorded end position
  railLength = stepper.moveToEnd(CCW, rpm, STALLSENSITIVITY);    //Go to CCW end
  Serial.println(railLength*MMPRDEG);//find end positions and read out the recorded end position
  
  while(1);
}
