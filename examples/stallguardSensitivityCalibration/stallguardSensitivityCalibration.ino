/**
 * uStepper S32 - Stallguard sensitivity calibration
 *
 * Runs through six speeds (25..150 RPM) and searches the Stallguard
 * threshold that just detects a stall at each speed. Use the printed value
 * in your application.
 *
 * Note: Stallguard is very sensitive and depends on speed, current and load;
 * encoder stall detection is less sensitive but more independent of those
 * conditions.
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
#define STEPSPERREV 200 //This is 200 for a 1.8deg stepper (most common) and e.g. 400 for a 0.9deg stepper

uint8_t rpm[6] = {25, 50, 80, 120, 130, 150};

void setup(){
  stepper.setup();					//Initialize uStepper S32
  stepper.checkOrientation(30.0);   //Check orientation of motor connector with +/- 30 microsteps movement 
  Serial.begin(9600);
}


void loop() {
  Serial.println("-- Stallguard test --");
  // Run through all five rpm's
  for( uint8_t i = 0; i < sizeof(rpm); i++ ){
    Serial.print(rpm[i]); Serial.println(" rpm");
    stepper.setRPM(rpm[i]);
    // Enabled stallguard, with threshold set by STALLSENSITIVITY and stop automatic on stall.
    // Hint: If stopOnStall is set to false, you have to use .stop() or setRPM(0) in order to stop the motor on stall. 
    for(int8_t stallValue = -63; stallValue<65;stallValue++)
    {
      stepper.enableStallguard(stallValue, true, rpm[i]);
      delay(200);
      if(stepper.driver.getVelocity()>(rpm[i]-1)*256*STEPSPERREV/60)// Speed in RPM * 60 seconds * 256 usteps * stepsPerRev = steps/s
      {
        Serial.print("Sensitivity ~ ");
        Serial.println(stallValue+1);
        stallValue=65;
      }
    }
    // Clear stallguard
    stepper.stop();
    stepper.clearStall();
    
    delay(2000);
  }
  while(1);  
}
