/**
 * uStepper S32 - Stallguard stall detection
 *
 * Runs through six speeds (25..150 RPM). At each speed it enables Stallguard
 * with STALLSENSITIVITY and waits for a stall, then clears it and moves on.
 *
 * Safety: place the motor on a solid surface where it cannot harm anyone
 * during the test.
 *
 * Note: Stallguard is very sensitive and depends on speed, current and load;
 * encoder stall detection is less sensitive but more independent of those
 * conditions.
 *
 * Version: 1.1.0
 * Author:  Emil Jacobsen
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

#define STALLSENSITIVITY 2//sensitivity of the stall detection, between -64 and 63 - high number is less sensitive

uint8_t rpm[6] = {25, 50, 80, 120, 130, 150};

void setup(){
  stepper.setup();						//Initialize uStepper S32
  stepper.checkOrientation(30.0);       //Check orientation of motor connector with +/- 30 microsteps movement  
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
    stepper.enableStallguard(STALLSENSITIVITY, true, rpm[i]);

    // Wait for stall to be detected - print stall value as we wait
    while( !stepper.isStalled() )
    {
      // Use the Serial Plotter to effectively see this value. Must be above 0 when running and stall will make it drop. 
      // If 0 when running, increase Sensitivity, if not running decrease Sensitivity
      Serial.println(stepper.driver.getStallValue());
    }
    // Clear stallguard
    stepper.clearStall();
    
    delay(2000);
  }
  
}
