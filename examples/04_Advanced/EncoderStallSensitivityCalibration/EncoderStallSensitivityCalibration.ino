/**
 * uStepper S32 - Encoder stall sensitivity calibration
 *
 * Steps through 25..150 RPM and finds the encoder stall sensitivity that
 * just detects a stall at each speed. Use the result with the encoderStall
 * example.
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
uint8_t rpm[6] = {25, 50, 80, 120, 130, 150};

void setup(){
  stepper.setup();								//Initialize uStepper S32
  stepper.checkOrientation(30.0);       		//Check orientation of motor connector with +/- 30 microsteps movement
  stepper.encoder.encoderStallDetectEnable = 1; //Enable the encoder stall detect
  Serial.begin(9600);
}

void loop() {
  Serial.println("-- Encoder Stall Test --");

  // Run through all five rpm's
  for( uint8_t i = 0; i < sizeof(rpm); i++ ){
    Serial.print(rpm[i]); Serial.println(" rpm");
    stepper.setRPM(rpm[i]); 
    delay(1000);
    for(uint8_t stallValue = 0; stallValue<220;stallValue++)
    {
      stepper.encoder.encoderStallDetectSensitivity = 1-(stallValue*0.05);
      delay(100);
      if(!stepper.encoder.encoderStallDetect)
      {
        Serial.print("Sensitivity must be less than: ");
        Serial.println(1-(stallValue*0.05));
        stallValue=220;
      }
    }
    stepper.stop();
  } 
  while(1);
}
