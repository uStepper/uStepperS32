/**
 * uStepper S32 - Robot arm
 *
 * Minimal robot-arm sketch using the robotArmControl library. Initializes
 * the BASE joint and runs the arm controller in loop().
 *
 * Requires:
 *   - robotArmControl library
 */

#include <robotArmControl.h>

robotArmControl arm;

void setup()
{
	Serial.begin(115200); // USB CDC, needed for automatic HID upload
	arm.begin(BASE);
}

void loop()
{
	arm.run();
}