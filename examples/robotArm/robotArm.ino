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