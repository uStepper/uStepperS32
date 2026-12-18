/**
 * uStepper S32 - Drop-in mode
 *
 * Starts the drop-in controller serial CLI with proportional, integral and
 * differential gains set in setup(). Use the CLI to tune the loop and command
 * moves.
 *
 * Documentation:
 *   http://ustepper.com/docs/usteppers/html/index.html
 */

#include <UstepperS32.h>

UstepperS32 stepper;

void setup()
{
	// put your setup code here, to run once:
	stepper.setup(DROPIN);				  //Initialisation of the uStepper S32
	stepper.dropin.setProportional(10.0);
	stepper.dropin.setIntegral(0.0);
	stepper.dropin.setDifferential(0.0);
}

void loop()
{
	stepper.dropin.cli();
}

