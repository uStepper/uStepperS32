#include "../UstepperS32.h"
void mainTimerCallback()
{
	if (ptr->mode == TORQUE)
	{
		ptr->torque.fastLoop();
		return;
	}

	if (!ptr->encoder.semaphore.isLocked())
	{
		ptr->encoder.sample();
		if (ptr->mode == CLOSEDLOOP)
		{
			callbacks._closedLoopCallback();
		}
		else if (ptr->mode == DROPIN)
		{
			callbacks._dropInHandler();
		}
	}
}