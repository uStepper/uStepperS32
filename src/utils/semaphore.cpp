#include <Arduino.h>
#include "semaphore.h"

Semaphore::Semaphore()
{
	
}

bool Semaphore::getLock()
{
	// Test-and-set must be atomic because the semaphore is shared between
	// the main context and the timer interrupt.
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	bool acquired = false;
	if (!lock)
	{
		lock = true;
		acquired = true;
	}
	__set_PRIMASK(primask);
	return acquired;
}

bool Semaphore::isLocked()
{
	return lock;
}

void Semaphore::releaseLock()
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	lock = false;
	__set_PRIMASK(primask);
}
