#include "../UstepperS32.h"

extern UstepperS32 *ptr;
TMC5130::TMC5130() : spiHandle(
						 csActivePolarity_t(activeLow),
						 GPIO(LL_GPIO_PIN_15, 15, GPIOB), //DRIVERMOSI
						 GPIO(LL_GPIO_PIN_14, 14, GPIOB),
						 GPIO(LL_GPIO_PIN_13, 13, GPIOB),
						 GPIO(LL_GPIO_PIN_12, 12, GPIOB),
						 SPI2),
					 enablePin(LL_GPIO_PIN_1, 1, GPIOA),
					 sdPin(LL_GPIO_PIN_8, 8, GPIOC),
					 spiPin(LL_GPIO_PIN_1, 1, GPIOC),
					 semaphore()
{
}

// TMC5130 CHOPCONF.MRES: 0 = 256 microsteps ... 8 = full step.
static int8_t microstepsToMres(uint16_t microsteps)
{
	switch (microsteps)
	{
	case 256: return 0;
	case 128: return 1;
	case 64: return 2;
	case 32: return 3;
	case 16: return 4;
	case 8: return 5;
	case 4: return 6;
	case 2: return 7;
	case 1: return 8;
	default: return -1;
	}
}

void TMC5130::init(uint16_t microstepsPerFullStep)
{
	if (microstepsToMres(microstepsPerFullStep) < 0)
		microstepsPerFullStep = 256;
	this->microSteps = microstepsPerFullStep;
	uint8_t mres = (uint8_t)microstepsToMres(this->microSteps);

	this->enablePin.configureOutput();
	this->enablePin.set(); //Set EN high
	this->spiHandle.init();
	// TMC5130 requires SPI mode 3 (clock idle high, data sampled on the second edge).
	this->spiHandle.setClockMode(true, true);
	this->sdPin.configureOutput();
	this->spiPin.configureOutput();

	this->sdPin.reset(); // SD_MODE low: internal ramp generator mode
	this->spiPin.set();  // SPI_MODE high: SPI interface available
	this->enablePin.reset(); // ENN low: driver enabled

	this->reset();

	/* Set motor current */
	this->writeRegister(IHOLD_IRUN, IHOLD(this->holdCurrent) | IRUN(this->current) | IHOLDDELAY(this->holdDelay));

	this->enableStealth();

	/* Set all-round chopper configuration */
	this->writeRegister(CHOPCONF, MRES(mres) | TOFF(2) | TBL(2) | HSTRT_TFD(4) | HEND(0) | DEDGE(0));

	/* Set startup ramp mode */
	this->setRampMode(POSITIONING_MODE);

	/* Reset position */
	this->writeRegister(XACTUAL, 0);
	this->writeRegister(XTARGET, 0);

	this->setDeceleration(0xFFFE);
	this->setAcceleration(0xFFFE);

	this->stop();

	uint32_t t0 = millis();
	while (this->readRegister(VACTUAL) != 0 && (millis() - t0) < 1000)
		;
}

bool TMC5130::setMicrostepping(uint16_t microstepsPerFullStep)
{
	int8_t mres = microstepsToMres(microstepsPerFullStep);
	if (mres < 0)
		return false;
	this->microSteps = microstepsPerFullStep;
	uint32_t chopconf = (uint32_t)this->readRegister(CHOPCONF);
	chopconf &= ~(0x0FUL << 24);
	chopconf |= (uint32_t)MRES((uint32_t)mres);
	this->writeRegister(CHOPCONF, chopconf);
	return true;
}

int32_t TMC5130::getVelocity(void)
{
	int32_t value = this->readRegister(VACTUAL);

	// VACTUAL is 24bit two's compliment
	if (value & 0x00800000)
		value |= 0xFF000000;

	return (value);
}

uint8_t TMC5130::readMotorStatus(void)
{
	this->readRegister(XACTUAL);
	return this->status;
}

void TMC5130::enableStallguard(int8_t threshold, bool stopOnStall, float rpm)
{
	// Limit threshold
	if (threshold > 63)
		threshold = 63;
	else if (threshold < -64)
		threshold = -64;

	rpm = fabsf(rpm);
	// Limit rpm
	if (rpm > 1000)
		rpm = 1000;
	else if (rpm < 2)
		rpm = 2;

	/* Disable StealthChop for stallguard operation (read-modify-write so
	   direction, direct_mode and diagnostic bits are preserved). */
	int32_t gconf = this->readRegister(GCONF);
	gconf &= ~(int32_t)EN_PWM_MODE(1);
	gconf |= (int32_t)I_SCALE_ANALOG(1);
	this->writeRegister(GCONF, (uint32_t)gconf);

	// Configure COOLCONF for stallguard
	this->writeRegister(COOLCONF, SGT(threshold) | SFILT(1) | SEMIN(5) | SEMAX(2) | SEDN(1));

	//int32_t stall_speed = 1048576 / ptr->rpmToVelocity * speed // 1048576 = 2^20. See TSTEP in datasheet p.33
	int32_t stall_speed = 1048576 / ptr->rpmToVelocity * (rpm / 2); //Should be 1048576 = 2^20.
	stall_speed = stall_speed * 1.2;								// // Activate stallGuard sligthly below desired homing velocity (provide 20% tolerance)

	// Set TCOOLTHRS to max speed value (enable stallguard for all speeds)
	this->writeRegister(TCOOLTHRS, stall_speed); // Max value is 20bit = 0xFFFFF
	this->writeRegister(THIGH, 0);

	// Enable automatic stop on stall dectection
	if (stopOnStall)
		this->writeRegister(SW_MODE, SG_STOP(1));
	else
		this->writeRegister(SW_MODE, SG_STOP(0));
}

void TMC5130::disableStallguard(void)
{
	// Reenable stealthchop (read-modify-write, preserve other GCONF bits)
	int32_t gconf = this->readRegister(GCONF);
	gconf |= (int32_t)(EN_PWM_MODE(1) | I_SCALE_ANALOG(1));
	this->writeRegister(GCONF, (uint32_t)gconf);

	// Disable all stallguard configuration
	this->writeRegister(COOLCONF, 0);
	this->writeRegister(TCOOLTHRS, 0);
	this->writeRegister(THIGH, 0);
	this->writeRegister(SW_MODE, 0);
}

int32_t TMC5130::getPosition(void)
{
	return this->readRegister(XACTUAL);
}

void TMC5130::setHome(int32_t initialSteps)
{
	int32_t xActual, xTarget;

	if (this->mode == DRIVER_POSITION)
	{
		xActual = this->getPosition();
		xTarget = this->readRegister(XTARGET);

		xTarget -= xActual;
		this->xTarget = xTarget + initialSteps;
		this->xActual = initialSteps;
		this->writeRegister(XACTUAL, initialSteps);
		this->writeRegister(XTARGET, this->xTarget);
	}
	else
	{
		this->xTarget = initialSteps;
		this->xActual = initialSteps;
		this->writeRegister(XACTUAL, initialSteps);
		this->writeRegister(XTARGET, initialSteps);
	}
}

void TMC5130::setPosition(int32_t position)
{
	this->mode = DRIVER_POSITION;
	this->setRampMode(POSITIONING_MODE);
	this->writeRegister(XTARGET, (uint32_t)position);
	this->xTarget = position;
}

void TMC5130::setDirection(bool direction)
{
	this->mode = DRIVER_VELOCITY;
	uint8_t target = direction ? VELOCITY_MODE_POS : VELOCITY_MODE_NEG;
	if (this->currentRampMode != target)
	{
		this->writeRegister(RAMPMODE, target);
		this->currentRampMode = target;
	}
}

uint16_t TMC5130::getStallValue(void)
{
	// Get the SG_RESULT from DRV_STATUS.
	return this->readRegister(DRV_STATUS) & 0x3FF;
}

void TMC5130::reset(void)
{
	// Reset stallguard
	this->writeRegister(TCOOLTHRS, 0);
	this->writeRegister(THIGH, 0);
	this->writeRegister(COOLCONF, 0);
	this->writeRegister(SW_MODE, 0);
	this->clearStall();

	this->writeRegister(XACTUAL, 0);
	this->writeRegister(XTARGET, 0);

	this->writeRegister(IHOLD_IRUN, 0);
	this->writeRegister(CHOPCONF, 0);
	this->writeRegister(GCONF, 0);
	this->writeRegister(PWMCONF, 0);
	this->writeRegister(TPWMTHRS, 0);

	this->writeRegister(RAMPMODE, 0);
	this->writeRegister(VSTART_REG, 0);
	this->writeRegister(A1_REG, 600);
	this->writeRegister(V1_REG, 0);
	this->writeRegister(AMAX_REG, 0);
	this->writeRegister(VMAX_REG, 0);
	this->writeRegister(DMAX_REG, 0);
	this->writeRegister(D1_REG, 600);
	this->writeRegister(VSTOP_REG, 10);

	// Keep the software caches in sync with the reset register contents.
	// A1/D1 keep the driver's power-on defaults and VSTOP must be >= 10 in
	// positioning mode (TMC5130 datasheet).
	this->VSTART = 0;
	this->A1 = 600;
	this->V1 = 0;
	this->AMAX = 0;
	this->VMAX = 0;
	this->DMAX = 0;
	this->D1 = 600;
	this->VSTOP = 10;
	this->currentRampMode = 0xFF;
	this->currentPwmConf = 0;
}

void TMC5130::enableStealth()
{
	/* Set GCONF and enable stealthChop */
	int32_t gconf = this->readRegister(GCONF);
	gconf |= (int32_t)(EN_PWM_MODE(1) | I_SCALE_ANALOG(1));
	this->writeRegister(GCONF, (uint32_t)gconf);

	this->setShaftDirection(0);

	/* Set PWMCONF for StealthChop */
	uint32_t pwmconf = PWM_AUTOSCALE(1) | PWM_GRAD(1) | PWM_AMPL(128) | PWM_FREQ(0) | FREEWHEEL(2);
	this->writeRegister(PWMCONF, pwmconf);
	this->currentPwmConf = 0xFF;

	/* Specifies the upper velocity (lower time delay) for operation in stealthChop voltage PWM mode */
	this->writeRegister(TPWMTHRS, 5000);
}

void TMC5130::updateCurrent(void)
{
	this->writeRegister(IHOLD_IRUN, IHOLD(this->holdCurrent) | IRUN(this->current) | IHOLDDELAY(this->holdDelay));
}

void TMC5130::setShaftDirection(bool direction)
{
	// Read the register to save the settings
	int32_t value = this->readRegister(GCONF);
	// Update the direction bit
	if (direction == 1)
	{
		value |= (0x01 << 4);
	}
	else
	{
		value &= ~(0x01 << 4);
	}
	this->writeRegister(GCONF, (uint32_t)value);
}

void TMC5130::setRampMode(uint8_t mode)
{
	switch (mode)
	{
	case POSITIONING_MODE:
		// Positioning mode
		this->writeRegister(VSTART_REG, this->VSTART);
		this->writeRegister(A1_REG, this->A1);
		this->writeRegister(V1_REG, this->V1);
		this->writeRegister(AMAX_REG, this->AMAX);
		this->writeRegister(VMAX_REG, this->VMAX);
		this->writeRegister(DMAX_REG, this->DMAX);
		this->writeRegister(D1_REG, this->D1);
		this->writeRegister(VSTOP_REG, this->VSTOP); /* Minimum 10 in POSITIONING_MODE */
		this->writeRegister(RAMPMODE, POSITIONING_MODE); /* RAMPMODE = POSITIONING_MODE */
		this->currentRampMode = POSITIONING_MODE;
		break;

	case VELOCITY_MODE_POS:
		// Velocity mode (only AMAX and VMAX is used)
		this->writeRegister(VSTART_REG, this->VSTART);
		this->writeRegister(A1_REG, 0);
		this->writeRegister(V1_REG, 0);
		this->writeRegister(AMAX_REG, this->AMAX);
		this->writeRegister(VMAX_REG, this->VMAX);
		this->writeRegister(DMAX_REG, 0);
		this->writeRegister(D1_REG, 0);
		this->writeRegister(VSTOP_REG, 0);
		this->writeRegister(RAMPMODE, VELOCITY_MODE_POS); /* RAMPMODE = VELOCITY_MODE_POS */
		this->currentRampMode = VELOCITY_MODE_POS;
		break;
	}
}

void TMC5130::setAcceleration(uint32_t acceleration)
{
	if (acceleration > 0xFFFE)
	{
		acceleration = 0xFFFE;
	}
	if ((uint16_t)acceleration == this->AMAX && this->currentRampMode != 0xFF)
	{
		return;
	}
	this->AMAX = (uint16_t)acceleration;
	this->writeRegister(AMAX_REG, this->AMAX);
}

void TMC5130::setDeceleration(uint32_t deceleration)
{
	if (deceleration > 0xFFFE)
	{
		deceleration = 0xFFFE;
	}
	if ((uint16_t)deceleration == this->DMAX && this->currentRampMode != 0xFF)
	{
		return;
	}
	this->DMAX = (uint16_t)deceleration;
	this->writeRegister(DMAX_REG, this->DMAX);
}

void TMC5130::stop(void)
{
	this->mode = DRIVER_STOP;
	this->setVelocity(0);
}

void TMC5130::setVelocity(uint32_t velocity)
{
	if (velocity > 0x7FFE00)
	{
		velocity = 0x7FFE00;
	}
	if (velocity == this->VMAX && this->currentRampMode != 0xFF)
	{
		return;
	}
	this->VMAX = velocity;
	this->writeRegister(VMAX_REG, this->VMAX);
}

void TMC5130::clearStall(void)
{
	// Reading the RAMP_STAT register clears the stallguard flag, telling the driver to continue.
	this->readRegister(RAMP_STAT);
}

void TMC5130::setCurrent(uint8_t current)
{
	this->current = current;
	this->updateCurrent();
}

void TMC5130::setHoldCurrent(uint8_t current)
{
	this->holdCurrent = current;
	this->updateCurrent();
}

// Serialize SPI access between the control ISR and the main context. Only
// mask interrupts at or below the TIM4 control-loop priority (3); higher
// priority interrupts such as the UART (priority 1) must still be able to
// preempt, otherwise received Modbus/Ethernet bytes can be lost while the
// torque loop is using the SPI bus.
static inline uint32_t tmcSpiCriticalEnter(void)
{
	uint32_t basepri = __get_BASEPRI();
	const uint32_t mask =
		NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 3, 0) << (8U - __NVIC_PRIO_BITS);
	if (basepri < mask || basepri == 0)
	{
		__set_BASEPRI(mask);
	}
	return basepri;
}

static inline void tmcSpiCriticalExit(uint32_t basepri)
{
	__set_BASEPRI(basepri);
}

int32_t TMC5130::writeRegister(uint8_t address, uint32_t datagram)
{
	// Serialize SPI access between the control ISR and the main context.
	uint32_t basepri = tmcSpiCriticalEnter();

	semaphore.getLock();
	// SPI2 is configured once for TMC5130 mode 3 (CPOL=1, CPHA=1) in init().

	// Add the value of WRITE_ACCESS to enable register write
	address += 0x80;

	this->spiHandle.csReset();

	this->status = this->spiHandle.transmit8BitData(address);

	this->spiHandle.transmit8BitData((datagram >> 24) & 0xff);
	this->spiHandle.transmit8BitData((datagram >> 16) & 0xff);
	this->spiHandle.transmit8BitData((datagram >> 8) & 0xff);
	this->spiHandle.transmit8BitData((datagram)&0xff);

	this->spiHandle.csSet();
	this->lastSpiOk = (this->spiHandle.getTransmissionStatus() == SPI_TRANSMISSION_SUCCESS);

	semaphore.releaseLock();

	tmcSpiCriticalExit(basepri);

	return 0;
}

int32_t TMC5130::readRegister(uint8_t address)
{
	// Serialize SPI access between the control ISR and the main context.
	uint32_t basepri = tmcSpiCriticalEnter();

	semaphore.getLock();

	// Request a reading on address
	this->spiHandle.csReset(); //Set CS low
	this->status = this->spiHandle.transmit8BitData(address);
	this->spiHandle.transmit8BitData(0x00);
	this->spiHandle.transmit8BitData(0x00);
	this->spiHandle.transmit8BitData(0x00);
	this->spiHandle.transmit8BitData(0x00);
	this->spiHandle.csSet();//Set cs pin high

	// Read the actual value on second request
	int32_t value = 0;
	delayMicroseconds(1);		//CSN high time tCSH > 2 tCLK + 10 ns
	this->spiHandle.csReset();//Set CS low
	this->status = this->spiHandle.transmit8BitData(address);
	value |= this->spiHandle.transmit8BitData(0x00);
	value <<= 8;
	value |= this->spiHandle.transmit8BitData(0x00);
	value <<= 8;
	value |= this->spiHandle.transmit8BitData(0x00);
	value <<= 8;
	value |= this->spiHandle.transmit8BitData(0x00);
	this->spiHandle.csSet(); //Set cs pin high

	this->lastReadValue = (uint32_t)value;
	this->lastSpiOk = (this->spiHandle.getTransmissionStatus() == SPI_TRANSMISSION_SUCCESS);

	semaphore.releaseLock();

	tmcSpiCriticalExit(basepri);

	return value;
}

void TMC5130::setIRUN(uint8_t irun)
{
	if (irun > 31)
		irun = 31;

	this->writeRegister(IHOLD_IRUN, IRUN(irun) | IHOLD(irun) | IHOLDDELAY(0));
	this->current = irun;
	this->holdCurrent = irun;
}

void TMC5130::setTPOWERDOWN(uint8_t value)
{
	this->writeRegister(TPOWERDOWN, value);
}

uint16_t TMC5130::readMSCNT(void)
{
	return (uint16_t)(this->readRegister(MSCNT) & 0x3FF);
}

int32_t TMC5130::readMSCURACT(void)
{
	return this->readRegister(MSCURACT);
}

int16_t TMC5130::getMSCURACT_A(void)
{
	int16_t v = (int16_t)(this->readRegister(MSCURACT) & 0x1FF);
	if (v & 0x100)
		v -= 0x200;
	return v;
}

int16_t TMC5130::getMSCURACT_B(void)
{
	int16_t v = (int16_t)((this->readRegister(MSCURACT) >> 16) & 0x1FF);
	if (v & 0x100)
		v -= 0x200;
	return v;
}

void TMC5130::setPositionCounter(int32_t value)
{
	this->writeRegister(XACTUAL, (uint32_t)value);
	this->xActual = value;
}

void TMC5130::enableDriver(bool enable)
{
	if (enable)
		this->enablePin.reset(); // active low
	else
		this->enablePin.set();
}

void TMC5130::configureDirect(uint8_t irun)
{
	if (irun > 31)
		irun = 31;
	if (irun < 1)
		irun = 1;

	// Disable outputs before changing the driver mode.
	this->enableDriver(false);

	// SPI_MODE high keeps register access; SD_MODE is unused in direct mode.
	this->sdPin.set();
	this->spiPin.set();

	// SpreadCycle, direct mode, internal current scaling reference as on the board.
	int8_t mres = microstepsToMres(this->microSteps);
	if (mres < 0)
		mres = 0;
	this->writeRegister(GCONF, EN_PWM_MODE(0) | I_SCALE_ANALOG(1) | (1UL << 16));
	this->writeRegister(CHOPCONF,
						MRES((uint32_t)mres) | INTPOL(0) | DEDGE(0) |
						TBL(2) | TOFF(5) | HSTRT_TFD(4) | HEND(0));
	this->writeRegister(COOLCONF, 0);
	this->writeRegister(TCOOLTHRS, 0);
	this->writeRegister(THIGH, 0);
	this->writeRegister(SW_MODE, 0);
	this->writeRegister(TPOWERDOWN, 0);
	this->writeRegister(XTARGET, 0);
	this->setDirectCurrentLimit(irun);
	this->currentRampMode = 0xFF;
}

void TMC5130::setDirectCurrentLimit(uint8_t irun)
{
	if (irun > 31)
		irun = 31;
	if (irun < 1)
		irun = 1;
	this->writeRegister(IHOLD_IRUN, IRUN(irun) | IHOLD(irun) | IHOLDDELAY(0));
	this->current = irun;
	this->holdCurrent = irun;
}

void TMC5130::setDirectCurrents(int16_t currentA, int16_t currentB)
{
	if (currentA > 255)
		currentA = 255;
	else if (currentA < -255)
		currentA = -255;
	if (currentB > 255)
		currentB = 255;
	else if (currentB < -255)
		currentB = -255;

	uint32_t ua = ((uint32_t)(int32_t)currentA) & 0x1FFUL;
	uint32_t ub = ((uint32_t)(int32_t)currentB) & 0x1FFUL;
	this->writeRegister(XTARGET, ua | (ub << 16));
}
