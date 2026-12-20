#include "../UstepperS32.h"
#include "EncoderCalibration.h"
extern UstepperS32 *ptr;

// TLE5012B CRC-8 (polynomial x^8+x^4+x^3+x^2+1 = 0x1D, seed 0xFF, inverted remainder)
// computed over the command word followed by the data word(s).
static uint8_t tle5012bCrc8(const uint8_t *message, uint8_t length)
{
	uint8_t crc = 0xFF;
	for (uint8_t byteIdx = 0; byteIdx < length; byteIdx++)
	{
		crc ^= message[byteIdx];
		for (uint8_t bitIdx = 0; bitIdx < 8; bitIdx++)
		{
			if (crc & 0x80)
				crc = (uint8_t)((crc << 1) ^ 0x1D);
			else
				crc = (uint8_t)(crc << 1);
		}
	}
	return (uint8_t)(~crc);
}

// Safety word: STAT[15..12] must all be 1 (no reset, no system error,
// no interface access error, angle value valid) and RESP[11..8] must be the
// one-cold response of sensor 0 (1110b).
static bool tle5012bSafetyOk(uint16_t safety)
{
	return ((safety & 0xF000u) == 0xF000u) && (((safety >> 8) & 0x0Fu) == 0x0Eu);
}

TLE5012B::TLE5012B() : spiHandle(
						   csActivePolarity_t(activeLow),
						   ENCODERMOSI,
						   ENCODERMISO,
						   ENCODERSCK,
						   ENCODERCS,
						   SPI3),
					   velocityEstimator(MAINTIMERINTERRUPTPERIOD),
					   semaphore()
{
}

void TLE5012B::init()
{
	spiHandle.init();

	// Read MOD_2 (configuration access requires lock = 1010b) with Safety Word
	// validation. Do not blindly overwrite it: a read-modify-write keeps the
	// derivate-specific ANG_RANGE, PREDICT and AUTOCAL settings.
	uint16_t mod2 = 0;
	uint16_t safety = 0;
	if (!readWord(0x08, 0x0A, mod2, safety, false))
	{
		mod2 = 0x0801; // TLE5012B default: 360 deg range, CCW, autocal on
	}

#if ENCODER_INVERT_DIRECTION
	// Change ANG_DIR following the TLE5012B user manual Table 4-1:
	// 1) disable autocalibration and change direction (0x0808 style value)
	// 2) wait at least 3 t_update
	// 3) re-enable the original autocalibration setting with the new direction
	// 4) wait again, then read STAT to clear the S_FUSE flag
	{
		uint16_t step1 = (uint16_t)((mod2 & ~0x000Fu) | 0x0008u);
		uint16_t step2 = (uint16_t)((mod2 & ~0x000Fu) | 0x0008u | (mod2 & 0x0003u));
		writeConfig(0x08, 0x0A, step1, safety);
		delayMicroseconds(200);
		writeConfig(0x08, 0x0A, step2, safety);
		delayMicroseconds(200);
	}
#endif

	// Reading STAT (address 0x00) clears latched status flags. The Safety Word
	// of the STAT read itself still carries the old status, so only the CRC
	// is checked here.
	uint16_t statValue = 0;
	readWord(0x00, 0x00, statValue, safety, false);

	// S_FUSE (STAT bit 3) reports a configuration-register CRC error. This
	// flag is latched by older firmware which wrote MOD_2 without updating
	// CRC_PAR. Clear it by disabling the fuse CRC check (ACSTAT.AS_FUSE = 0,
	// documented in the TLE5012B user manual) and read STAT again. Without
	// this the Safety Word would stay in system-error state permanently.
	if (statValue & 0x0008u)
	{
		uint16_t acstat = 0;
		if (readWord(0x01, 0x00, acstat, safety, false))
		{
			acstat &= (uint16_t)~0x0008u;
			writeConfig(0x01, 0x00, acstat, safety);
			delayMicroseconds(200);
		}
		readWord(0x00, 0x00, statValue, safety, false);
	}

	// Initial sampling to establish the home offset.
	this->sample();
	this->encoderOffset = this->angle;
	this->angle = 0;
	this->angleMoved = 0;
	this->velocityEstimator.reset(0.0f);
	this->sample();
	this->velocityEstimator.reset((float)this->angleMoved);
}

void TLE5012B::sendCommand(uint16_t rw, uint16_t lock, uint16_t upd, uint16_t addr, uint16_t nd)
{
	uint16_t cmd = ((rw << 15) | (lock << 11) | (upd << 10) | (addr << 4) | nd);

	spiHandle.transmit16BitData(cmd);
}

bool TLE5012B::readWord(uint8_t addr, uint8_t lock, uint16_t &data, uint16_t &safety, bool requireSafety)
{
	uint16_t cmd = (uint16_t)((1u << 15) | ((lock & 0x0Fu) << 11) | ((addr & 0x3Fu) << 4) | 0x01u);

	spiHandle.csReset();
	spiHandle.transmit16BitData(cmd);
	spiHandle.releaseMosi();
	data = spiHandle.transmit16BitData(0x0000);
	safety = spiHandle.transmit16BitData(0x0000);
	spiHandle.csSet();
	spiHandle.engageMosi();

	if (spiHandle.getTransmissionStatus() != SPI_TRANSMISSION_SUCCESS)
		return false;

	uint8_t msg[4] = {
		(uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF),
		(uint8_t)(data >> 8), (uint8_t)(data & 0xFF)
	};
	if (tle5012bCrc8(msg, 4) != (uint8_t)(safety & 0xFF))
		return false;
	if (requireSafety && !tle5012bSafetyOk(safety))
		return false;

	this->lastStatus = (uint8_t)(safety >> 8);
	return true;
}

bool TLE5012B::writeConfig(uint8_t addr, uint8_t lock, uint16_t value, uint16_t &safetyOut)
{
	uint16_t cmd = (uint16_t)((0u << 15) | ((lock & 0x0Fu) << 11) | ((addr & 0x3Fu) << 4) | 0x01u);

	spiHandle.csReset();
	spiHandle.transmit16BitData(cmd);
	spiHandle.transmit16BitData(value);
	spiHandle.releaseMosi();
	uint16_t safety = spiHandle.transmit16BitData(0x0000);
	spiHandle.csSet();
	spiHandle.engageMosi();
	safetyOut = safety;

	if (spiHandle.getTransmissionStatus() != SPI_TRANSMISSION_SUCCESS)
		return false;

	uint8_t msg[4] = {
		(uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF),
		(uint8_t)(value >> 8), (uint8_t)(value & 0xFF)
	};
	if (tle5012bCrc8(msg, 4) != (uint8_t)(safety & 0xFF))
		return false;
	return tle5012bSafetyOk(safety);
}

bool TLE5012B::readAngleChecked(uint16_t &rawOut)
{
	uint16_t data = 0;
	uint16_t safety = 0;
	if (!readWord(0x02, 0x00, data, safety))
	{
		this->lastAngleValid = false;
		rawOut = 0;
		return false;
	}
	rawOut = (uint16_t)(data & 0x7FFFu);
	this->lastAngleValid = true;
	return true;
}

uint16_t TLE5012B::readAngle()
{
	uint16_t raw = 0;
	if (!readAngleChecked(raw))
		return 0;
	return raw;
}

int16_t TLE5012B::readSpeed()
{
	uint16_t data = 0;
	uint16_t safety = 0;
	if (!readWord(0x03, 0x00, data, safety))
		return 0;
	int16_t speedValue = (int16_t)(data & 0x7FFFu);
	if (speedValue & 0x4000)
		speedValue -= 0x8000;
	return speedValue;
}

bool TLE5012B::sample()
{
	int16_t deltaAngle;
	uint16_t newAngle;

	if (!semaphore.getLock())
	{
		return false;
	}

	if (!readAngleChecked(newAngle))
	{
		semaphore.releaseLock();
		return false;
	}

	// Apply encoder linearization (if a valid table is attached) to the raw angle
	if (this->calibration != nullptr && this->calibration->isReady())
	{
		newAngle = (uint16_t)this->calibration->linearize(newAngle);
	}

	newAngle -= this->encoderOffset;

	if (newAngle > 0x7FFF)
	{
		newAngle -= 0x8000;
	}

	deltaAngle = (int16_t)this->angle - (int16_t)newAngle;

	if (deltaAngle < -0x4000)
	{
		deltaAngle += 0x8000;
	}
	else if (deltaAngle > 0x4000)
	{
		deltaAngle -= 0x8000;
	}

	if(encoderStallDetectEnable)
	{
		// Both speeds in microsteps/s. driver.getVelocity() returns VACTUAL in
		// units of 2^24/fCLK microsteps/s, so multiply by fCLK/2^24.
		float driverSpeed = (float)ptr->driver.getVelocity() * ((float)DRIVERCLOCKFREQ / 16777216.0f);
		float encoderSpeed = this->getSpeed(ptr->microSteps);
		float sensitivity = this->encoderStallDetectSensitivity;
		if (sensitivity > 0.0f)
			sensitivity = 0.0f;
		if (sensitivity < -1.0f)
			sensitivity = -1.0f;

		bool mismatch = false;
		if (startDelay > 500)
		{
			float absDriver = fabsf(driverSpeed);
			float tolerance = absDriver * fabsf(sensitivity);
			mismatch = (absDriver > 1.0f) && (fabsf(encoderSpeed - driverSpeed) > tolerance);
		}
		if (mismatch)
		{
			errorCnt++;
		}
		else
		{
			errorCnt = 0;
		}
		this->encoderStallDetect = (errorCnt > 3);
		startDelay++;
		if (startDelay > 501)
		{
			startDelay = 501;
		}
	}
	
	this->angleMoved += deltaAngle;
	this->angle = newAngle;
	this->velocityEstimator.runIteration(this->angleMoved);
	
	semaphore.releaseLock();
	return true;
}

float TLE5012B::getAngle()
{
	return CONVERTENCODERRAWTOANGLE(this->angle);
}

void TLE5012B::setAngleMoved(float degrees)
{
	if (degrees != degrees)
		degrees = 0.0f;
	this->angleMoved = (int32_t)lroundf(degrees * (32768.0f / 360.0f));
	this->velocityEstimator.reset((float)this->angleMoved);
}

void TLE5012B::setHome(float initialAngle)
{
	uint8_t wasRunning = mainTimerIsRunning();
	mainTimerPause();
	ptr->driver.getVelocity();
	this->encoderOffset = 0;
	this->sample();
	this->encoderOffset = this->angle;
	//#TODO: Remember to reset driver position 
	this->angle = 0;
	this->angleMoved = CONVERTENCODERANGLETORAW(initialAngle);
	this->velocityEstimator.reset((float)this->angleMoved);
	mainTimerSetRunning(wasRunning);
}

uint16_t TLE5012B::getAngleRaw()
{
	return this->angle;
}

float TLE5012B::getAngleMoved(bool filtered)
{
	// "filtered" is kept for API compatibility; the velocity is filtered by
	// VelocityEstimator, the position is the exact accumulated encoder angle.
	(void)filtered;
	return CONVERTENCODERRAWTOANGLE(this->angleMoved);
}

int32_t TLE5012B::getAngleMovedRaw(bool filtered)
{
	(void)filtered;
	return this->angleMoved;
}

float TLE5012B::getSpeed(uint32_t stepSize)
{
	uint16_t fullSteps = (ptr != nullptr) ? ptr->fullSteps : 200;
	return ENCODERRAWTOSTEPS((float)stepSize, fullSteps) * this->velocityEstimator.getVelocityEstimation();
}

float TLE5012B::getRPM(){
	float rpm = this->velocityEstimator.getVelocityEstimation() * ENCODERRAWTOREVOLUTIONS;
	return rpm;
}

uint8_t TLE5012B::getStatus(void)
{
	return this->lastStatus;
}

bool TLE5012B::detectMagnet(void)
{
	return this->lastAngleValid && ((this->lastStatus & 0xF0u) == 0xF0u);
}

uint16_t TLE5012B::readAngleAbsolute(void)
{
	uint16_t raw = 0;
	if (!readAngleChecked(raw))
		return 0;
	return raw;
}

void TLE5012B::setCalibration(EncoderCalibration *cal)
{
	this->calibration = cal;
}
