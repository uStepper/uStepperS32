#ifndef __TLE5012B_H_
#define __TLE5012B_H_

#include "../HAL/gpio.h"
#include "../HAL/spi.h"
#include "../HAL/timer.h"
#include "utils/velocityEstimator.h"
#include "utils/semaphore.h"
#include "../callbacks.h"

class EncoderCalibration; // Forward declaration

class TLE5012B;

#define ANGLETOENCODERRAW 32768.0 / 360.0 /**< Constant to convert angle to raw encoder data */
#define CONVERTENCODERRAWTOANGLE(x) ((360.0 / 32768.0) * (float)x)
#define CONVERTENCODERANGLETORAW(x) ((uint16_t)(x * (32768.0 / 360.0)))
#define ENCODERRAWTOSTEP(x) (x*200.0) * (1.0/32768.0)		/**< Legacy: assumes 200 full steps */
#define ENCODERRAWTOSTEPS(x, fullSteps) ((float)(x) * (float)(fullSteps) * (1.0/32768.0))	/**< Raw encoder counts to microsteps */
#define ENCODERRAWTOREVOLUTIONS 60.0 * (1.0 / 32768.0) /**< Constant to convert raw encoder data to revolutions */
#define ANGULARUPDATESPEED 42.7		//microseconds

/**
 * Set to 1 to invert the TLE5012B angle direction (ANG_DIR bit 3 of MOD_2).
 * The datasheet procedure (Table 4-1) of disabling autocalibration with a
 * CRC-valid write, waiting, writing the new configuration and re-reading
 * STAT is implemented in TLE5012B::init(). Default 0 keeps the sensor's
 * native (counter-clockwise) direction.
 */
#ifndef ENCODER_INVERT_DIRECTION
#define ENCODER_INVERT_DIRECTION 0
#endif


class TLE5012B
{
  public:
	TLE5012B();
	void init();
	float getAngle();
	void setHome(float initialAngle = 0);
	/** Set the accumulated angle-moved coordinate (degrees) without changing
	 *  the raw absolute angle / encoder offset. Used to keep open/closed-loop
	 *  angle coordinates aligned when leaving torque mode. */
	void setAngleMoved(float degrees);
	uint16_t getAngleRaw();
	/** Absolute 15-bit sensor angle (0..32767) in the current linearization coordinate. */
	uint16_t getAbsoluteAngleRaw(void) const { return (uint16_t)((this->angle + this->encoderOffset) & 0x7FFF); }
	float getAngleMoved(bool filtered = true);
	int32_t getAngleMovedRaw(bool filtered = true);
	float getSpeed(uint32_t stepSize = 256);
	float getRPM();
	/** Last STAT status byte (from the Safety Word) of a validated read. */
	uint8_t getStatus(void);
	/** True when the last angle read reported a valid magnet/angle. */
	bool detectMagnet(void);

	/**
	 * @brief Read the absolute raw encoder angle over SPI (no offset, no linearization).
	 *        Validates the TLE5012B Safety Word (STAT + CRC-8). Check
	 *        wasLastAngleValid() to see whether the returned value is trustworthy.
	 */
	uint16_t readAngleAbsolute(void);

	/** True when the most recent angle read passed the Safety Word/CRC check. */
	bool wasLastAngleValid(void) const { return lastAngleValid; }

	/**
	 * @brief Attach an encoder linearization table (may be nullptr).
	 */
	void setCalibration(EncoderCalibration *cal);

	/** Encoder stalldetect enable - enabled when set to 1 **/
	volatile  bool encoderStallDetectEnable = 0;
	/** Encoder stalldetect return value - stall = 1 **/
	volatile  bool encoderStallDetect;
	/** Encoder stalldetect sensitivity - fraction of speed mismatch tolerated, range -1..0. Lower (more negative) is less sensitive, higher is more sensitive. **/
	volatile  float encoderStallDetectSensitivity = -0.5;	
	
  private:
	Spi spiHandle;
	uint16_t angle;
	int16_t speed;
	volatile int32_t angleMoved;
	int32_t userAngleOffset = 0;
	/** Angle of the shaft at the reference position. */
	volatile uint16_t encoderOffset;
	void sendCommand(uint16_t rw, uint16_t lock, uint16_t upd, uint16_t addr, uint16_t nd);
	bool sample();
	/** Read one register with Safety Word (ND=1) and validate CRC/STAT.
	 *  requireSafety=false checks only the CRC (used for STAT/config reads
	 *  where the Safety Word still carries the previous status). */
	bool readWord(uint8_t addr, uint8_t lock, uint16_t &data, uint16_t &safety, bool requireSafety = true);
	/** Write one configuration register and validate the returned Safety Word. */
	bool writeConfig(uint8_t addr, uint8_t lock, uint16_t value, uint16_t &safetyOut);
	bool readAngleChecked(uint16_t &rawOut);
	uint16_t readAngle();
	int16_t readSpeed();
	/** Last STAT byte (safety word bits 15..8). */
	uint8_t lastStatus = 0;
	volatile bool lastAngleValid = false;
	VelocityEstimator velocityEstimator;
	Semaphore semaphore;
	EncoderCalibration *calibration = nullptr;
	friend class UstepperS32;
	friend void mainTimerCallback();
	friend class TorqueController;
	/** Encoder stall detect counter - Delay start of the stalldetect to let the encoder velocity filter initialize properly */
	volatile uint16_t startDelay = 0;
	/** Encoder stall detect counter - Counter for number of consecutive samples that must show a stall */
	volatile uint16_t errorCnt = 0;	
};

#endif
