/**
 * uStepper S32 - Modbus master bounce
 *
 * Drives a uStepper S32 over Modbus RTU as a master: sends relative angle
 * commands and prints encoder feedback. Shows the register writes and reads
 * needed for a Modbus-based automation integration.
 *
 * Requires:
 *   - ModbusMaster by Doc Walker
 *     https://github.com/4-20ma/ModbusMaster
 *   - RS485 transceiver (for example MAX485)
 *
 * Documentation:
 *   https://github.com/uStepper/uStepperS32/blob/modbusfeature/docs/ModbusUtilitiesDocumentation.md
 *
 * Version: 2.3.0
 * Author:  Mogens Groth Nicolaisen
 *
 * (C) 2025 uStepper ApS - www.ustepper.com - administration@ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International. Provided without warranty; use at your own risk. uStepper
 * ApS and the author are not liable for any damage caused by this code.
 */

#include <ModbusMaster.h>

// Modbus slave ID
#define SLAVE_ID 1

// Register addresses from the Modbus register map
#define REG_MOVE_ANGLE      14  // Relative angle move (FP32)
#define REG_ANGLE_MOVED      0  // Encoder angle moved (FP32)
#define REG_MOTOR_STATE      6  // Motor state (U_WORD)
#define REG_BRAKE_MODE      16  // Brake mode (U_WORD)
#define REG_RUN_CURRENT     24  // Run current % (U_WORD)
#define REG_MAX_ACCEL       18  // Max acceleration (FP32)
#define REG_MAX_VELOCITY    20  // Max velocity (FP32)
#define REG_MODE            17  // Motion mode (U_WORD)

ModbusMaster modbus;
float targetAngle = 360.0;
bool isMoving = false;
unsigned long lastStatusCheck = 0;
const unsigned long STATUS_CHECK_INTERVAL = 20;  // Check motor state every 20ms

// Helper to write a float to two consecutive Modbus registers
uint8_t writeFloat(uint16_t startReg, float value) {
  union { float f; uint16_t u16[2]; } data;
  data.f = value;
  modbus.setTransmitBuffer(0, data.u16[0]); // Low word
  modbus.setTransmitBuffer(1, data.u16[1]); // High word
  uint8_t RESULT = modbus.writeMultipleRegisters(startReg, 2);
  return RESULT;
}

// Helper to read a float from two consecutive Modbus registers
float readFloat(uint16_t startReg) {
  if (modbus.readHoldingRegisters(startReg, 2) == modbus.ku8MBSuccess) {
    union { float f; uint16_t u16[2]; } data;
    data.u16[0] = modbus.getResponseBuffer(0);
    data.u16[1] = modbus.getResponseBuffer(1);
    return data.f;
  }
  return NAN;
}

void setup() {
  Serial.begin(115200); // USB debug
  Serial2.begin(500000); // RS485 UART (must match the slave example, 500000)

  modbus.begin(SLAVE_ID, Serial2);
  delay(1000); // Let everything settle

  // --- Motor Configuration ---
  modbus.writeSingleRegister(REG_BRAKE_MODE, 1);    // Cool brake (0 Freewheel, 1 Cool brake, 2 Hard brake, 3 Compliant stop)
  delay(20);
  modbus.writeSingleRegister(REG_RUN_CURRENT, 20);  // Run current 20%
  delay(20);
  modbus.writeSingleRegister(REG_MODE, 3);          // Relative angle mode
  delay(20);

  writeFloat(REG_MAX_ACCEL, 200.0);    // Acceleration in revolutions/s^2
  writeFloat(REG_MAX_VELOCITY, 120.0);  // Velocity in RPM
  
  Serial.println("Master initialized - starting bounce sequence");
}

void loop() {
  unsigned long now = millis();
  
  // Check motor state at controlled intervals
  if (now - lastStatusCheck >= STATUS_CHECK_INTERVAL) {
    lastStatusCheck = now;
    
    if (modbus.readHoldingRegisters(REG_MOTOR_STATE, 1) == modbus.ku8MBSuccess) {
      uint16_t state = modbus.getResponseBuffer(0);
      
      if (state == 0 && isMoving) {
        // Motor just stopped - read final angle
        isMoving = false;
        float moved = readFloat(REG_ANGLE_MOVED);
        if (!isnan(moved)) {
          Serial.print("Movement completed - Angle: ");
          Serial.print(moved, 2);
          Serial.println("°");
        }
      }
      
      else if (state == 0 && !isMoving) {
        // Motor is idle - send next command
        Serial.print("Sending move command: ");
        Serial.print(targetAngle);
        Serial.println("°");
        
        if (writeFloat(REG_MOVE_ANGLE, targetAngle) == modbus.ku8MBSuccess) {
          isMoving = true;
          targetAngle = -targetAngle; // Alternate direction
        } else {
          Serial.println("ERROR: Failed to write move angle");
        }
      }
    }
  }
  
  // Minimal delay - let slave process
  delay(5);
}