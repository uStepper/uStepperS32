/**
 * uStepper S32 - Modbus RTU slave
 *
 * Enables Modbus RTU with slave ID 1 at 500000 baud (same as the
 * uStepper WiFi Shield ESPHome example) and services requests in loop().
 * Use with a Modbus master, the uStepper WiFi Shield ESPHome integration or
 * the ModbusMasterBounce example.
 *
 * The USB CDC Serial port is initialised for the touchless HID bootloader
 * upload; Modbus runs on Serial2 (D4/D5, PA2/PA3).
 *
 * Documentation:
 *   docs/ModbusUtilitiesDocumentation.md
 */

#include <UstepperS32.h>

UstepperS32 stepper;

void setup() {
    Serial.begin(115200); // USB CDC, needed for automatic HID upload

    stepper.setup();
    stepper.checkOrientation(30.0);

    // Enable Modbus with slave ID 1 and baud rate 500000.
    // The baud rate must match the Modbus master (ESPHome WiFi Shield: 500000).
    stepper.modbus.modbusEnable(&stepper, 1, 500000);
}

void loop() {
    // Handle all Modbus-related tasks
    stepper.modbus.handleModbus(&stepper);
}
