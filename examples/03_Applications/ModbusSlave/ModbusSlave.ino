/**
 * uStepper S32 - Modbus RTU slave
 *
 * Enables Modbus RTU with slave ID 1 at 500000 baud and services requests in
 * loop(). Use with a Modbus master or the modbusMasterBounce example.
 *
 * Documentation:
 *   https://github.com/uStepper/uStepperS32/blob/modbusfeature/docs/ModbusUtilitiesDocumentation.md
 */

#include <UstepperS32.h>

UstepperS32 stepper;

void setup() {
    stepper.setup();
    stepper.checkOrientation(30.0);

    // Enable Modbus with slave ID 1 and baud rate 500000
    stepper.modbus.modbusEnable(&stepper, 1, 500000);
}

void loop() {
    // Handle all Modbus-related tasks
    stepper.modbus.handleModbus(&stepper);
}