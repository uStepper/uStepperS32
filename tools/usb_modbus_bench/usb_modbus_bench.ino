/**
 * Bench-only variant of ModbusSlaveCompliantPosition.
 *
 * Exposes the same Modbus RTU slave profile on the STM32 USB CDC port (COM4)
 * at 115200 baud instead of Serial2. This lets the register map, live target
 * stream, trajectory buffer and local inputs be exercised on a bench unit
 * without the WiFi shield's UART link. Not a production sketch.
 */
#include <UstepperS32.h>

#define FULL_STEPS_PER_REV 200
#define RATED_TORQUE_NM 0.42f
#define RATED_CURRENT_A 1.7f
#define MAX_TORQUE_PCT 20.0f
#define YIELD_BAND_DEG 2.0f
#define RESPONSE_LEVEL 2
#define DEFAULT_SPEED_RPM 500.0f
#define DEFAULT_ACCEL_REVS2 100.0f
#define MODBUS_SLAVE_ID 1
#define MODBUS_BAUD 115200

UstepperS32 stepper;

void setup() {
    Serial.begin(MODBUS_BAUD); // USB CDC is the Modbus port in this bench sketch
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < 2000) delay(1);

    stepper.setup(TORQUE, FULL_STEPS_PER_REV);
    if (stepper.isTorqueReady()) {
        stepper.setMotorParameters(RATED_TORQUE_NM, RATED_CURRENT_A, FULL_STEPS_PER_REV);
        stepper.setTorqueLimit(100.0f);
        stepper.setComplianceTorque(MAX_TORQUE_PCT);
        stepper.setTorqueYieldBand(YIELD_BAND_DEG);
        stepper.setResponse(RESPONSE_LEVEL);
        stepper.setHoldBandSpeed(5.0f, 10.0f);
        stepper.setMaxVelocity(DEFAULT_SPEED_RPM * (float)FULL_STEPS_PER_REV / 60.0f);
        stepper.setMaxAcceleration(DEFAULT_ACCEL_REVS2 * (float)FULL_STEPS_PER_REV);
        stepper.setMaxDeceleration(DEFAULT_ACCEL_REVS2 * (float)FULL_STEPS_PER_REV);
        stepper.zeroPosition();
        stepper.setPosition(0.0f);
        // Match the production sketch: boot de-energised in freewheel; the
        // bench master must explicitly enable torque outputs.
        stepper.freewheelTorque();
    }

    stepper.modbus.modbusEnable(&stepper, MODBUS_SLAVE_ID, MODBUS_BAUD, &Serial);
}

void loop() {
    stepper.modbus.handleModbus(&stepper);
}
