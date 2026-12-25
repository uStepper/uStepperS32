/**
 * uStepper S32 - Modbus RTU slave with compliant position (TORQUE mode)
 *
 * Runs the encoder-based direct-current torque controller and exposes the
 * compliant-position profile over Modbus RTU: position target in registers
 * 8/9 (Motion mode 0 = Absolute Angle; Loop mode 2 = Compliant), direct torque
 * in registers 47/48 (Loop mode 3 = Direct torque, legacy Operation Mode 4
 * alias also accepted), torque/compliance/yield-band/gain configuration in
 * registers 30..51, telemetry in registers 52..69, and the extended profile 2
 * in registers 70..127 (live stream, trajectory, inputs and homing).
 *
 * Works with the uStepper S32 WiFi Shield unified firmware (browser GUI,
 * Home Assistant integration and RS485 gateway) and any Modbus master.
 *
 * This sketch boots in TORQUE mode (electrical-angle calibration), so the
 * Modbus loop mode register (22) can switch at runtime between Open loop,
 * Closed loop, Compliant and Direct torque. Motion mode register 17 selects
 * Absolute Angle, Speed or Relative Angle. Brake mode register 16 selects
 * Freewheel, Cool brake, Hard brake or Compliant stop. Homing registers
 * 80..87 provide non-blocking StallGuard homing.
 *
 * The sketch boots freewheeled with response preset 2 (Gentle) and 20 %
 * compliance torque; select Compliant or Direct torque to enable torque
 * outputs.
 *
 * IMPORTANT: the motor must be free and stationary during reset so the
 * electrical-angle calibration at boot can complete. If calibration fails the
 * sketch keeps servicing Modbus so the fault is visible in the telemetry
 * (status register 66 bit0 = 0, calibration fault register 69 = reason); in
 * that case only Open loop and Closed loop are available.
 *
 * Serial2 (D4/D5, PA2/PA3) is used for Modbus; USB CDC Serial is only used for
 * status messages and the touchless HID bootloader upload.
 *
 * Documentation:
 *   docs/ModbusUtilitiesDocumentation.md, docs/TorqueControlDocumentation.md
 */

#include <UstepperS32.h>

#define FULL_STEPS_PER_REV 200
#define RATED_TORQUE_NM    0.42f
#define RATED_CURRENT_A    1.7f
#define MAX_TORQUE_PCT     20.0f   // soft default; tunable over Modbus
#define YIELD_BAND_DEG     2.0f
#define RESPONSE_LEVEL     2       // 1 soft .. 5 stiff; gentle default avoids ringing
#define DEFAULT_SPEED_RPM  500.0f  // default max velocity / speed command
#define DEFAULT_ACCEL_REVS2 100.0f // default max acceleration (rev/s^2)
#define MODBUS_SLAVE_ID    1
#define MODBUS_BAUD        500000  // must match the Modbus master (WiFi Shield: 500000)

UstepperS32 stepper;

void setup() {
    Serial.begin(115200); // USB CDC, needed for automatic HID upload
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < 2000) {
        delay(1);
    }

    stepper.setup(TORQUE, FULL_STEPS_PER_REV);
    if (!stepper.isTorqueReady()) {
        Serial.print(F("TORQUE calibration failed, reason="));
        Serial.println(stepper.getElectricalCalibrationFault());
    } else {
        stepper.setMotorParameters(RATED_TORQUE_NM, RATED_CURRENT_A, FULL_STEPS_PER_REV);
        stepper.setTorqueLimit(100.0f);
        stepper.setComplianceTorque(MAX_TORQUE_PCT);
        stepper.setTorqueYieldBand(YIELD_BAND_DEG);
        stepper.setResponse(RESPONSE_LEVEL);
        stepper.setHoldBandSpeed(5.0f, 10.0f);
        // API arguments are fullsteps/s and fullsteps/s^2; defaults 500 RPM / 100 rev/s^2.
        stepper.setMaxVelocity(DEFAULT_SPEED_RPM * (float)FULL_STEPS_PER_REV / 60.0f);
        stepper.setMaxAcceleration(DEFAULT_ACCEL_REVS2 * (float)FULL_STEPS_PER_REV);
        stepper.setMaxDeceleration(DEFAULT_ACCEL_REVS2 * (float)FULL_STEPS_PER_REV);
        stepper.zeroPosition();
        stepper.setPosition(0.0f);
        // Boot de-energised: a compliant hold is only enabled when the host
        // explicitly selects Compliant or Direct torque. This avoids an unexpected hold at
        // power-up and lets the operator place the shaft first.
        stepper.freewheelTorque();
        Serial.println(F("Compliant position Modbus slave ready (freewheel)"));
    }

    // Enable Modbus with slave ID 1 and baud rate 500000.
    // The baud rate must match the WiFi Shield (500000).
    stepper.modbus.modbusEnable(&stepper, MODBUS_SLAVE_ID, MODBUS_BAUD);
}

void loop() {
    // Handle all Modbus-related tasks
    stepper.modbus.handleModbus(&stepper);
}
