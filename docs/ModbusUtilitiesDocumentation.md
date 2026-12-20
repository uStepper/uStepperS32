# Modbus Register Description for uStepper S32

## Connection

On uStepper S32 the Modbus interface is predefined to Serial2 (pins D4/D5, PA2/PA3,
3.3 V TTL). An RS-485 transceiver is required to run a real Modbus RTU bus; the
uStepper S32 WiFi Shield embeds one and connects the ESP32-C3 UART to the S32
Serial2 pins. The library can also be pointed at another `Stream` (for example
USB CDC `Serial` or Serial6) with the optional `port` argument:

```cpp
stepper.modbus.modbusEnable(&stepper, 1, 500000);            // Serial2 (default)
stepper.modbus.modbusEnable(&stepper, 1, 115200, &Serial);   // custom Stream*
```

When a custom port is passed the sketch must call `port.begin(baud)` itself.
`modbusEnable()` configures the inter-frame timeout for the selected baud rate.
**The baud rate must match the Modbus master**: the uStepper WiFi Shield ESPHome
example (`examples/ESPHome/ustepper.yaml`) uses **500000** baud, which is also the
rate used by the Modbus slave examples.

## Communication Parameters

- **Protocol**: Modbus RTU (slave)
- **Baud Rate**: configurable, default in examples **500000** (must match master)
- **Data Bits**: 8
- **Parity**: None
- **Stop Bits**: 1
- **Slave ID**: configurable (set in `modbusEnable()`, examples use 1)
- **Function codes**: 03 (Read Holding Registers), 06 (Write Single Register),
  16 (Write Multiple Registers)

## Data Encoding

- **32-bit floats** are stored in two consecutive 16-bit holding registers in
  **little-endian word order**: the **low word is at the lower address**, the
  **high word at address + 1**. In ESPHome this is `value_type: FP32_R`.
  Example: Target Angle at registers 8 and 9: register 8 = low 16 bits,
  register 9 = high 16 bits.
- Integer values are stored in a single 16-bit holding register.
- Float values are validated (NaN/Inf and out-of-range values are ignored).
- **Configuration registers are applied only when their value changes** (write a
  new value once). A plain slave sketch therefore runs with its `setup()`
  defaults until a master writes something. On `modbusEnable()` the profile
  registers are initialised from the controller state (compliance/torque limits,
  yield band, response preset, position gains, hold band, outputs enable, max
  acceleration/velocity and run current). Writing manual gains 37/39/41 clears
  the response preset (register 36 becomes 0).

## Sensor / Status Registers (read)

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Encoder Angle | 0 and 1 | float32 | Degrees | Cumulative angle moved (multi-turn, signed, not wrapped to 0..360). |
| Driver RPM | 2 and 3 | float32 | RPM | Driver velocity (sign = direction). Updated at 50 Hz. |
| Encoder RPM | 4 and 5 | float32 | RPM | Encoder velocity estimate (sign = direction). |
| Motor State | 6 | uint16 | - | **0 = target position reached, 1 = moving / not reached** (`getMotorState(POSITION_REACHED)`). Updated at 50 Hz. |
| Stall Status | 7 | uint16 | - | 1 = stalled (only meaningful when StallGuard is enabled by the sketch; otherwise 0). Updated at 50 Hz. |

## Command / Configuration Registers

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Target Angle / Compliant Position | 8 and 9 | float32 | Degrees | Absolute target for **Operation Mode 0** (`moveToAngle`). In a TORQUE-mode firmware this is the **compliant position reference** (`setPosition`). |
| Target RPM | 10 and 11 | float32 | RPM | Target speed for **Operation Mode 1** (`setRPM`; rejected in TORQUE mode). |
| Steps to Move | 12 and 13 | float32 | Microsteps | Relative move for **Operation Mode 2** (`moveSteps`). Register pair is cleared when the move completes or times out (10 s). |
| Relative Angle | 14 and 15 | float32 | Degrees | Relative move for **Operation Mode 3** (`moveAngle`). Register pair is cleared when the move completes or times out (10 s). |
| Brake Mode | 16 | uint16 | - | 0 = freewheel brake (no standstill current), 1 = cool brake (low-side short), 2 = hard brake. Values > 2 are ignored. Ignored in TORQUE mode. |
| Operation Mode | 17 | uint16 | - | 0 = moveToAngle / compliant position, 1 = setRPM, 2 = moveSteps, 3 = moveAngle, 4 = direct torque (TORQUE mode only); `0xFFFF` = no motion command. **Default 0.** Values > 4 are ignored. Writing the command registers while in another mode and then selecting mode 2/3 executes that ready command. |
| Max Acceleration | 18 and 19 | float32 | Revolutions/s² | Converted internally to `fullsteps/s^2` using the configured full steps/rev (`value × fullSteps`). Matches the ESPHome entity `Max acceleration Rev/s^2`. |
| Max Velocity | 20 and 21 | float32 | RPM | Converted internally to `fullsteps/s` using the configured full steps/rev. Applies to position moves; Mode 1 (`setRPM`) commands its exact velocity by design. |
| Loop Mode | 22 | uint16 | - | 0 = open loop (`NORMAL`), 1 = closed loop (`CLOSEDLOOP`, encoder feedback). Applied on change; only writable when the sketch was set up in `NORMAL` or `CLOSEDLOOP` mode. In DROPIN/TORQUE the register is a read-only mirror (TORQUE mirrors 1). |
| Reserved | 23 | uint16 | - | Reserved, write 0. |
| Running Current | 24 | uint16 | Percent | 0..100 % of the driver current scale (applied on change). Ignored in TORQUE mode (the torque controller owns the current scaling). |
| Reserved | 25..29 | uint16 | - | Reserved. |

### Compliant Position / Torque Profile (TORQUE mode firmware)

These registers extend the profile for a firmware sketch that calls
`setup(TORQUE, fullSteps)` (see `examples/03_Applications/ModbusSlaveCompliantPosition`).
Writes are ignored in non-TORQUE modes. 32-bit floats use low word first
(ESPHome `FP32_R`).

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Compliance Torque Limit | 30 and 31 | float32 | % rated torque | Maximum counter-torque of the position policy (`setComplianceTorque`, 0..100). |
| Global Torque Limit | 32 and 33 | float32 | % rated torque | Global safety torque cap (`setTorqueLimit`, 0..100). |
| Yield Band | 34 and 35 | float32 | Degrees | Configured spring transition width (`setTorqueYieldBand`). The effective band may be wider for stability; read register 58/59. |
| Response Preset | 36 | uint16 | - | 1 (soft) .. 5 (stiff) position response preset (`setResponse`); 0 = manual/default (writing manual gains 37/39/41 clears the preset). |
| Position Kp | 37 and 38 | float32 | %/deg | Manual position loop proportional gain. |
| Position Kd | 39 and 40 | float32 | %/(deg/s) | Manual position loop derivative gain. |
| Position Ki | 41 and 42 | float32 | %/(deg·s) | Manual position loop integral gain. Writing any of registers 37..42 applies `setPositionGains(Kp, Kd, Ki)` with the current values of all three. |
| Hold Band Enter | 43 and 44 | float32 | Degrees | Quiet hold band entry (0..2 deg); initialised from the calibrated default. |
| Hold Band Exit | 45 and 46 | float32 | Degrees | Quiet hold band exit (must be ≥ enter). |
| Direct Torque Command | 47 and 48 | float32 | % rated torque | Torque-only command (-100..100) used by **Operation Mode 4**. |
| Zero Position Command | 49 | uint16 | - | Write 1 (any non-zero) to call `zeroPosition()`; auto-clears to 0. |
| Torque Outputs Enable | 50 | uint16 | - | 0 = freewheel / high-Z (`freewheelTorque`), non-zero = outputs enabled (`enableTorqueOutputs`). Mirrors the actual output state (a fault trip sets it to 0). |
| Clear Fault Command | 51 | uint16 | - | Write 1 (any non-zero) to clear latched torque fault flags; auto-clears to 0. |
| Torque Position | 52 and 53 | float32 | Degrees | Actual position in the torque controller frame (`getPositionDeg`). |
| Torque Command | 54 and 55 | float32 | % rated torque | Net commanded torque (`getTorque`, excludes cogging compensation). |
| Coil Current | 56 and 57 | float32 | A RMS | Actual coil current corresponding to the applied vector (`getCurrentA`). |
| Full-Scale Current | 58 and 59 | float32 | A RMS | Driver full-scale current at the configured IRUN/IHOLD (`getFullScaleCurrentA`). |
| Effective Yield Band | 60 and 61 | float32 | Degrees | Effective yield band after the stability cap (`getEffectiveYieldBandDeg`). |
| Target Error | 62 and 63 | float32 | Degrees | Target minus actual position. |
| Position Velocity | 64 and 65 | float32 | deg/s | Observer velocity estimate. |
| Torque Status | 66 | uint16 | bitfield | bit0 torque ready, bit1 outputs enabled, bit2 position mode, bit3 current saturated, bit4 overtemperature pre-warning, bits 8..15 torque fault bits. |
| Torque Faults | 67 | uint16 | bitfield | Torque fault bits (`getTorqueFault`: bit1 encoder, bit2 driver short/overtemp, bit4 otpw warning, bit8 runaway). |
| Loop Overruns | 68 | uint16 | count | Missed 5 kHz torque-loop ticks (`getLoopOverrunCount`, saturating). |
| Calibration Fault | 69 | uint16 | code | Electrical calibration failure reason (`getElectricalCalibrationFault`, 0 = OK, 1..4 = reason). |

## Operation Modes

- **Mode 0 (`moveToAngle` / compliant position)**: continuous. In NORMAL mode,
  when the mode is entered the application stops a running motion and preloads
  the target registers with the current angle (so the motor does not jump);
  every write to registers 8/9 is then followed continuously. In TORQUE mode
  registers 8/9 are the compliant position reference (for example set them to
  the target angle while the motor behaves like a compliant servo limited to
  register 30/31's torque).
- **Mode 1 (`setRPM`)**: continuous velocity command (validated and clamped in the
  library). Rejected in TORQUE mode.
- **Mode 2 (`moveSteps`)**: command mode. A new command is one write of registers
  12/13; it executes once. Completion/timeout clears the register pair and
  re-arms the command detection.
- **Mode 3 (`moveAngle`)**: command mode, same handshake as Mode 2 (registers 14/15).
  Repeating the same value is accepted after completion.
- **Mode 4 (Direct Torque, TORQUE mode only)**: continuous torque command from
  registers 45/46 (`setTorque`, % of rated torque). Rejected in other modes.

## Mode-specific Notes

- **DROPIN mode**: motion commands (modes 0..4) and Loop Mode writes are ignored;
  DROPIN is controlled by the external STEP/DIR pins.
- **TORQUE mode**: modes 0, 2, 3 are routed to the torque controller position
  reference (`setPositionDeg`, `moveSteps`, `moveAngle`); mode 4 is the direct
  torque command; mode 1 (`setRPM`) is rejected. Brake/current/loop-mode writes
  are ignored because IHOLD/IRUN and the direct-current vector are owned by the
  torque controller.
- **CLOSEDLOOP mode** requires `checkOrientation()` to have aligned the motor
  direction with the encoder (as in the closed-loop examples).
- `modbusEnable()` clears all registers to 0 except where initialised from the
  running configuration (Operation Mode 17 = 0, torque profile registers from
  the controller configuration).

## Examples

- `examples/03_Applications/ModbusSlave` — standard NORMAL-mode slave (500000 baud)
- `examples/03_Applications/ModbusSlaveCompliantPosition` — TORQUE-mode
  compliant-position slave (500000 baud) for the ESPHome / Home Assistant
  integration
- `examples/03_Applications/ModbusMasterBounce` — Modbus master using the
  `ModbusMaster` library (500000 baud)
- `uStepperS32WiFiShield/examples/ESPHome/ustepper.yaml` — ESPHome / Home
  Assistant configuration covering both the standard entities and the
  compliant-position profile.
