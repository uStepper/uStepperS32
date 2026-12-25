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
**The baud rate must match the Modbus master**: the uStepper S32 WiFi Shield
unified firmware uses **500000** baud, which is also the rate used by the
Modbus slave examples.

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
  **high word at address + 1**. This is also the ESPHome `FP32_R` word order.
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
| Target Angle / Compliant Position | 8 and 9 | float32 | Degrees | Absolute target for **Operation Mode 0**. In TORQUE mode this is the **compliant position reference** (`setPosition`). In NORMAL/CLOSEDLOOP it is a one-shot absolute move (triggered when the value changes); entering absolute-angle mode or switching loop modes preloads the current angle so the motor does not jump. |
| Target RPM | 10 and 11 | float32 | RPM | Target speed for **Operation Mode 1** (`setRPM`, default 0). In compliant position loop mode it commands a velocity reference through the position loop (limited by max velocity and compliance torque); ignored in direct-torque loop mode. |
| Steps to Move | 12 and 13 | float32 | Microsteps | Relative move for **Operation Mode 2** (`moveSteps`), in the configured microstepping resolution (default 256). Register pair is cleared when the move completes or times out (10 s). |
| Relative Angle | 14 and 15 | float32 | Degrees | Relative move for **Operation Mode 3** (`moveAngle`). Register pair is cleared when the move completes or times out (10 s). |
| Brake Mode | 16 | uint16 | - | 0 = **Freewheel** (no standstill current), 1 = **Cool brake** (low-side short), 2 = **Hard brake** (standstill current equal to Run current), 3 = **Compliant stop** (stop and hold with the compliant position loop, requires a TORQUE-calibrated sketch). Values > 3 are ignored. In TORQUE modes 0 freewheels the torque outputs and 3 performs the compliant stop. Cool brake and Hard brake are step-driver modes and are not available in Compliant or Direct torque. |
| Operation Mode | 17 | uint16 | - | 0 = absolute angle / compliant position, 1 = speed (`setRPM`), 2 = relative steps (`moveSteps`, legacy), 3 = relative angle (`moveAngle`), 4 = direct torque (legacy alias for Loop Mode 3); `0xFFFF` = no motion command. **Default 0.** Values > 4 are ignored. Writing the command registers while in another mode and then selecting mode 2/3 executes that ready command. |
| Max Acceleration | 18 and 19 | float32 | Revolutions/s^2 | Converted internally to `fullsteps/s^2` using the configured full steps/rev (`value * fullSteps`). Examples request **100 rev/s^2**; the TMC5130 AMAX register is 16-bit, so the actual limit depends on microstepping (about 58 rev/s^2 for a 200-step motor at 256 microsteps, 116 rev/s^2 at 128). Values above the register limit are clamped. |
| Max Velocity | 20 and 21 | float32 | RPM | Converted internally to `fullsteps/s` using the configured full steps/rev. Applies to position moves and limits compliant velocity mode. Examples default to **500 RPM**. |
| Loop Mode | 22 | uint16 | - | Unified loop mode: **0 = open loop** (`NORMAL`), **1 = closed loop** (`CLOSEDLOOP`, legacy encoder feedback), **2 = compliant position** (TORQUE position loop), **3 = direct torque** (TORQUE torque-only). Applied on change; mirrors the active loop mode. Switching between 0/1 and 2/3 works at runtime on a TORQUE-calibrated sketch (`ModbusSlaveCompliantPosition`); on a NORMAL-only sketch 2/3 are rejected and the register reverts to 0/1. Ignored/fixed in DROPIN. |
| Stop Command | 23 | uint16 | - | Write non-zero to stop and apply the currently selected Brake mode (register 16). Freewheel releases the outputs, Cool brake and Hard brake use the step-driver standstill modes, and Compliant stop holds with the compliant position loop. Switches Operation Mode 17 to 0, preloads target 8/9 with the held position and aborts a running homing sequence so an old command cannot resume. Auto-clears to 0. |
| Run Current | 24 | uint16 | Percent | 0..100 % of the driver current scale (applied on change). Hard brake uses the same current and follows changes while selected. Ignored in TORQUE mode (the torque controller owns the current scaling). |
| Reserved | 25..29 | uint16 | - | Reserved. |

### Compliant Position / Torque Profile (TORQUE mode firmware)

These registers extend the profile for a firmware sketch that calls
`setup(TORQUE, fullSteps)` (see `examples/03_Applications/ModbusSlaveCompliantPosition`).
Writes are ignored in non-TORQUE modes. 32-bit floats use low word first
(low word first).

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Compliance Torque Limit | 30 and 31 | float32 | % rated torque | Maximum counter-torque of the position policy (`setComplianceTorque`, 0..100). |
| Global Torque Limit | 32 and 33 | float32 | % rated torque | Global safety torque cap (`setTorqueLimit`, 0..100). |
| Yield Band | 34 and 35 | float32 | Degrees | Configured spring transition width (`setTorqueYieldBand`). The effective band may be wider for stability; read registers 60/61. |
| Response Preset | 36 | uint16 | - | 1 (soft) .. 5 (stiff) position response preset (`setResponse`); 0 = manual/default (writing manual gains 37/39/41 clears the preset). |
| Position Kp | 37 and 38 | float32 | %/deg | Manual position loop proportional gain. |
| Position Kd | 39 and 40 | float32 | %/(deg/s) | Manual position loop derivative gain. |
| Position Ki | 41 and 42 | float32 | %/(deg·s) | Manual position loop integral gain. Writing any of registers 37..42 applies `setPositionGains(Kp, Kd, Ki)` with the current values of all three. |
| Hold Band Enter | 43 and 44 | float32 | Degrees | Quiet hold band entry (0..2 deg); initialised from the calibrated default. |
| Hold Band Exit | 45 and 46 | float32 | Degrees | Quiet hold band exit (must be >= enter). |
| Direct Torque Command | 47 and 48 | float32 | % rated torque | Torque-only command (-100..100) used by **Loop Mode 3** (direct torque); legacy Operation Mode 4 is accepted as an alias while the loop request is compliant. |
| Zero Position Command | 49 | uint16 | - | Write 1 (any non-zero) to call `zeroPosition()`; auto-clears to 0. |
| Torque Outputs Enable | 50 | uint16 | - | 0 = freewheel / high-Z (`freewheelTorque`), non-zero = outputs enabled (`enableTorqueOutputs`). Mirrors the actual output state (a fault trip sets it to 0). |
| Clear Fault Command | 51 | uint16 | - | Write 1 (any non-zero) to clear latched torque fault flags; auto-clears to 0. |
| Torque Position | 52 and 53 | float32 | Degrees | Actual position in the torque controller frame (`getPositionDeg`). Positive targets increase this coordinate; after switching from open/closed loop the target is preloaded to the current position in this frame. |
| Torque Command | 54 and 55 | float32 | % rated torque | Net commanded torque (`getTorque`, excludes cogging compensation). |
| Coil Current | 56 and 57 | float32 | A RMS | Actual coil current corresponding to the applied vector (`getCurrentA`). |
| Full-Scale Current | 58 and 59 | float32 | A RMS | Driver full-scale current at the configured IRUN/IHOLD (`getFullScaleCurrentA`). |
| Effective Yield Band | 60 and 61 | float32 | Degrees | Effective yield band after the stability cap (`getEffectiveYieldBandDeg`). |
| Target Error | 62 and 63 | float32 | Degrees | Target minus actual position. |
| Position Velocity | 64 and 65 | float32 | deg/s | Observer velocity estimate. |
| Torque Status | 66 | uint16 | bitfield | bit0 torque ready, bit1 outputs enabled, bit2 position mode, bit3 current saturated, bit4 overtemperature pre-warning, bits 8..15 torque fault bits. |
| Torque Faults | 67 | uint16 | bitfield | Torque fault bits (`getTorqueFault`: bit1 encoder, bit2 driver short/overtemp, bit4 otpw warning, bit8 runaway). |
| Loop Overruns | 68 | uint16 | count | Missed 5 kHz torque-loop ticks (`getLoopOverrunCount`, saturating). |
| Calibration Fault | 69 | uint16 | code | Electrical calibration failure reason (`getElectricalCalibrationFault`, 0 = OK, 1 encoder read, 2 equilibria ended on the same side, 3 moved less than 0.2 full step, 4 asymmetric +/-90 degree response). Reported on a failed boot calibration too (torque status bit0 = 0). |

## Loop Modes, Operation Modes and Motion Commands

Loop Mode (register 22) selects the control loop: open loop, closed loop,
compliant position or direct torque. Operation Mode (register 17) selects the
motion command: absolute angle, speed or relative angle (plus legacy relative
steps and direct-torque alias).

### Operation Modes (register 17)

- **Mode 0 (absolute angle / compliant position)**: in TORQUE compliant loop
  mode registers 8/9 are the compliant position reference (`setPosition`,
  continuous). In open/closed loop modes it is a one-shot absolute move:
  entering the mode or switching loop modes preloads the target with the
  current angle, and a changed value in registers 8/9 executes one move.
- **Mode 1 (speed / `setRPM`)**: in open/closed loop commands the driver RPM
  directly; in compliant loop mode it commands a velocity reference through the
  torque position loop (clamped by Max Velocity and torque compliance); ignored
  in direct-torque loop mode.
- **Mode 2 (relative steps / legacy)**: command mode. A new command is one write
  of registers 12/13; it executes once. Completion/timeout clears the register
  pair and re-arms the command detection. Hidden in the shield GUI.
- **Mode 3 (relative angle / `moveAngle`)**: command mode, same handshake as
  Mode 2 (registers 14/15). Repeating the same value is accepted after
  completion.
- **Mode 4 (direct torque legacy alias)**: while the requested loop mode is
  compliant, selecting Mode 4 maps the loop mode to direct torque (register 22
  mirrors 3); switching back to Mode 0 restores compliant position.

### Loop Modes (register 22)

- **0 Open loop (`NORMAL`)**: standard step/direction driver, open-loop.
- **1 Closed loop (`CLOSEDLOOP`)**: legacy encoder PID closed-loop.
- **2 Compliant (`TORQUE` position)**: encoder-based torque controller holding
  the position reference compliantly.
- **3 Direct torque (`TORQUE` torque-only)**: registers 47/48 directly command
  torque; Operation Mode 17 is ignored while in this loop mode.

Switching 0/1 <-> 2/3 at runtime is supported when the sketch booted in TORQUE
mode and calibrated successfully (for example
`examples/03_Applications/ModbusSlaveCompliantPosition`). The open/closed-loop
shaft direction is derived from the electrical calibration sign
(`TorqueController::getElectroSign()`), so no probe movement is made at the
switch. The encoder angle coordinate is re-aligned to the torque position
reference on the switch (including after a `zeroPosition()` command) and the
optional flash encoder-linearization table is not loaded, keeping the raw
encoder coordinate consistent across loop modes. On a NORMAL-only sketch
(`examples/03_Applications/ModbusSlave`) loop modes 2/3 are rejected and
register 22 reverts to 0/1.

## Mode-specific Notes

- **DROPIN mode**: motion commands and Loop Mode writes are ignored; DROPIN is
  controlled by the external STEP/DIR pins.
- **TORQUE loop modes**: modes 0, 2, 3 route to the torque controller position
  reference (`setPositionDeg`, `moveSteps`, `moveAngle`) and mode 1 to the
  compliant velocity reference; direct torque loop mode uses registers 47/48.
  Writing brake mode 0 freewheels the outputs and brake mode 3 performs a
  compliant stop. Stop (register 23) applies the selected brake mode. Cool
  brake and Hard brake are not available in Compliant or Direct torque, and
  Run current writes remain ignored because IHOLD/IRUN and the direct-current
  vector are owned by the torque controller.
- **Compliant stop**: `stopCompliant()` (also `setBrakeMode(COMPLIANTBRAKE)` or
  Modbus register 16 = 3, or Stop with brake mode 3) leaves the drive in Compliant loop mode,
  clears any velocity or direct-torque command, and sets the compliant position
  target to the current shaft position. The shaft therefore resists external
  torque up to the compliance/global torque limit and yields above it, unlike
  `freewheelTorque()` (no torque) or `stop(HARD)` (full driver standstill
  current). If torque mode is not calibrated it falls back to `stop(HARD)`;
  a latched protection trip (encoder/driver/runaway fault) is not silently
  re-armed; clear the fault and enable outputs explicitly.
- **CLOSEDLOOP mode**: `checkOrientation()` aligns the motor direction with the
  encoder in the standard sketch; when switching from torque mode the direction
  is derived from the electrical calibration sign automatically.
- `modbusEnable()` clears all registers to 0 except where initialised from the
  running configuration (Operation Mode 17 = 0, loop mode from the active
  controller, torque profile registers from the controller configuration, max
  velocity/acceleration and run current from the sketch settings).

## Examples

- `examples/03_Applications/ModbusSlave` - standard NORMAL-mode slave (500000 baud); open/closed loop only, 128 microsteps so the 100 rev/s^2 default fits TMC AMAX. Defaults: max velocity 500 RPM, max acceleration 100 rev/s^2.
- `examples/03_Applications/ModbusSlaveCompliantPosition` - TORQUE-mode
  compliant-position slave (500000 baud) with runtime switching between open,
  closed, compliant and direct torque loop modes; defaults: max velocity
  500 RPM, max acceleration 100 rev/s^2 (TORQUE control is independent of microstepping; default 256).
- `examples/03_Applications/ModbusMasterBounce` — Modbus master using the
  `ModbusMaster` library (500000 baud)
- The uStepper S32 WiFi Shield unified firmware uses this profile directly for
  its browser GUI, RS485 gateway and custom Home Assistant integration.
- `tools/usb_modbus_bench` — bench-only copy of the compliant slave that exposes
  the same Modbus profile on USB CDC (COM4 at 115200 baud) instead of Serial2.
  It is used by `tools/bench/test_s32_profile.py` in the WiFi shield repository
  and is not a production sketch.

## Extended profile (version 2), registers 70–127

`MODBUS_REG_COUNT` is now 128. Registers 0–69 and their semantics are unchanged;
masters that do not know the extension can ignore it. The complete register,
input-config and protocol description is maintained in the WiFi shield
repository at `docs/register-map.md`; the implementation is in
`src/utils/ModbusUtils.{h,cpp}`.

Summary:

| Address | Purpose |
|---|---|
| 70 / 71 | Profile version (2) / capability bits (torque, stream, trajectory, I/O, stream modes, homing) |
| 72–75 | Stream status, epoch, last result, last opcode |
| 76 / 78 | Debounced input mask / stream watchdog timeout (default 300 ms) |
| 80-84 | Homing velocity float32 RPM, direction (0 CCW, 1 CW), signed int16 StallGuard threshold, timeout seconds |
| 85-87 | Homing command (1 start, 2 abort), state (0 idle, 1 homing, 2 completed, 3 failed), result code |
| 90–97 | Four input configurations and event counters (D0, D1, D7, D8) |
| 100–104 | Stream target (float32), control (0 stop, 1 position, 2 speed, 3 torque), sequence heartbeat |
| 110–118 | Trajectory control/state/fill/capacity/total/consumed/underruns/error/sample interval |
| 120–123 | Trajectory sample write window: position float32, sequence, reserved |

- **Live stream:** write `100..104` with the target and an incrementing sequence
  at the desired rate. Missing updates for the watchdog interval stop the
  stream and hold the current position (compliant stop, hard-stop fallback).
  Mode compatibility is checked on the S32.
- **Trajectory:** arm (110 = 1), write total (114) and interval (118), enqueue
  samples through `120..123` while armed/playing/paused, start (110 = 2).
  States: 0 idle, 1 armed, 2 playing, 3 paused, 4 completed, 5 underrun,
  6 error. Pause/resume/abort are commands 3/4/5.
- **Position coherence:** while a stream or trajectory applies a position,
  register 8 is kept equal to the applied target so the legacy TORQUE mode-0
  path holds the same target after completion.
- **Homing:** writes 80-84 configure velocity, direction, threshold and
  timeout and writing 85 = 1 starts a non-blocking StallGuard search. State 86
  reports 0 idle, 1 homing, 2 completed, 3 failed and result 87 reports 0 ok,
  1 invalid, 2 unavailable, 3 busy, 4 gate closed, 5 hold active, 6 aborted,
  7 timeout. Defaults are 40 RPM, CW, threshold 4 and 60 s. From Compliant or
  Direct torque homing temporarily uses Closed loop and restores the previous
  mode with torque at zero. Stop, Hold, a closed gate or a brake change aborts
  it. Completed homing resets the encoder home to 0 degrees.
- **Inputs:** enabled pins use input pull-up. Active-low suits a contact to
  GND. Actions: 0 none, 1 hold locally, 2 pause/resume event, 3 replay event,
  4 condition gate. Debounce is bits 7–15 of the config word in milliseconds.
- A profile-1 sketch replies to the address-70 probe with exception 0x02; the
  WiFi shield then runs with standard-register features only.
- **Hold input latching:** action 1 latches while the contact is active,
  increments the input event counter, rejects new stream/trajectory starts with
  result 5 and does not re-enable freewheeled torque outputs. Active-low inputs
  use pull-up; active-high inputs use pull-down.
- **Safe transitions:** explicit stop works in speed mode on non-TORQUE
  firmware, resets legacy one-shot command tracking, and keeps register 8
  coherent. Trajectory completion keeps the final target active without a
  preload hard-stop. Enabling outputs from freewheel preloads current position
  (or zero torque). Latched torque protection faults are only cleared by the
  explicit Clear-fault command (register 51).
- `ModbusSlaveCompliantPosition` leaves outputs freewheeled at boot with
  Gentle stiffness / 20% spring force defaults. Select Compliant or Direct
  torque to enable torque outputs.
