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
  **high word at address + 1**. This is also the legacy ESPHome `FP32_R` word order.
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
| Encoder Angle | 0 and 1 | float32 | Degrees | Cumulative angle moved (multi-turn, signed, not wrapped to 0..360). Follows the active shaft-direction convention so it matches target registers 8/9 and 14/15, including after switching out of a TORQUE loop mode. |
| Driver RPM | 2 and 3 | float32 | RPM | Driver velocity (sign = direction). Updated at 50 Hz. |
| Encoder RPM | 4 and 5 | float32 | RPM | Encoder velocity estimate (same sign convention as Encoder Angle). |
| Motor State | 6 | uint16 | - | **0 = target position reached, 1 = moving / not reached** (`getMotorState(POSITION_REACHED)`). In TORQUE modes the reached state uses hysteresis (2.5x position threshold / 5 deg/s exit) so compliant-hold dither does not chatter the flag. Updated at 50 Hz. |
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
Writes are ignored in non-TORQUE modes. 32-bit floats use low word first.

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
  500 RPM, max acceleration 100 rev/s^2 (TORQUE control is independent of microstepping; default 256). It boots freewheeled with response preset 2 (Gentle) and 20% compliance torque; select Compliant or Direct torque to enable the torque outputs.
- `examples/03_Applications/ModbusMasterBounce` — Modbus master using the
  `ModbusMaster` library (500000 baud)
- The uStepper S32 WiFi Shield unified firmware uses this profile directly for
  its browser GUI, RS485 gateway and custom Home Assistant integration.

## Extended profile (version 2), registers 70-127

`MODBUS_REG_COUNT` is 128. Registers 0-69 and their semantics are unchanged;
masters that do not know the extension can ignore it. The implementation is in
`src/utils/ModbusUtils.{h,cpp}`; the uStepper S32 WiFi Shield unified firmware
uses this profile at 500000 baud.

| Address | Access | Type | Meaning |
|---|---|---|---|
| 70 | R | uint16 | Profile version = 2 |
| 71 | R | uint16 | Capabilities: bit0 TORQUE sketch present (Compliant/Direct torque available when register 66 bit0 reports calibration ready), bit1 stream, bit2 trajectory, bit3 I/O, bit4 stream modes, bit5 homing |
| 72 | R | uint16 | Stream status: 0 idle, 1 active, 2 timeout-held, 3 rejected |
| 73 | R | uint16 | Stream epoch, increments on each accepted start |
| 74 | R | uint16 | Last result: 0 ok, 1 invalid, 2 unavailable, 3 busy, 4 gate closed, 5 hold input active, 6 aborted, 7 timeout |
| 75 | R | uint16 | Last opcode: 1 stream, 2 trajectory, 3 input, 4 homing |
| 76 | R | uint16 | Debounced active input levels, bit per input |
| 78 | R/W | uint16 | Stream watchdog timeout, 50-5000 ms (default 300) |
| 80-81 | R/W | float32 | Homing velocity, RPM (10-1000, default 40) |
| 82 | R/W | uint16 | Homing direction: 0 Counter-clockwise (CCW), 1 Clockwise (CW), default 1 |
| 83 | R/W | int16 | Homing StallGuard threshold, -64 to 63, default 4 |
| 84 | R/W | uint16 | Homing timeout, 1-600 seconds, default 60 |
| 85 | W | uint16 | Homing command (one-shot, auto-clears): 1 start, 2 abort |
| 86 | R | uint16 | Homing state: 0 idle, 1 homing, 2 completed, 3 failed |
| 87 | R | uint16 | Homing result: 0 ok, 1 invalid, 2 unavailable, 3 busy, 4 gate closed, 5 hold active, 6 aborted, 7 timeout |
| 90, 92, 94, 96 | R/W | uint16 | Input 0-3 configuration (D0, D1, D7, D8) |
| 91, 93, 95, 97 | R | uint16 | Input 0-3 event counter, increments on active edge for pause/replay actions |
| 100-101 | R/W | float32 | Stream target |
| 102 | R/W | uint16 | Stream control: 0 stop, 1 position, 2 speed, 3 torque |
| 104 | W | uint16 | Stream sequence; increment every update to refresh the watchdog |
| 110 | W | uint16 | Trajectory command (one-shot, auto-clears): 1 arm/clear, 2 start, 3 pause, 4 resume, 5 abort |
| 111 | R | uint16 | Trajectory state: 0 idle, 1 armed, 2 playing, 3 paused, 4 completed, 5 underrun, 6 error |
| 112 | R | uint16 | Buffered sample count |
| 113 | R | uint16 | Buffer capacity = 128 |
| 114 | R/W | uint16 | Expected total samples; write after arm, before start |
| 115 | R | uint16 | Consumed samples |
| 116 | R | uint16 | Underrun count |
| 117 | R | uint16 | Last trajectory error (same code set as result) |
| 118 | R/W | uint16 | Sample interval, 10-1000 ms (default 50) |
| 120-121 | W | float32 | Trajectory sample position |
| 122 | W | uint16 | Trajectory sample sequence; a changed value enqueues the sample while armed, playing or paused |
| 123 | - | uint16 | Reserved |

### Input configuration word

| Bits | Meaning |
|---|---|
| 0 | Enable |
| 1 | Active low (contact to GND with internal pull-up) |
| 2-4 | Action: 0 none, 1 hold locally, 2 pause/resume event, 3 replay start/stop event, 4 condition gate |
| 5-6 | Reserved, write 0 |
| 7-15 | Debounce in milliseconds (0-511) |

`cfg = 1 | (activeLow << 1) | (action << 2) | (debounce << 7)`.

### Stream protocol

1. Select the motion with the standard registers first (loop 22 and motion 17),
   e.g. Compliant loop mode.
2. Write registers `100..104` with `[target_lo, target_hi, control, 0, seq++]`.
3. Repeat at the desired rate while the target is held. The sequence must
   change on every update; it refreshes the watchdog even when the target value
   is unchanged.
4. Write control 0 at 102 (or let the watchdog expire) to hold. Stop (register
   23), Hold input or a closed gate also ends the stream and holds position.

The S32 checks mode compatibility: control 3 requires compliant-capable
firmware in Direct torque loop; controls 1/2 are rejected in Direct torque
loop. Rejections set stream status 3 and last result 2/3/4/5. Targets are
validated on every refresh: non-finite or out-of-range values reject the
stream instead of reapplying the previous target. Position targets are clamped
to +/-36000 degrees, speed commands to the configured maximum velocity, and
torque commands to +/-100%. When a stream or trajectory applies a position,
register 8 is kept coherent with the applied target so the legacy mode-0
handler cannot snap back after completion.

### Trajectory protocol

1. Write 110 = 1 (arm). This clears the queue, consumed/underrun counters and
   total, and captures the current sample-window sequence so old data is not
   enqueued.
2. Write 114 = total sample count and 118 = interval in ms.
3. Write samples to `120..123`: `[pos_lo, pos_hi, seq++, 0]`. Samples may be
   sent while armed, playing or paused, up to capacity; positions must be
   finite and within +/-36000 degrees, otherwise the sample is rejected with
   result 1. Use 128-sample capacity with a healthy look-ahead.
4. Write 110 = 2 (start) when at least one sample is queued. The first sample is
   applied immediately; the next samples are linearly interpolated and
   consumed every interval.
5. Read 111, 112, 115, 116 and 117 for state and diagnostics. 4 = completed and
   holding, 5 = ran dry and holding last target, 6 = error.
6. Pause/resume with 110 = 3/4; abort with 110 = 5 (holds current position).
   Completion does not stop the drive; it keeps the final target in the active
   position mode.

### Inputs

Enabled active-low inputs use the internal pull-up; active-high inputs use the
internal pull-down, so an unconnected pin is inactive in both modes. State is
debounced and exposed in register 76. On an active edge or active level:

- action 1 is a latched hold while the contact stays active: it stops
  stream/trajectory, holds the current position (without re-enabling torque
  outputs that were freewheeled), increments the input event counter and
  rejects new streams/trajectories with result 5. Releasing the contact clears
  the latch; a new command is required to move again;
- actions 2 and 3 increment the per-input event counter (odd registers) without
  touching motor state;
- action 4 is a condition gate: while the debounced input is inactive, motion
  starts are refused and an active stream/trajectory is stopped and held
  locally.

Pin mapping: D0 = digital 0, D1 = digital 1, D7 = digital 7, D8 = digital 8.
Only these four inputs are exposed.

### Homing protocol

1. Write registers 80-84 with velocity, direction, threshold and timeout.
2. Write register 85 = 1 to start or 2 to abort.
3. Read registers 86 and 87 for state and result.

Homing is non-blocking inside `handleModbus()`. It uses StallGuard and the same
search behaviour as `moveToEnd()` and is available in Open loop and Closed
loop. Starting from Compliant or Direct torque temporarily switches to Closed
loop, and a successful or aborted sequence restores the previous loop mode with
torque at zero. A completed homing sequence resets the encoder home so the
stopped position is 0 degrees. Stop, a Hold input, a closed condition gate or a
brake mode change aborts a running sequence. A latched protection fault is not
cleared by homing.

### Implementation notes

- Registers 70-127 are initialised by `modbusEnable()`; the legacy map and
  state machine are unchanged.
- A profile-1 sketch replies to the address-70 probe with exception 0x02; the
  WiFi shield then runs with standard-register features only.
- Floating-point words are low-word-first, matching existing S32 masters.
- Torque fault bits 1, 2 and 8 are latched protection trips. Enabling outputs
  refuses to re-energise while they are set; only the explicit Clear-fault
  command (register 51) releases them. Register 66 bit0 (`torqueReady`) remains
  set while a calibrated TORQUE sketch runs in open/closed loop, so the host
  can switch back to Compliant or Direct torque without resetting.
- Leaving torque outputs freewheeled does not auto-enable them on a stream
  watchdog or input hold. Only an explicit output-enable or Stop/Hold action
  re-energises compliant hold, and enabling from freewheel preloads the current
  position (or zero torque in direct-torque mode) to avoid a jump.
- A successful explicit stop resets legacy one-shot command tracking, so the
  same relative move can be repeated after a stop. Starting a trajectory or
  stream does not force a stop at completion; the final target stays active.
- `ModbusSlaveCompliantPosition` leaves outputs freewheeled at boot with
  Gentle stiffness / 20% spring force defaults. Select Compliant or Direct
  torque to enable torque outputs.
