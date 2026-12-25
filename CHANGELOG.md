# Changelog

All notable changes to the uStepper S32 library, from the project README.

## Version 1.6.0

### Modbus profile 2

- Expanded the Modbus holding map from 70 to 128 registers (`MODBUS_REG_COUNT` 128, profile version 2); registers 0-69 keep their legacy behaviour
- Profile/capability registers 70-75 report version 2 and capability bits (torque, stream, trajectory, I/O, stream modes, homing); a profile-1 sketch answers the address-70 probe with exception 0x02 so masters can fall back gracefully
- Live target stream (registers 100-104 and 78): streamed targets with sequence heartbeat, configurable watchdog timeout (default 300 ms), mode-compatibility checks, validation/clamping and rejection/last-result reporting
- Buffered trajectory playback (registers 110-123): arm/start/pause/resume/abort commands, 128-sample FIFO, interpolation interval, sample enqueueing while armed/playing/paused, and completion/underrun/error status
- Local S32 inputs on D0, D1, D7 and D8 (registers 90-97): pull-up/pull-down selection, debounce, event counters and actions hold locally, pause/resume event, replay start/stop event and condition gate
- Position coherence: while a stream or trajectory applies a position, register 8 is kept equal to the applied target so the legacy TORQUE mode-0 path cannot snap back after completion
- Safe transitions: explicit stop works in speed mode on non-TORQUE firmware, clears legacy one-shot command tracking, keeps register 8 coherent, and does not force a hard stop on trajectory completion; enabling outputs from freewheel preloads the current position (or zero torque)
- Latched torque protection faults are only cleared by the explicit Clear-fault command (register 51); freewheel is not undone by stream/trajectory watchdogs or a Hold input
- `ModbusSlaveCompliantPosition` boots freewheeled with response preset 2 (Gentle) and 20% compliance torque defaults; select Compliant or Direct torque to enable torque outputs. The sketch supports the full profile 2 register block, including homing

### Modbus, GUI and homing

- Modbus profile 2 adds non-blocking StallGuard homing in registers 80-87 with the `CAP_HOMING` capability bit: velocity, direction, threshold, timeout, command, state and result
- Stop (register 23) now applies the selected Brake mode (Freewheel, Cool brake, Hard brake or Compliant stop); Cool brake and Hard brake are step-driver modes and are unavailable in Compliant and Direct torque
- Hard brake defaults to the configured Run current and follows Run current changes; `setBrakeMode()` default brake current now tracks Run current
- Canonical mode names are used consistently in examples and documentation: Loop mode (Open loop, Closed loop, Compliant, Direct torque), Motion mode (Absolute Angle, Speed, Relative Angle), Brake mode (Freewheel, Cool brake, Hard brake, Compliant stop)
- Encoder angle (registers 0/1) and encoder RPM (registers 4/5) follow the active unified direction convention after leaving a TORQUE mode, staying in the same coordinate frame as target registers 8/14
- A TORQUE sketch whose boot calibration failed keeps capability bit0 set and reports calibration fault/status in registers 66/67/69, so masters can show calibration guidance instead of treating it as a basic open/closed-loop firmware
- TORQUE `getMotorState(POSITION_REACHED)` (register 6) now uses a reached latch with hysteresis (2.5x position threshold and 5 deg/s exit velocity), preventing compliant-hold dither from chattering the moving status
- Modbus slave examples support the new register block, including homing; see `docs/ModbusUtilitiesDocumentation.md`

### Compliant position and calibration

- Fixed TORQUE electrical-angle calibration: +90 to -90 electrical now ramps in 45 degree steps instead of a 180 degree jump, deltas are unwrapped modulo the electrical period for either motor phase/encoder orientation, and the movement check runs before the sign test (stuck rotor reports fault 3, not fault 2); added calibration diagnostic getters `getCalibrationR0/Rp/Rn/Dp/Dn()`
- Fixed torque direction for boards calibrated with `electroSign = -1`: positive torque now always increases the encoder angle, preventing positive feedback in position mode
- Reduced the automatic position stiffness cap from 8 to 4.5 %/deg for improved stability on low-inertia rotors; the effective yield band widens accordingly, automatic Kd remains 0 and the quiet hold band behaviour is unchanged

## Version 1.5.0

- Added microstepping API `setMicrostepping()` / `getMicrostepping()` (1..256, default 256; mode-safe MRES handling across TORQUE/open/closed transitions); `setMaxAcceleration`/`setMaxDeceleration`/`setMaxVelocity` now clamp safely to TMC register limits and return `bool`, with applied-value getters; new Microstepping example and microstepping enabled in existing examples
- Modbus: restored legacy default mode 0, acceleration register unit = rev/s^2, added compliant-position/torque profile (registers 30..69), new ModbusSlaveCompliantPosition example; examples and the uStepper WiFi Shield ESPHome integration use 500000 baud
- Unified Loop Mode (register 22): 0 open loop, 1 closed loop, 2 compliant position, 3 direct torque, with runtime switching on TORQUE-calibrated firmware; Operation Mode (17) selects Speed, Absolute Angle or Relative Angle (legacy Relative Steps and Direct Torque alias still accepted on the register map)
- Compliant velocity mode (Operation Mode 1) and fixed one-shot absolute-angle moves/direction consistency in open/closed loop; default max velocity 500 RPM and max acceleration 100 rev/s^2 in the Modbus examples
- Added compliant stop/hold: `stopCompliant()` / `setBrakeMode(COMPLIANTBRAKE)` / Modbus brake mode 3 / one-shot register 23 stops and holds the current position within the compliance torque limit; TORQUE freewheel brake mode 0 now releases the outputs; ESPHome adds "Compliant stop" brake option and "Compliant Stop" switch
- Calibration and loop-switch fixes: true electrical calibration fault reason reported when torque boot calibration fails; open/closed-loop angle coordinate re-aligned to torque zero on runtime loop switch (and raw encoder mapping preserved); open/closed direction from electroSign without a mechanical probe; no spurious loop-overrun count on loop-mode re-entry
- TMC5130 SPI access now masks only the TIM4 priority with BASEPRI, so the 500 kbaud Modbus UART is not starved by the 5 kHz torque loop (fixes intermittent missed Modbus frames in TORQUE mode)
- Modbus command registers accept any non-zero value (ESPHome switches write 0xFFFF for ON); profile registers are initialised from the controller state
- Fixed TIM4 base rate (was 219.8 Hz instead of the configured 1541.85 Hz)
- Fixed torque current scaling using board sense resistor / AIN reference values (1.48 A full scale instead of the assumed 2.5 A) and added saturation telemetry
- Rewrote TLE5012B access with Safety Word/CRC/STAT validation, correct MOD_2 handling and fixed encoder stall detection units
- Modbus: register settings applied only on change, validated floats, corrected documentation, configurable Stream port, baud-correct inter-frame timeout
- Fixed checkOrientation() in DROPIN, semaphore race, velocity reset spike, flash-erase guard in TORQUE mode, fault re-arm and stop() semantics in TORQUE mode
- Added optional over-temperature derating, loop overrun counter, hold-band speed gates, effective yield band telemetry; removed dead API
- Reserved flash sector 5 in the board linker script

## Version 1.4.1

- Removed internal calibration instructions from the user-facing torque-control documentation
- Clarified single-motor CoggingCompensation usage and build/upload instructions

## Version 1.4.0

- Reorganized examples into Basics, Control, Applications and Advanced folders
- Added minimal BasicMove, BasicTorque and CompliantPosition examples
- Simplified ContinuousRotation and CoggingCompensation; consolidated encoder calibration example
- Moved legacy closedLoop example to extras/legacy_examples; documented CLOSEDLOOP mode as deprecated
- Added README control-mode and example overview

## Version 1.3.1

- Fixed position-mode torque output shutting off after fast external back-driving (runaway supervisor false trip)
- Improved output re-enable and fault visibility

## Version 1.3.0

- Reworked TORQUE mode to TMC5130 direct-current vector control with three-vector electrical calibration
- Added strict yield-band/plateau compliant position policy with quiet hold band and near-target detent compensation fade-out
- Added alpha-beta velocity observer, detent table APIs, friction feed-forward options and hold-band tuning
- Fixed near-target oscillation and encoder/commutation robustness issues in torque control

## Version 1.2.0

- Added encoder-based torque and compliant position control (TORQUE mode)
- Added encoder linearization calibration with flash storage
- Added motor/response tuning helpers and simplified torque examples
- Added HID bootloader upload documentation and USB CDC initialization
- Fixed encoder-to-step conversion for 400 full-step motors

## Version 1.1.0

- Added dropin feature (beta version)
- Added robotarm implementation and example
- Added additional examples
- Fixed bugs and minor issues

## Version 1.0.0

- Initial release
