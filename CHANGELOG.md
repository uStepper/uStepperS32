# Changelog

All notable changes to the uStepper S32 library, from the project README.

## Unreleased

### Modbus, GUI and homing

- Modbus profile 2 adds non-blocking StallGuard homing in registers 80-87 with the `CAP_HOMING` capability bit: velocity, direction, threshold, timeout, command, state and result
- Stop (register 23) now applies the selected Brake mode (Freewheel, Cool brake, Hard brake or Compliant stop); Cool brake and Hard brake are step-driver modes and are unavailable in Compliant and Direct torque
- Hard brake defaults to the configured Run current and follows Run current changes; `setBrakeMode()` default brake current now tracks Run current
- Canonical mode names are used consistently in examples and documentation: Loop mode (Open loop, Closed loop, Compliant, Direct torque), Motion mode (Absolute Angle, Speed, Relative Angle), Brake mode (Freewheel, Cool brake, Hard brake, Compliant stop)
- Modbus slave examples compile and home over the new register block; see `docs/ModbusUtilitiesDocumentation.md`

### Compliant position and calibration

- Fixed TORQUE electrical-angle calibration: +90 to -90 electrical now ramps in 45 degree steps instead of a 180 degree jump, deltas are unwrapped modulo the electrical period for either motor phase/encoder orientation, and the movement check runs before the sign test (stuck rotor reports fault 3, not fault 2); added calibration diagnostic getters
- Fixed torque direction for boards calibrated with `electroSign = -1`: positive torque now always increases the encoder angle, preventing positive feedback in position mode
- Reduced the automatic position stiffness cap from 8 to 4.5 %/deg so the effective yield band widens instead of exciting the undamped rotor resonance; automatic Kd remains 0

## Version 1.5.0

- Added microstepping API `setMicrostepping()` / `getMicrostepping()` (1..256, default 256; mode-safe MRES handling across TORQUE/open/closed transitions); `setMaxAcceleration`/`setMaxDeceleration`/`setMaxVelocity` now clamp safely to TMC register limits and return `bool`, with applied-value getters; new Microstepping example and microstepping enabled in existing examples
- Modbus: restored legacy default mode 0, acceleration register unit = rev/s^2, added compliant-position/torque profile (registers 30..69), new ModbusSlaveCompliantPosition example; examples and the uStepper WiFi Shield ESPHome integration use 500000 baud
- Unified Loop Mode (register 22): 0 open loop, 1 closed loop, 2 compliant position, 3 direct torque, with runtime switching on TORQUE-calibrated firmware; Operation Mode (17) selects Speed, Absolute Angle or Relative Angle (legacy Relative Steps and Direct Torque alias still accepted on the register map)
- Compliant velocity mode (Operation Mode 1) and fixed one-shot absolute-angle moves/direction consistency in open/closed loop; default max velocity 500 RPM and max acceleration 100 rev/s^2 in the Modbus examples
- Added compliant stop/hold: `stopCompliant()` / `setBrakeMode(COMPLIANTBRAKE)` / Modbus brake mode 3 / one-shot register 23 stops and holds the current position within the compliance torque limit; TORQUE freewheel brake mode 0 now releases the outputs; ESPHome adds "Compliant stop" brake option and "Compliant Stop" switch
- Two-board rig fixes: true electrical calibration fault reason reported when torque boot calibration fails; open/closed-loop angle coordinate re-aligned to torque zero on runtime loop switch (and raw encoder mapping preserved); open/closed direction from electroSign without a mechanical probe; no spurious loop-overrun count on loop-mode re-entry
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

- Removed internal two-motor rig calibration instructions from the user-facing torque-control documentation
- Clarified single-motor CoggingCompensation usage and build/upload instructions

## Version 1.4.0

- Reorganized examples into Basics, Control, Applications and Advanced folders
- Added minimal BasicMove, BasicTorque and CompliantPosition examples
- Simplified ContinuousRotation and CoggingCompensation; consolidated encoder calibration example
- Moved legacy closedLoop example to extras/legacy_examples; documented CLOSEDLOOP mode as deprecated
- Added README control-mode and example overview

## Version 1.3.1

- Fixed position-mode torque output shutting off after fast external back-driving (runaway supervisor false trip)
- Added output re-enable/fault visibility to the manual test firmware

## Version 1.3.0

- Reworked TORQUE mode to TMC5130 direct-current vector control with three-vector electrical calibration
- Added strict yield-band/plateau compliant position policy with quiet hold band and near-target detent compensation fade-out
- Added alpha-beta velocity observer, detent table APIs, friction feed-forward options and hold-band tuning
- Added torque-control test and validation tooling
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
