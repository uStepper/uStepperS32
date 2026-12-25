# Torque and compliant position control (uStepper S32)

This document describes the TMC5130 **SPI direct-current vector** implementation
and the strictly torque-limited position policy of the uStepper S32 library.

## Hardware path and current scaling

- TMC5130A in direct-current mode (`GCONF.direct_mode = 1`), SpreadCycle chopper
  (`en_pwm_mode = 0`), internal reference scaling via AIN (`I_scale_analog = 1`).
- `IHOLD_IRUN`: `IRUN = IHOLD = irunMaxForRated` (direct mode current is scaled
  by IHOLD), `IHOLDDELAY = 0`, `TPOWERDOWN = 0`.
- `XTARGET` (0x2D) holds signed 9-bit coil-current setpoints for phase A
  (bits 8..0) and phase B (bits 24..16), updated together atomically.
- Encoder: TLE5012B 15-bit absolute angle on SPI3, sampled every fast tick.
  Every angle read uses ND = 1 with the Safety Word (STAT + CRC-8) validated;
  a read with invalid angle / system error / CRC error fails the sample.

### Driver full-scale current

The board (rev 1.1) uses 0.10 Ohm sense resistors, `VSENSE = 0` (V_FS = 0.32 V)
and an AIN divider 3V3 -> 10k + 22k -> AIN_IREF -> 47k -> GND
(`V_AIN = 1.963 V`). With the TMC5130 formula

```
V_FS'   = V_FS * V_AIN / 2.5 V                  = 0.2513 V
I_RMS   = (IRUN+1)/32 * V_FS'/(R_SENSE+20mOhm) / sqrt(2)
```

the maximum coil current (IRUN = 31) is **1.481 A RMS**. The library computes
the IRUN/IHOLD setting from the motor rated current against this real scale and
clamps it to 31. If the rated current cannot be reached (for example 1.7 A on
the current divider) the request saturates:

- `getFullScaleCurrentA()` reports the full-scale current at the configured IRUN.
- `isCurrentSaturated()` is true when the requested % of rated torque needs more
  current than the driver can deliver.
- `getCurrentA()` reports the actual coil current (RMS) limited to the full-scale.
- `getTorque()` returns the net commanded torque in % of rated torque (excluding
  detent compensation); `getActuatorTorquePercent()` is the final coil command.

To reach a 1.7 A rated motor's full torque in hardware, raise V_AIN to at least
~2.25 V (e.g. change the divider or drive AIN from a PWM/DAC as noted in the
schematic) or lower the sense resistors to ~0.082 Ohm.

## Timing

- Fast loop: TIM4 at **5 kHz** (200 us period). The position/torque policy and
  telemetry run in the same interrupt (default `TORQUE_SLOW_DIV = 1`), measured
  worst-case loop time on the bench ~160 us.
- `getLoopTimeUs()` / `getMaxLoopTimeUs()` report the execution time;
  `getLoopOverrunCount()` counts ticks that arrived later than 1.5 periods
  (missed 5 kHz updates, e.g. higher-priority ISR activity or flash operations).
- The NORMAL/CLOSEDLOOP/DROPIN base timer runs at `MAINTIMERINTERRUPTFREQUENCY`
  = 1541.85 Hz (derived from `SystemCoreClock`).

## Position policy: yield band + constant plateau

For a position reference the controller computes the error `e = ref - pos`.

```
inside  |e| <= y_eff :  T = clamp(Kp * e - Kd * vel + integral + friction, +/- T_limit)
outside |e| >  y_eff :  T = sign(e) * T_limit
```

- `T_limit = min(compliance limit, global torque limit)` is a **strict cap**.
- `Kp = T_limit / y_eff` (default). Automatic stiffness is capped at
  `4.5 %/deg`; if the configured yield band would make it stiffer, the effective
  band widens to `y_eff = T_limit / 4.5 %/deg`, so the plateau still starts at
  exactly `T_limit`. Manual `setPositionGains(kp, kd, ki)` uses
  `y_eff = T_limit / kp` (minimum 0.02 deg). Read the effective band with
  `getEffectiveYieldBandDeg()`; `getYieldBandDeg()` returns the configured value.
  The cap was reduced from 8 %/deg after bench measurements: on the unloaded
  S32 the ~100 Hz rotor resonance is essentially undamped there, and 8 %/deg
  produced a sustained +/-1 deg limit cycle around the target.
- Velocity comes from a low-noise alpha-beta observer (0.2/0.02 at 5 kHz).
- Response presets 1..5 keep Kd = 0. Manual `setPositionGains()` overrides
  Kp, Kd and Ki.
- **Quiet hold band:** once `|error| <= enterDeg` and `|velocity|` is below
  the enter speed (`setHoldBandSpeed()`, default 5 deg/s enter / 10 deg/s exit),
  the drive and integrator are set to zero. They stay off until `|error| >
  exitDeg` or `|velocity| > exit speed`. Calibration sets the default band to
  0.18 full step enter / 0.27 full step exit.
- Integral is conditional: only outside the hold band, with `|velocity| < 5 deg/s`
  and with spring headroom; capped at 15 % rated torque and bled/frozen on the
  plateau. `setResponse(1..5)` selects Ki = 2/3.5/5/6.5/8 %/(deg*s).
- Continuous Coulomb friction feed-forward is available via
  `setStictionComp(percent, deadband, ramp)` (off by default).
- **Over-temperature pre-warning (otpw):** the DRV_STATUS.otpw flag (polled at
  10 Hz) sets fault bit 4, is exposed by `isOvertempWarning()` and derates the
  coil command limit to 70 % until the warning clears.
- Detent compensation is full strength on the plateau and faded to zero inside
  the yield band (`smoothstep(|error|/y_eff)`).
- Faults (`getTorqueFault()`): bit 1 encoder, bit 2 driver short/overtemp,
  bit 4 otpw warning, bit 8 runaway (torque-only mode: |velocity| > 5000 deg/s
  for 200 ms). A trip disables the outputs and **clears the torque/position
  command**; `enableTorqueOutputs()` re-arms with zero torque/zero current.
- `stop()` in TORQUE mode clears the torque command and leaves position mode
  (coils stay enabled at zero current). `stopCompliant()` (or
  `setBrakeMode(COMPLIANTBRAKE)`) stops and holds the current shaft position
  with the compliant position loop (compliance/global torque limits still
  apply, so external torque above the limit can back-drive the shaft); it is
  available from every loop and operation mode on TORQUE firmware. It falls
  back to `stop(HARD)` when torque mode is not calibrated and does not re-arm
  a latched protection trip. `freewheelTorque()` zeroes currents and disables
  the outputs (high-Z); `enableTorqueOutputs()` re-enables them.
- In TORQUE mode `setCurrent()`, `setHoldCurrent()`, `enableStallguard()`/
  `disableStallguard()` and `isStalled()` are ignored (they would change
  IHOLD/PWMCONF/GCONF and leave direct-current mode). `setBrakeMode()` maps
  `FREEWHEELBRAKE` to `freewheelTorque()` and `COMPLIANTBRAKE` to
  `stopCompliant()`; `COOLBRAKE`/`HARDBRAKE` are standard-driver only and
  remain ignored there.

## Calibration

- **Electrical angle offset:** at boot, while the shaft is free and stationary,
  three fixed stator current vectors (0, +90, -90 electrical) are applied and
  the rotor equilibrium angle is measured. The +/-90 equilibria must lie on
  opposite sides with comparable magnitude, otherwise TORQUE mode refuses to
  start (`isTorqueReady()` false, `getTorqueFault() == 1`). The reason code is
  available from `getElectricalCalibrationFault()` (0 = OK, 1 encoder read,
  2 equilibria on the same side, 3 moved less than 0.2 full step, 4 asymmetry).
  The alignment current is 40 % of the motor rated current mapped through the
  real current scale.
  - The +90 to -90 transition is applied in 45 degree electrical steps through
    +45, 0 and -45 (quasi-static ramp), because a direct 180 degree jump leaves
    the rotor equidistant between the backward (-1 full step) and forward
    (+3 full steps) equilibria; the forward branch physically walks the shaft
    by one electrical cycle and used to trigger fault 2. As a fallback, each
    measured delta is unwrapped modulo the electrical period to the branch
    nearest either signed one-full-step equilibrium (+1 or -1 full step,
    depending on motor phase / encoder orientation). Both `dp` and `dn` are
    unwrapped the same way; a reading that stayed on the same side still fails
    the sign test. The movement check runs before the sign check so a stuck
    rotor reports fault 3 rather than being mislabelled as fault 2.
  - Positive torque is scaled by `electroSign` so it always increases the
    encoder angle; without that a board calibrated with `electroSign = -1`
    would drive its position loop with positive feedback.
  - Raw readings and the unwrapped deltas used by the check are available on
    the torque controller: `getCalibrationR0()`, `getCalibrationRp()`,
    `getCalibrationRn()`, `getCalibrationDp()`, `getCalibrationDn()` (15-bit
    encoder counts).
- **Encoder linearization** (`calibrateEncoder()`): NORMAL/DROPIN modes only
  (refused in TORQUE). Runs a bidirectional constant-speed sweep over two
  revolutions per direction, bins the raw encoder error over 512 bins **indexed
  by the raw encoder angle**, smooths (5-tap circular) and stores the table in
  the last 2 KB of flash sector 5 (`0x0803F800`). The board linker script
  reserves sector 5 (applications are limited to sectors 0-4), so the save
  cannot erase application code. The sector erase stalls the CPU for 1.3-2.6 s;
  the timer is paused while saving. `isCalibrated()` verifies the CRC-16 of the
  record. The correction table is applied in NORMAL/DROPIN modes (not in TORQUE).
- **Erasing** (`eraseEncoderCalibration()`): in TORQUE mode the outputs are
  freewheeled first and the timer is paused; re-enable outputs explicitly.
- **Detent / cogging compensation** (`calibrateCogging()`): requires TORQUE mode
  with outputs enabled **and position mode** (e.g. `setPosition(0)`). The
  2048-entry table (`int16_t`, 0.01 % rated torque per LSB) covers one
  mechanical revolution indexed by the absolute 15-bit encoder angle. It is
  applied to the coil-current command (clamped to +/-100 %), never to the net
  torque limit; `isCurrentSaturated()` reports when the coil command is clamped.
  Tables are stored in RAM only (not persisted in flash). The self-driven
  calibration sweep takes ~50-70 s.

## API summary

```cpp
stepper.setMicrostepping(64);                 // optional before setup(); 1..256, default 256
stepper.setup(TORQUE, 200);
stepper.setMotorParameters(0.42f, 1.7f, 200); // N.m, A, full steps/rev
stepper.setResponse(3);                       // 1 soft .. 5 stiff
stepper.setTorqueLimit(100);                  // global safety cap, %
stepper.setComplianceTorque(40);              // position plateau cap, %
stepper.setTorqueYieldBand(2.0f);             // configured band (see y_eff above)
stepper.setPosition(degrees);                 // compliant position command
stepper.setPositionGains(kp, kd, ki);         // advanced manual gains
stepper.setHoldBand(0.35f, 0.50f);            // quiet hold band (deg)
stepper.setHoldBandSpeed(5.0f, 10.0f);        // quiet hold band speed gates (deg/s)
stepper.setTorque(percent);                   // torque-only mode, +/-100 %
stepper.setCoggingComp(true);                 // enable loaded compensation table
stepper.setCoggingEntry(idx, value);          // load 2048-entry table (0.01 %/LSB)
stepper.setCoggingTableValid(true);
stepper.clearCoggingTable();
stepper.zeroPosition();
stepper.stop();                               // TORQUE: zero torque, leave position mode
stepper.stopCompliant();                      // stop + hold position with compliance limit
stepper.setBrakeMode(COMPLIANTBRAKE);         // same as stopCompliant()
stepper.freewheelTorque();                    // high-Z / zero current
stepper.enableTorqueOutputs();                // re-enable with zero current
stepper.getEffectiveYieldBandDeg();
stepper.getFullScaleCurrentA(); stepper.getCurrentA(); stepper.isCurrentSaturated();
stepper.getLoopOverrunCount(); stepper.isOvertempWarning();
stepper.getElectricalCalibrationFault();
```

`moveAngle()`, `moveToAngle()` and `moveSteps()` are routed through the torque
controller in `TORQUE` mode; `getMotorState(POSITION_REACHED)` uses half a full
step as threshold. TORQUE current-vector control does not depend on the TMC
microstep table; `setMicrostepping()` still keeps `moveSteps()` units and MRES
configuration consistent and is preserved when switching loop modes. For
NORMAL/CLOSEDLOOP acceleration limits and microstepping usage, see the README.

Removed in the review cleanup: `setMinCurrent()`,
`setStictionKick()`, `setFrictionComp()`, `getLoadAngleDeg()`, `getCP()`,
`getRP()`, `getTargetLAT()` (documented-but-dead API).

## Examples

| Example | What it demonstrates |
|---|---|
| `examples/02_Control/BasicTorque` | minimal fixed torque cycle, no serial menu |
| `examples/02_Control/CompliantPosition` | minimal fixed position hold/return test, no serial menu |
| `examples/04_Advanced/TorqueControlTuning` | serial tuning: `t<pct>`, limit, motor setup |
| `examples/04_Advanced/CompliantPositionTuning` | serial tuning: yield-band / strict plateau hold (`p/l/y/m/g/k`) |
| `examples/04_Advanced/CoggingCompensation` | self-driven detent calibration and on/off comparison (`c/o0/o1`) |
| `examples/02_Control/EncoderCalibration` | encoder linearization calibration (NORMAL mode) |

See `docs/ModbusUtilitiesDocumentation.md` for the Modbus register map.

### Modbus compliant-position example

`examples/03_Applications/ModbusSlaveCompliantPosition` runs `setup(TORQUE, 200)`
and exposes the compliant-position profile over Modbus RTU at 500000 baud for the
uStepper S32 WiFi Shield unified firmware (browser GUI, Home Assistant
integration and RS485 gateway):

- Loop Mode 2 (Compliant) + Operation Mode 0 (Absolute Angle):
  target angle registers 8/9 are the compliant position reference (`setPosition`).
- Loop Mode 3 (Direct Torque): direct torque command registers 47/48
  (`setTorque`); Operation Mode 17 is ignored in this loop mode.
- Loop Mode 1 (Closed loop) / 0 (Open loop): standard motion modes 0..3. The
  sketch is TORQUE-calibrated at boot, so all four loop modes can be switched at
  runtime from Modbus. The open/closed-loop direction comes from the
  electrical calibration sign (no mechanical probe); the angle coordinate is
  re-aligned to the torque position reference on each switch, including after
  `zeroPosition()`.
- Operation Mode 1 (Speed): in compliant loop mode commands a velocity
  reference through the position loop; in open/closed loop commands driver RPM.
- Registers 30..51 configure compliance torque limit, global torque limit,
  yield band, response preset, manual position gains, quiet hold band, direct
  torque command, outputs enable and one-shot zero-position / clear-fault
  commands. Register 23 is Stop and applies the selected Brake mode. Brake
  Mode 16 value 3 is Compliant stop (`setBrakeMode(COMPLIANTBRAKE)`), value 0
  is Freewheel, and values 1/2 (Cool brake/Hard brake) are not available in
  Compliant or Direct torque. Hard brake uses the Run current in driver modes.
  Registers 80..87 add non-blocking StallGuard homing.
- Default max velocity is 500 RPM and max acceleration 100 rev/s² (set in the
  example).
- Registers 52..69 report torque position, torque command, coil current,
  full-scale current, effective yield band, target error, velocity, status
  bits, faults, loop overruns and calibration fault.
- Registers 70..127 (profile version 2) add capability discovery, live stream,
  buffered trajectory playback, local inputs and non-blocking StallGuard
  homing; see `docs/ModbusUtilitiesDocumentation.md`.
- The example boots freewheeled with response preset 2 (Gentle) and 20 %
  compliance torque. Select Compliant or Direct torque to enable the torque
  outputs.
The shield GUI hides the manual gain registers 37/39/41; they
remain available on the Modbus register map for advanced tuning.
Keep the shaft free and stationary during reset so the boot electrical-angle
calibration succeeds; if it fails the sketch keeps answering Modbus and the
actual failure reason is visible in status register 66 bit0 and calibration
fault register 69 (1 encoder read, 2 equilibria on the same side, 3 moved less
than 0.2 full step, 4 asymmetric +/-90 degree response). On a back-to-back
coupled rig the combined detent and friction of the second motor can exceed
the 40 % calibration torque at some shaft angles (reason 2/3); free the second
motor or rotate the shaft a little and reset.

## Build and upload

Upload a single-motor example such as `examples/02_Control/CompliantPosition`
with the Arduino IDE (select **uStepper S32** and **HID Bootloader 2.2** under
Tools), or with `arduino-cli` for your board/port. The sketch must call
`Serial.begin()` because USB CDC is used for the touchless upload reset. Keep
the shaft free and stationary during reset so the electrical-angle calibration
can complete.
