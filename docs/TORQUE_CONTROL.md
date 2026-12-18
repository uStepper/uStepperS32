# Torque and compliant position control (uStepper S32)

This branch replaces the original STEP/DIR load-angle implementation with a
TMC5130 **SPI direct-current vector** implementation and a strictly torque
limited position policy. The design follows the encoder-based torque control
idea of Ricci & Meacci (load angle between rotor and current vector), but
commutates both coils directly in one SPI frame instead of emitting STEP/DIR
pulses. This removes the 1/16-microstep phase grid, the STEP pulse backlog and
the 5-bit `IRUN` torque ladder from the torque path.

## Hardware path

- TMC5130A in direct-current mode (`GCONF.direct_mode = 1`), SpreadCycle
  chopper, `IHOLD_IRUN` set to the motor rated current.
- `XTARGET` (0x2D) holds signed 9-bit coil-current setpoints for phase A
  (bits 8..0) and phase B (bits 24..16), updated together atomically.
- Encoder: TLE5012B 15-bit absolute angle on SPI3, sampled every fast tick.
  `TLE5012B::getAbsoluteAngleRaw()` gives the absolute sensor angle used for
  commutation and for indexing the detent compensation table.
- Electrical angle: `theta_e = sign * (fullSteps/4) * 2*pi*raw/32768 + offset`
  calibrated at boot by holding fixed stator current vectors at 0, +90 and -90
  electrical degrees and requiring the two +/-90 equilibria to lie on opposite
  sides with comparable magnitude (a stuck/ambiguous rotor refuses TORQUE mode
  instead of risking wrong commutation). Positive torque places the current
  vector at `theta_e + 90°`.
- Fast loop: TIM4 at **5 kHz** (200 us period). Slow torque/position policy and
  telemetry run in the same interrupt at 1 kHz-equivalent math (every fast tick),
  measured worst-case loop time on the bench was 186 us.

## Position policy: yield band + constant plateau

For a position reference the controller computes the error `e = ref - pos`.

```
inside  |e| <= y_eff :  T = clamp(Kp * e - Kd * vel + integral, +/- T_limit)
outside |e| >  y_eff :  T = sign(e) * T_limit
```

- `T_limit = min(compliance limit, global torque limit)` is a **strict cap**.
- `Kp = T_limit / y_eff` (default). Automatic stiffness is capped at
  `8 %/deg` for loop stability on these low-inertia motors; if the configured
  yield band would make it stiffer, `y_eff` widens to `T_limit / 8 %/deg` so
  the transition stays continuous and the plateau still starts at exactly
  `T_limit`. Manual `setPositionGains(kp, kd, ki)` uses `y_eff = T_limit / kp`.
- Velocity comes from an alpha-beta observer (0.2/0.02 at 5 kHz), not from
  differentiating one quantized sample; `Kd` is zero by default.
- **Quiet hold band:** once |error| enters the hold band (default 0.18 full
  step, about 0.324 deg for a 200-step motor) the drive and integrator are set
  to zero; they stay off until |error| exceeds the exit band (1.5x enter).
  This gives a quiet, vibration-free standstill within well under half a full
  step, without drive dither or current at rest.
- Integral is conditional and only runs outside the hold band with
  |velocity| < 5 deg/s; it is capped at 15 % rated torque and freezes/bleeds on
  the plateau. `setResponse(1..5)` selects Ki = 2/3.5/5/6.5/8 %/(deg*s)
  (response 3 = 5). Continuous Coulomb feed-forward is available through
  `setStictionComp(percent, deadband, ramp)` but is off by default (it is a
  relay and needs damping; it caused chatter in testing).
- Detent compensation is **full strength on the plateau** and smoothly faded
  to zero inside the yield band (`smoothstep(|error| / y_eff)`), so the
  40 %-calibrated table cannot inject torque ripple near the target.
- All automatic stall/kick/friction pulses were removed from the strict
  policy. `setStictionKick`/`setFrictionComp` remain only as no-op API
  compatibility.

## Detent / cogging compensation

The 2048-entry table (`int16_t`, `0.01 %` rated torque per LSB) covers one
mechanical revolution indexed by the absolute 15-bit encoder angle. It is
interpolated linearly and added to the **coil-current torque command**, never
to the net torque limit:

```
T_net   = policy(...)                 // already <= T_limit
T_coil  = clamp(T_net + comp(theta), +/- 100 %)
```

If compensation cannot fit inside 100 % rated current the `isCompSaturated()`
flag is set; the net shaft torque request is not increased.

Compensation is optional and disabled by default. A table describes one
specific motor and mechanical assembly, so it must be regenerated if the motor,
encoder or coupling/mounting changes. The self-driven calibration in the
`CoggingCompensation` example works with a single unloaded motor: it turns the
shaft forward and back to estimate the angle-dependent torque and leaves the
compensation off until you explicitly enable it. Compare `o0` and `o1` on your
own assembly before relying on it.

Tables are stored in RAM only (`setDetentEntry`, `setDetentTableValid`,
`setCoggingComp`) and are not persisted in flash; `calibrateCogging()` must be
run again after a reset unless your application loads a table itself.

## API summary

```cpp
stepper.setup(TORQUE, 200);
stepper.setMotorParameters(0.42f, 1.7f, 200); // N.m, A, full steps/rev
stepper.setResponse(3);                       // 1 soft .. 5 stiff (integral trim)
stepper.setTorqueLimit(100);                   // global safety cap, %
stepper.setComplianceTorque(40);               // position plateau cap, %
stepper.setTorqueYieldBand(2.0f);              // mechanical degrees
stepper.setPosition(degrees);                  // compliant position command
stepper.setPositionGains(kp, kd, ki);          // advanced manual gains
stepper.setTorque(percent);                    // torque-only mode, +/-100 %
stepper.setCoggingComp(true);                  // enable loaded compensation table
stepper.setCoggingScale(1.0f);                 // sign/scale for experiments
stepper.setCoggingEntry(idx, value);           // load 2048-entry table
stepper.setCoggingTableValid(true);
stepper.clearCoggingTable();
stepper.zeroPosition();
stepper.freewheelTorque();                     // high-Z / zero current
stepper.enableTorqueOutputs();                  // re-enable with zero current
```

`moveAngle()`, `moveToAngle()` and `moveSteps()` stay routed through the torque
controller in `TORQUE` mode; `getMotorState(POSITION_REACHED)` uses half a full
step as threshold.

## Examples

| Example | What it demonstrates |
|---|---|
| `examples/02_Control/BasicTorque` | minimal fixed torque cycle, no serial menu |
| `examples/02_Control/CompliantPosition` | minimal fixed position hold/return test, no serial menu |
| `examples/04_Advanced/TorqueControlTuning` | serial tuning: `t<pct>`, limit, motor setup |
| `examples/04_Advanced/CompliantPositionTuning` | serial tuning: yield-band / strict plateau hold (`p/l/y/m/g/k`) |
| `examples/04_Advanced/CoggingCompensation` | self-driven detent calibration and on/off comparison (`c/o0/o1`) |
| `examples/02_Control/EncoderCalibration` | encoder linearization calibration (NORMAL mode) |

## Build and upload

Upload a single-motor example such as `examples/02_Control/CompliantPosition`
with the Arduino IDE (select **uStepper S32** and **HID Bootloader 2.2** under
Tools), or with `arduino-cli` for your board/port. The sketch must call
`Serial.begin()` because USB CDC is used for the touchless upload reset. Keep
the shaft free and stationary during reset so the electrical-angle calibration
can complete.
