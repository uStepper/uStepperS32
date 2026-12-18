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

The table is calibrated at a chosen operating torque on the back-to-back rig
(see below). On the two test motors the dominant cogging order for a 200-step
motor is 200 cycles/rev (one full step = 1.8 deg), plus 400/600/800 harmonics.
The rig calibration script fits those orders and iterates against the measured
coupling torque. Tables are stored in RAM only (`setDetentEntry`,
`setDetentTableValid`, `setCoggingComp`); they are not persisted in flash.
`calibrateCogging()` remains as a self-driven fallback for an unloaded,
uncoupled motor.

### Rig-based calibration (recommended)

The two motors are coupled through a slightly compliant coupling; with both
encoders the twist `p_A + p_B` is proportional to transmitted torque
(measured in-situ stiffness about 0.45-0.5 Nm/deg with a substantial tare /
low-order encoder term). Procedure used with `tools/torqueRig` firmware:

1. Initialize each board in turn (`I`) with the other board freewheeled.
2. Put the DUT in constant torque mode (e.g. `t40`) and the other board in
   position mode (`g3`, `l100`, `y2`). Sweep the shaft slowly (`B90,30000,1`)
   and record both streams at 200 Hz.
3. Fit the detent-order harmonics of the coupling twist against the DUT's own
   absolute encoder angle.
4. Compute the compensation harmonics (`T_comp = -T_ripple`) and upload the
   2048-entry table (`T<start>,...`, `Y1`, `o1`).
5. Repeat, measure the residual and refine (`tools/torque_rig.py
   torque-validate`).

Because the ripple depends somewhat on current, calibrate at the torque level
where the application needs the flattest plateau (40 % was used here, with
`tools/calibration/com4_detent.json` and `com3_detent.json`).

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
| `tools/torqueRig` + `tools/torque_rig.py` | two-board test stand firmware and host calibration/validation |
| `tools/torqueManualTest` | bench manual test firmware: 40 % strict limit, Kp=6/Ki=5, quiet hold band, COM4 compensation embedded |

## Build and upload

```powershell
arduino-cli compile --fqbn 'uStepperSTM32Boards:stm32:uStepperSTM32:pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic' --library 'D:\Onedrive\Dokumenter\GitHub\uStepperS32code' tools\torqueRig
arduino-cli upload -p COM3 --fqbn 'uStepperSTM32Boards:stm32:uStepperSTM32:pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic' --input-dir build
```

The sketch must call `Serial.begin()` (USB CDC is used for the touchless
upload reset). Both test boards now have the standard uStepper HID bootloader
installed; the ROM DFU loader remains available via the boot/reset buttons.

## Rig host tool

```powershell
python tools\torque_rig.py init
python tools\torque_rig.py position-test --dut COM4 --act COM3
python tools\torque_rig.py torque-validate --dut COM4 --act COM3 --map tools\calibration\com4_detent.json
python tools\torque_rig.py position-backdrive --dut COM4 --act COM3
```

See `docs/TORQUE_CONTROL_VALIDATION.md` for the benchmark procedure and the
measured results on the two test motors.
