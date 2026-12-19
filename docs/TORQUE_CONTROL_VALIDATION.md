> **Validation note (review 1.5.0):** the measurements below were collected with
> firmware 1.3.1, whose torque current scale assumed a 2.5 A full scale. The
> current scaling was corrected to the board's real 1.481 A full scale and the
> effective yield band / saturation flags were made observable. Percent-of-rated
> figures need re-measurement with the 1.5.0 firmware.

# Torque control validation report (uStepper S32, two-board rig COM3/COM4)

Firmware: uStepperS32 1.3.1 torque-control update (developed on
`bugfix/torquecontrol`, based on `master` `e2fe4aa`). Hardware: two uStepper
S32 boards, 12 V supply, 200-step 0.42 N.m / 1.7 A motors, coupled 1:1 on a
test stand.

## Revision 3 — fast external forcing protection fix (1.3.1)

Reported symptom: very quickly forcing the motor out of position made it feel
freewheeled with no torque, requiring a board reset.

Cause: the position loop's runaway supervisor treated `|velocity| > 2000 deg/s`
for 10 ms as a commutation runaway and called `tripOutputs(8)`, which latched
`running=false`, zeroed the current and disabled the driver until reset. Fast
manual forcing easily exceeds that speed; a real powered commutation fault is
limited to a much lower speed by back-EMF. The latched state was reproduced on
COM4 (position frozen, zero current/torque, fault bit set).

Fix:
- Runaway shutdown no longer applies in position mode. External forcing is a
  normal condition; the driver keeps regulating the current vector from the
  measured rotor angle at every 5 kHz tick.
- Torque-only mode retains a generous runaway guard (5000 deg/s for 200 ms)
  for genuinely out-of-control bench runs.
- `enableOutputs()` now restarts the controller from the current rotor angle
  and clears fault bits; the manual test firmware reports `fault=`/`out=` and
  accepts `e` to re-enable outputs.
- Re-tested COM4 standalone (200-step motor, 40 %, Kp=6/Ki=5, detent comp on,
  quiet hold band): target sequence +10, -5, +6, -8, +2, -12, +1.5, +8, 0
  showed settled jitter 0.02–0.09 deg, worst final error 0.442 deg, quiet
  latches with 0 A, `fault=0`, `out=1`; no output shutdown.

## Revision 2 — near-target stability fix

The first implementation was **not acceptable** around the target: it could
exhibit standstill vibration/limit cycling, and the supplied manual test
firmware had the detent table active at full strength even near the target.
The following changes were made:

1. **Lower loop gain.** Automatic stiffness cap reduced from 20 to 8 %/deg;
   the manual test uses Kp = 6 %/deg. High Kp excited a high-frequency mode
   (measured ~100–125 Hz when active damping/friction feed-forward was tried).
2. **Velocity observer.** Replaced the noisy short-window derivative with an
   alpha-beta position/velocity observer (no differentiation of one quantized
   sample). Streamed velocity noise at standstill dropped from several deg/s
   to ~0.7 deg/s median. Derivative gain Kd is zero by default.
3. **Quiet hold band with hysteresis.** Inside the band (0.18 full step enter,
   0.27 full step exit by default; 0.25/0.50 deg equivalent for the manual
   test: 0.35/0.50 deg) drive and integrator are set to zero. The rotor rests
   on static friction; no current is applied and no dither/hum is generated.
   Outside the exit band, control resumes. This terminates stick-slip and
   integral wind-up once the shaft reaches the target zone.
4. **Integral conditioning.** Default presets use Ki = 2/3.5/5/6.5/8
   %/(deg*s) (manual test 5); integration is frozen while |velocity| > 5 deg/s
   and while inside the hold band, and is zeroed on latch. The integral cap is
   15 % rated torque. It brings the shaft into the hold band without pumping
   a continuous limit cycle. Continuous Coulomb feed-forward (`setStictionComp`)
   remains available for experiments but is disabled by default; it is a
   discontinuous relay and caused chatter when active without damping.
5. **Compensation fades out near the reference.** The detent table is applied
   at full strength on the constant-torque plateau (outside the yield band),
   but is smoothly faded to zero inside the yield band (smoothstep vs error/y).
   Previously a 40 %-calibrated table injected up to ~14 % rated torque even
   at small errors, which by itself destabilized the target zone.
6. **Three-vector electrical calibration.** Startup now checks fixed stator
   vectors at 0°, +90° and -90° electrical and requires opposite-signed,
   comparable movements. A stuck/ambiguous rotor refuses TORQUE mode instead
   of risking wrong commutation (observed as runaway before this check).

### Measured near-target behaviour (current manual firmware on COM4)

Coupled rig with COM3 freewheeled, 200-step motors, strict limit 40 %,
Kp=6, Ki=5, Kd=0, yield band 2 deg configured (effective plateau onset
T_limit/Kp = 6.67 deg), hold band 0.35/0.50 deg, COM4 detent table enabled.

Target sequence (deg): +10, -5, +6, -8, +2, -12, +1.5, +8, 0. Each move was a
displacement of up to ~20 deg (so the constant-torque plateau was exercised
and the shaft returned toward the target). 200 Hz streaming, window 1.5–2.5 s
after each command:

- Position peak-to-peak in the settle window: **0.022–0.098 deg** (quiet
  encoder-only jitter), no sustained oscillation or audible/vibration drive.
- Worst absolute final error: **0.435 deg** (within 1/4 full step = 0.45 deg;
  requirement <= 0.90 deg).
- Most moves latched into the quiet hold band with net torque and coil current
  zero. A few targets remained stable at 0.4 deg error with small integral trim
  still active at 2.5 s; long dwell checks (up to 20 s) showed either latching
  or stable micro-slip within <0.1 deg position range, not oscillation.
- Slip events during return from the plateau were damped by friction and
  captured by the quiet hold band; transient peak velocities up to several
  hundred deg/s occur only during the commanded travel, not at rest.

**Coupled-rig caveat:** the freewheeled second motor still adds its own
passive detent and Coulomb friction through the coupling. At some absolute
shaft angles the combined breakaway torque was measured above the 40 % limit
(stuck with 40–43 % command even though coil current was applied). This is a
physical load limit of the coupled stand, not controller vibration; the
standalone motor (or decoupled COM4) is the valid manual test configuration and
removes that extra load. This revision intentionally favours stability and quiet
hold over forcing motion beyond the available torque.

## Earlier validation (superseded in part)

### Torque-mode detent-order compensation

Measured with DUT in constant torque mode (+40 %) and the other motor in
position mode sweeping a half-revolution arc, 200 Hz streaming, harmonic fit vs
the DUT's absolute encoder angle. Tables in `tools/calibration/`.

| DUT | harmonic | off amplitude (deg twist) | on amplitude (deg twist) | reduction |
|---|---|---|---|---|
| COM4 | 200/rev | 0.0505 | 0.0164 | 67.6 % |
| | 400/rev | 0.0086 | 0.0081 | 5.6 % |
| | 600/rev | 0.0127 | 0.0122 | 3.6 % |
| | 800/rev | 0.0082 | 0.0054 | 34.1 % |
| COM3 | 200/rev | 0.0254 | 0.0157 | 38.3 % |
| | 400/rev | 0.0291 | 0.0233 | 20.1 % |
| | 600/rev | 0.0170 | 0.0077 | 54.6 % |
| | 800/rev | 0.0039 | 0.0025 | 36.8 % |

Total twist std is dominated by low-order encoder/coupling tare and friction
(COM4 ~0.30 deg, COM3 ~0.24 deg) rather than detent-order ripple. Absolute
N.m is nominal using the in-situ coupling stiffness (~0.45–0.5 Nm/deg) and
rated torque; no calibrated torque transducer was available. The torque-mode
control path is unchanged by the Revision 2 position-loop fixes (the table is
still full-strength in torque-only mode), but the complete validation suite was
not repeated after Revision 2.

### Strict torque limit

- Position plateau backdrive with 40 % compliance limit: DUT net torque command
  exactly +40.00 % / -40.00 % over 1295/1291 (COM4) and 1245/1286 (COM3)
  plateau samples; max |net| = 40.00 % over the trajectory.
- Global limit test: `m30` with `t80` gives net = act = 30.00 % on both boards;
  position mode with `m30` never exceeded 30 %.

### Timing and notes

- Fast loop 5 kHz (200 us period), typical 20–80 us, worst 186 us including
  periodic driver status read.
- Compensation tables are in RAM only (reload/recalibrate after reset). The
  manual test firmware embeds the COM4 table in flash as a compile-time array.
- The COM4 board was migrated to the standard uStepper S32 HID bootloader; both
  boards accept touchless upload.
- Bench validation and rig calibration data were collected on the coupled test
  stand; individual-motor standalone feel was reported by the project owner.
