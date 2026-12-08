# Torque and compliant position control (uStepper S32)

This branch adds an encoder-based torque/servo mode (`TORQUE`) to the uStepper S32
library. It follows the load-angle control method of Ricci & Meacci,
"Simple Torque Control Method for Hybrid Stepper Motors Implemented in FPGA"
(Electronics 7(10):242, 2018): a fast loop keeps a commanded load angle between
the rotor (measured by the TLE5012B) and the TMC5130 current vector by issuing
STEP/DIR microsteps; torque is set by current magnitude and load angle.

## Hardware path

- TMC5130 is put in STEP/DIR mode (`SD_MODE=1`, `SPI_MODE=1`); SPI is still used
  for configuration and telemetry.
- STEP = PA9, DIR = PA10 (internal board nets, not header pins).
- `MRES=4` (1/16 microstep input), MicroPlyer interpolation off
  (`intpol=0`), SpreadCycle chopper, CoolStep/StallGuard off.
- One electrical revolution = 64 microsteps; 90 electrical degrees = 16 microsteps.
- Encoder: 15-bit absolute over SPI3, 10.24 counts per 1/16 microstep (200-step motor).

## Timers

- TIM4 runs the fast commutation loop at 20 kHz (set with
  `mainTimerSetFrequency()`), ~21 us typical execution.
- The slow torque/position loop runs every 20th fast cycle (1 kHz) inside the
  same ISR. It writes IRUN over SPI2 and reads `MSCNT`/`MSCURACT` at 10 Hz for
  telemetry.

## API

```cpp
stepper.setup(TORQUE, 200);
stepper.setMotorParameters(0.42f, 1.7f, 200); // N.m, A, full steps/rev
stepper.setResponse(3);                     // 1 soft .. 5 stiff
stepper.setRatedTorqueCurrent(0.42f, 1.7f); // N.m, A (100% torque)
stepper.setTorque(percent);                 // -100..+100 % of rated torque, 0 = free
stepper.setTorqueLimit(percent);            // safety clamp
stepper.setComplianceTorque(percent);       // max torque in position mode
stepper.setMinCurrent(percent);             // current floor in position/cogging mode
stepper.setPosition(degrees);               // absolute compliant position
stepper.setPositionGains(kp, kd, ki);       // %/deg, %/(deg/s), %/(deg*s)
stepper.setCoggingComp(true/false);
stepper.setStictionKick(percent, milliseconds); // optional return assist
stepper.setFrictionComp(percent);               // continuous stiction compensation
stepper.calibrateCogging();                 // unloaded, blocking
stepper.zeroPosition();
stepper.calibrateEncoder(30);               // run in NORMAL mode only (separate sketch)
```

`moveAngle()`, `moveToAngle()` and `moveSteps()` are routed through the torque
controller in `TORQUE` mode. `getMotorState()` uses a 1 degree position window.

## Motor and response presets

`setMotorParameters(ratedTorqueNm, ratedCurrentA, fullSteps)` makes the same
code work for other motors:

- `ratedTorqueNm` / `ratedCurrentA` scale the `-100..+100 %` torque command
  (100 % = this motor's rated torque).
- The driver current is set from `ratedCurrentA` (uStepper S32 full scale
  2.5 A), so a 1.0 A motor gets IRUN 12 instead of 21.
- `fullSteps` is 200 for 1.8 deg motors and 400 for 0.9 deg motors. Changing it
  after `setup()` also updates the electrical angle, step conversions and the
  position-loop velocity limits.

`setResponse(level)` picks a gain preset (percent of rated torque):

| level | Kp %/deg | Ki %/(deg*s) | feel |
|---|---|---|---|
| 1 | 8 | 0.5 | soft; use a lower `l` for a softer hold |
| 2 | 9 | 0.5 | |
| 3 | 10 | 0.5 | default for the shop NEMA17 |
| 4 | 12 | 0.6 | stiffer, faster return |
| 5 | 14 | 0.7 | stiffest; watch for overshoot on low-inertia loads |

Kd stays off in the presets. A stronger motor produces more torque for the same
percentage, so try a *lower* level; a heavier rotor may want a higher level.
Exact gains remain available with `setPositionGains(kp, kd, ki)` for advanced
use (the `tools/torqueControlTest` harness exposes them as `k`).


## Spring/damper behavior

Compliant position mode is already a spring/damper:

```
torque = Kp * (reference - position) - Kd * velocity + Ki * integral
```

clamped to the compliance torque limit. `Kp` is the spring stiffness, `Kd` the
damping, and `Ki` removes the friction deadband so the shaft returns to the
reference instead of stopping where `Kp*error` equals friction.

Recommended default for the 0.42 N.m motor (unloaded/lightly loaded):

```
l100                # maximum restoring torque (lower for a softer hold)
g3                  # response preset 3: Kp=10 %/deg, Kd off, Ki=0.5 (10 % cap)
p0
```

- `l` is a **cap**, not a constant torque. The spring torque is `Kp * error`;
  with `Kp=10`, a 5 deg push gives 50 % and a 10 deg push gives 100 %. This is
  why a small push can still stick at a high detent even with `l100`: the
  spring is only applying `Kp*error`, not the full limit.
- Linear range: `error < l/Kp` (with `l100/Kp10`, about 10 deg); beyond that the
  spring saturates at `l` and yields.
- `Kd` is off by default: the 0.011 deg encoder and low rotor inertia made a
  derivative term noisy and oscillatory. The motor's friction/detents provide
  the damping. Advanced users can set a small `kd` (e.g. 0.5) if needed.
- If a small push still sticks: push a little further (more error gives more
  torque), raise the internal stiffness, or use the advanced short friction
  pulse/kick (`f`/`j`) with a short duration. Raising `l` alone only helps
  beyond `l/Kp` error.
- The user-facing example keeps the main commands `p`, `l`, `z`, `t0`, `s`,
  `h`, plus `m<steps>,<torqueNm>,<currentA>` for the motor and `g<1..5>` for
  the response preset. An advanced `k<kp>,<ki>` sets exact gains (Kd off).
- **Stuck points** vary with shaft angle because the detent torque varies. A
  spring that returns at most angles can still stick at the worst detents.
  The advanced friction pulse (`f`) is off by default because continuous high
  torque caused run-off on this low-inertia motor; use it only with a short
  duration (e.g. `f15,2`) and the fast-velocity cutoff.
- **Automatic stall pulse:** when the position loop is saturated at the
  compliance limit and the shaft is stationary with a position error, the
  controller applies a 50 % torque pulse for 20 ms in the error direction,
  repeated after about 200 ms. This is the same perturbation as a short direct
  torque pulse and breaks the worst detents, including the points that used to
  sit at 100 % torque without moving.
- The electrical-offset calibration now moves the rotor slowly (1 ms per
  microstep). A fast 32-step burst was too fast for the rotor to follow and
  produced false calibration failures.


## Examples

| Example | What it demonstrates |
|---|---|
| `examples/torqueMode` | direct torque command over serial (`t<pct>`, `m<pct>`, `M<steps>,<torque>,<current>`) |
| `examples/compliantPosition` | compliant position hold (`p/l/m/g/k`): push the shaft, it yields at the torque limit and returns |
| `examples/coggingCompensation` | cogging calibration and on/off/sign comparison (`c/o/w/m/r/g`) |
| `examples/encoderCalibrate` | encoder linearization calibration and flash storage (run in `NORMAL` mode) |
| `tools/torqueControlTest` | advanced test harness (not a getting-started example) with streaming telemetry |

`tools/torque_serial.py` is a small host helper for the test harness.

## Build and upload (HID bootloader)

Install this library in the Arduino libraries folder (or point Arduino CLI at
it) and compile normally:

```powershell
arduino-cli compile -b uStepperSTM32Boards:stm32:uStepperSTM32 --board-options pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic --output-dir build_torque tools/torqueControlTest
arduino-cli upload -p COM3 -b uStepperSTM32Boards:stm32:uStepperSTM32 --board-options pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic --input-dir build_torque
```

The sketch must call `Serial.begin()` first (the HID auto-reset needs USB CDC).

## Calibration order

1. `examples/encoderCalibrate` (NORMAL mode, unloaded): builds the 512-point
   encoder linearization table and stores it in flash.
2. `tools/torqueControlTest` (TORQUE mode) automatically calibrates the
   electrical zero/direction at boot (holds phase 0, reads the encoder, checks
   the sign with an 8-microstep move).
3. Cogging: send `c` in `torqueControlTest` (unloaded). It moves two revolutions
   forward and back at 25 deg/s and stores a 256-point table over one electrical
   period. Send `o1` to enable compensation; `w-1` flips its sign.

## Serial test protocol (`torqueControlTest`)

```
t<pct> torque | p<deg> position | l<pct> compliance | m<pct> limit | i<pct> min current
k<kp>,<kd>,<ki> gains | o<0|1> cogging | w<scale> cogging scale
v<fullsteps/s> max velocity | a<fullsteps/s^2> max acceleration
j<kick%>,<ms> stiction-break assist (0 = off)
f<pct> continuous friction compensation (0 = off)
c calibrate cogging | z zero position | s status | r MSCNT/MSCURACT
d register dump | g cogging table summary | q<0|1> stream | h help
```

Stream format (50 Hz):
`millis,pos_deg,vel_deg_s,torque_pct,irun,load_angle_deg,rp,cp,mscur_a,mscur_b,mscnt,loop_us`

## Test status (unloaded, 12 V, 1.7 A / 0.42 N.m motor)

- HID upload works without touching reset/boot.
- Fast loop: ~21 us typical at 20 kHz; occasional ~50 us when telemetry SPI reads run.
- Driver registers confirmed: SpreadCycle, MRES=4, intpol=0, no real faults.
- Position moves (10 deg) work; P-only control leaves a load-dependent steady-state
  error (add `ki` for tighter hold; default is compliant).
- Speed vs torque (unloaded, cogging comp on during the sweep): monotonic, then
  saturates at ~1250 deg/s (~208 rpm) at 12 V:
  10 %: 890 deg/s, 20 %: 1146, 30 %: 1194, 40 %: 1260, 50-80 %: ~1250.
- Encoder linearization calibration completes and persists in flash.
- Cogging calibration completes (~60 s) and produces a ~10 % table (run-to-run
  Â±5-18 %). The felt difference between `o0`/`o1` is small on this motor; `w-1`
  was slightly better. Treat cogging compensation as experimental.
- **Compliance finding:** with `l10` (10 % = 0.042 N.m) the shaft yields to a
  hand/weight load but does not return after release, because the restoring
  torque is below the static friction. `l20`/`l40` return normally. This is
  physically correct for a torque-limited position loop: the limit must exceed
  the return breakaway. For this motor use a compliance limit of at least
  ~20-30 % for compliant hold/return.
- **Optional stiction-break assist** (`j<kick%>,<ms>`, off by default): when the
  position loop is saturated at the compliance limit, the shaft is stationary
  and a position error remains, it briefly allows more torque (capped by the
  safety torque limit) to break stiction, then returns to the compliance limit.
  Measured at `l10` with a 5 deg move: no kick â†’ 0.4 deg (stalled);
  `j20,100` â†’ 3.8 deg; `j40,200` â†’ 5.5 deg (slight overshoot). Use ~20-30 % /
  100 ms for a gentle return assist, or keep the compliance limit at 20 %+ for
  strict torque limiting.
- **Breakaway:** this unloaded motor/setup has a static breakaway of roughly
  15-40 % of rated depending on angle; low torque commands can hold but not
  start or return. Cogging feed-forward can cancel the position-periodic part
  but not static friction.

`DRV_STATUS` decoding (TMC5130): bits 0-9 `SG_RESULT` (load, 0 = stall);
bit 15 `fsactive`; bit 24 `stallguard`; bit 25 `ot`; bit 26 `otpw`;
bit 27 `s2ga`; bit 28 `s2gb`; bit 29 `ola`; bit 30 `olb`; bit 31 `stst`.
`ola`/`olb` are informational and can false-trigger at standstill.

## Known limitations / next steps

- Compliance limits below the return breakaway cannot bring the shaft back.
  Use a higher limit or implement the optional stiction-kick.
- Cogging compensation is experimental; the table is noisy and the effect is
  small. Validate by hand/backdrive before relying on it.
- Tune position gains/compliance per application; integral is optional.
- Move telemetry SPI reads out of the ISR if lower fast-loop jitter is required.
- The encoder multi-turn zero can show an offset after the calibration sketches;
  use `z` (zeroPosition) before position tests.
- Store the cogging table in flash if it must survive reboots (currently RAM only;
  calibration must be re-run after flashing/power-up).

## Safety

Start with a current-limited supply, low torque limits, and the motor unloaded.
Rated torque is 0.42 N.m; a 10 cm lever gives ~4.2 N at 100 %. Long high-current
runs heat the driver; let it cool and watch `otpw`/`ot` (bits 26/25).
