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
stepper.setRatedTorqueCurrent(0.42f, 1.7f); // N.m, A (100% torque)
stepper.setTorque(percent);                 // -100..+100 % of rated torque, 0 = free
stepper.setTorqueLimit(percent);            // safety clamp
stepper.setComplianceTorque(percent);       // max torque in position mode
stepper.setMinCurrent(percent);             // current floor in position/cogging mode
stepper.setPosition(degrees);               // absolute compliant position
stepper.setPositionGains(kp, kd, ki);       // %/deg, %/(deg/s), %/(deg*s)
stepper.setCoggingComp(true/false);
stepper.calibrateCogging();                 // unloaded, blocking
stepper.zeroPosition();
stepper.calibrateEncoder(30);               // run in NORMAL mode only (separate sketch)
```

`moveAngle()`, `moveToAngle()` and `moveSteps()` are routed through the torque
controller in `TORQUE` mode. `getMotorState()` uses a 1 degree position window.

## Build and upload (HID bootloader)

Use the local library profile in each example (`sketch.yaml` points to `../..`):

```powershell
arduino-cli compile --profile s32 --board-options pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic --output-dir build_torque examples/torqueControlTest
arduino-cli upload -p COM3 -b uStepperSTM32Boards:stm32:uStepperSTM32 --board-options pnum=USTEPPER_S32,upload_method=hidMethod,usb=CDCgen,xserial=generic --input-dir build_torque
```

The sketch must call `Serial.begin()` first (the HID auto-reset needs USB CDC).

## Calibration order

1. `examples/encoderCalibrate` (NORMAL mode, unloaded): builds the 512-point
   encoder linearization table and stores it in flash.
2. `examples/torqueControlTest` (TORQUE mode) automatically calibrates the
   electrical zero/direction at boot (holds phase 0, reads the encoder, checks
   the sign with an 8-microstep move).
3. Cogging: send `c` in `torqueControlTest` (unloaded). It moves two revolutions
   forward and back at 25 deg/s and stores a 256-point table over one electrical
   period. Send `o1` to enable compensation; `w-1` flips its sign.

## Serial test protocol (`torqueControlTest`)

```
t<pct> torque | p<deg> position | l<pct> compliance | m<pct> limit | i<pct> min current
k<kp>,<kd>,<ki> gains | o<0|1> cogging | w<scale> cogging scale
c calibrate cogging | z zero position | s status | r MSCNT/MSCURACT
d register dump | g cogging table summary | q<0|1> stream | h help
```

Stream format (50 Hz):
`millis,pos_deg,vel_deg_s,torque_pct,irun,load_angle_deg,rp,cp,mscur_a,mscur_b,mscnt,loop_us`

## Test status (unloaded, 12 V, 1.7 A / 0.42 N.m motor)

- HID upload works without touching reset/boot.
- Fast loop: ~21 us typical at 20 kHz; occasional ~50 us when telemetry SPI reads run.
- Driver registers confirmed: SpreadCycle, MRES=4, intpol=0, no faults.
- Position moves (10 deg) work; P-only control leaves a load-dependent steady-state
  error (add `ki` for tighter hold; default is compliant).
- Torque direction is correct: 10-20 % pulses move the shaft; 50 % moves reliably.
- Encoder linearization calibration completes and persists in flash.
- Cogging calibration completes (~60 s) and produces a ~5 % table; compensation is
  available but its sign/scale still needs validation with the loaded force test.
- **Important observation:** this unloaded motor/setup has a breakaway torque of
  roughly 30-40 % of rated torque. Torque commands below that do not start motion;
  at 50 % it moves. This is stiction/detent, not a control bug. Cogging feed-forward
  can cancel the position-periodic part but not static friction. Check the magnet
  clearance/mounting and motor bearings, and verify the current scaling with the
  Stage B lever test.

## Known limitations / next steps

- Validate absolute torque and the cogging sign/scale with the loaded force test.
- Tune position gains/compliance per application; integral is optional.
- Move telemetry SPI reads out of the ISR if lower fast-loop jitter is required.
- The encoder multi-turn zero can show an offset after the calibration sketches;
  use `z` (zeroPosition) before position tests.
- Store the cogging table in flash if it must survive reboots (currently RAM only;
  calibration must be re-run after power-up).

## Safety

Start with a current-limited supply, low torque limits, and the motor unloaded.
Rated torque is 0.42 N.m; a 10 cm lever gives ~4.2 N at 100 %. The driver reports
overtemperature prewarning/shutdown (`otpw`/`ot` in `DRV_STATUS`) after long
high-current calibration runs; let it cool between long runs.
