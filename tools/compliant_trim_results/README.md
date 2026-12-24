# Compliant position trim bench results (uStepper S32, COM4)

Bench unit: uStepper S32 rev 1.1, unloaded 200 full-step motor, default
0.42 N.m / 1.7 A rating, firmware sketch `tools/compliantTrimBench`.
Telemetry is 100 Hz CSV from the 5 kHz torque loop (`q1`); steady metrics use
the last 2 s of each 5 s target dwell.

## A/B hold test (same firmware, same shaft position, same targets)

Targets: `4.25, 2.1, 0, -4.25, -2.1, 0` deg, compliance limit 40 %, yield band
2 deg, response preset 3. The legacy run selects the old path explicitly:
`l40;y2;T0;b0.15,0.30;v5,10;k8,0,5` (8 %/deg, Kd = 0, Ki = 5, quiet-hold relay).
The new run is default: `l40;y2;g3;T1` (automatic 4.5 %/deg cap, Kd = 0.012,
Ki = 5, precision trim enabled).

| metric (6 targets)            | legacy `T0` | new `T1` |
|-------------------------------|-------------|----------|
| mean \|error mean\| (deg)     | 0.034       | 0.007    |
| RMS error (deg)               | 0.588       | 0.012    |
| max steady error (deg)        | 1.185       | 0.042    |
| position std (deg)            | 0.587       | 0.009    |
| velocity RMS (deg/s)          | 293.5       | 2.52     |
| torque std (% rated)          | 4.74        | 0.15     |
| max steady torque (% rated)   | 9.40        | 2.84     |
| quiet-hold latch toggles      | 16          | 0        |

Settling to within +/-0.05 deg: legacy never; new 0.82-1.87 s after each step
(within +/-0.03 deg: 1.3-4.9 s). Peak torque during the 4.25 deg moves was
6.8 % rated, far below the 40 % compliance cap. Raw files:
`baseline_legacy_ab_raw.csv` / `after_trim_hold_raw.csv`.

A second run with a 20 % compliance limit and response preset 2
(`after_trim_l20_g2_*`) gave the same steady metrics (RMS error 0.012 deg,
position std 0.009 deg, torque std 0.15 %, max torque 2.79 %).

## Freewheel encoder noise

`baseline_noise.csv` / `after_trim_noise.csv`: with outputs off, raw position
toggles about +/-1 count (0.011 deg/count, std ~0.007 deg) and the low-noise
velocity observer peaks at ~3.5-4.3 deg/s. The sensor is not the source of the
~1 deg oscillation.

## Electrical calibration

Before (`baseline_calibration_recorded.csv`): 5 of 10 resets failed with fault 2.
Every failure had `dp ~ +165` counts (+1.8 deg) and `dn ~ +490..+527` counts
(+5.4..5.8 deg): the rotor took the forward +3-full-step branch to the same
-90 deg electrical equilibrium instead of the backward -1-step branch.

After (`after_cal_fix_calibration.csv`): 12 of 12 resets passed. The +90 to -90
transition is now stepped through 45 deg electrical increments, so the rotor
follows the short way; the 0 equilibrium stayed at raw count 19150 on every
reset (no forward walk) and `dp/dn` were typically +165/-164 counts.
