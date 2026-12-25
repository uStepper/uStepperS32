# uStepper S32

The uStepper S32 library provides step/direction, closed-loop, drop-in and
encoder-based torque/compliant position control for the uStepper S32 board
(STM32F401 + TMC5130A + TLE5012B), with 23 examples, a 128-register Modbus RTU
profile (version 2) and integration with the uStepper S32 WiFi Shield.
Tested with Arduino IDE 1.8.15 or newer.

**[uStepper S32 Technical Manual](https://ustepper.com/docs/usteppers32/html/index.html)** ·
[Getting started](https://ustepper.com/docs/usteppers32/html/getting-started/index.html) ·
[API reference](https://ustepper.com/docs/usteppers32/html/reference/api/index.html) ·
[Example gallery](https://ustepper.com/docs/usteppers32/html/reference/examples/index.html)

## Documentation

The [uStepper S32 Technical Manual](https://ustepper.com/docs/usteppers32/html/index.html)
is the single home for concepts, how-to guides, the complete API reference,
the torque controller detail and the Modbus register map. It has full-text
search and a dark mode.

| I want to… | Read |
|---|---|
| Install the board package and run my first sketch | [Getting started](https://ustepper.com/docs/usteppers32/html/getting-started/index.html) · [Your first sketch](https://ustepper.com/docs/usteppers32/html/getting-started/first-sketch.html) |
| Understand how the board and control modes work | [Concepts](https://ustepper.com/docs/usteppers32/html/concepts/index.html) · [Control modes](https://ustepper.com/docs/usteppers32/html/concepts/control-modes.html) |
| Move the motor, change speed or microstepping | [Move the motor](https://ustepper.com/docs/usteppers32/html/guides/move-motor.html) · [Motion & units](https://ustepper.com/docs/usteppers32/html/concepts/motion-and-units.html) |
| Hold a position compliantly and tune the response | [Compliant position](https://ustepper.com/docs/usteppers32/html/concepts/compliant-position.html) · [Tune compliant position](https://ustepper.com/docs/usteppers32/html/guides/compliant-position.html) |
| Apply a direct torque command | [Direct torque](https://ustepper.com/docs/usteppers32/html/concepts/direct-torque.html) · [Apply direct torque](https://ustepper.com/docs/usteppers32/html/guides/direct-torque.html) |
| Read the encoder, calibrate it or detect stalls | [Encoder & closed loop](https://ustepper.com/docs/usteppers32/html/concepts/closed-loop.html) · [Read feedback & detect stalls](https://ustepper.com/docs/usteppers32/html/guides/feedback-and-stalls.html) |
| Reduce cogging / detent torque | [Compensate cogging](https://ustepper.com/docs/usteppers32/html/guides/cogging-compensation.html) |
| Use Modbus RTU, the WiFi Shield or Home Assistant | [Control over Modbus](https://ustepper.com/docs/usteppers32/html/guides/modbus.html) · [Modbus register map](https://ustepper.com/docs/usteppers32/html/reference/modbus-registers.html) |
| Look up an API method, unit or fault code | [API reference](https://ustepper.com/docs/usteppers32/html/reference/api/index.html) · [Constants, units & fault codes](https://ustepper.com/docs/usteppers32/html/reference/constants-and-codes.html) |
| Understand current scaling, calibration and timing | [Torque controller in detail](https://ustepper.com/docs/usteppers32/html/reference/torque-control.html) |
| Browse complete, runnable sketches | [Example gallery](https://ustepper.com/docs/usteppers32/html/reference/examples/index.html) |
| Fix an upload, calibration or Modbus problem | [Troubleshooting](https://ustepper.com/docs/usteppers32/html/troubleshooting.html) |
| See what changed in a release | [Release notes](https://ustepper.com/docs/usteppers32/html/releases.html) |

The detailed references [`docs/TorqueControlDocumentation.md`](docs/TorqueControlDocumentation.md)
and [`docs/ModbusUtilitiesDocumentation.md`](docs/ModbusUtilitiesDocumentation.md)
are also published in the manual as [Torque controller in detail](https://ustepper.com/docs/usteppers32/html/reference/torque-control.html)
and [Modbus register map](https://ustepper.com/docs/usteppers32/html/reference/modbus-registers.html).
The manual is generated from the library headers and example sketches.

## Quick start

The [Getting started guide](https://ustepper.com/docs/usteppers32/html/getting-started/index.html)
covers installation, the HID bootloader, recovery and a line-by-line first
sketch.

1. In Arduino IDE, open **File → Preferences** and add this URL to
   **Additional Boards Manager URLs**:
   `https://raw.githubusercontent.com/uStepper/uStepperSTM32Hardware/master/package.json`
2. Open **Tools → Board → Boards Manager**, install **uStepper STM32 boards**,
   then select **uStepper S32** as the board and **HID Bootloader 2.2** as the
   upload method.
3. Open **Sketch → Include Library → Manage Libraries…**, search for
   **uStepper S32** and install it (or use this repository as the library).
4. Upload an example from **File → Examples → uStepperS32**, starting with
   `01_Basics → BasicMove`. Connect a motor and supply, select the USB CDC
   port under **Tools → Port**, and open the Serial Monitor at **115200 baud**.

A minimal sketch:

```cpp
#include <UstepperS32.h>

UstepperS32 stepper;

void setup() {
  Serial.begin(115200);        // USB CDC; required for the touchless HID upload
  stepper.setup(NORMAL, 200);  // NORMAL mode, 200 full steps per revolution
  stepper.moveAngle(90.0f);    // relative move; returns immediately
}

void loop() {}
```

Notes:

- Your sketch must call `Serial.begin(...)` for the automatic upload reset.
  With the uStepper STM32 board package `Serial` is USB CDC, `Serial2` is UART2
  (used for Modbus in the examples) and `Serial6` is UART6.
- If a sketch does not initialise USB CDC, press **reset** once when the upload
  starts.
- Recovery: hold **boot** and press **reset** to enter the ST ROM DFU
  bootloader, then flash with STM32CubeProgrammer. Boards still running the
  original ST DFU-only firmware need the HID bootloader provisioned once; see
  `extras/hid_bootloader` in
  [uStepperSTM32Hardware](https://github.com/uStepper/uStepperSTM32Hardware).
- A video tutorial of the installation is available at
  <https://youtu.be/CyVZvoLPSM4>.

## Choosing a control mode

The mode passed to `setup(mode, fullSteps)` decides what drives the motor.
Runtime loop switching (`LOOP_OPEN`, `LOOP_CLOSED`, `LOOP_COMPLIANT`,
`LOOP_DIRECT_TORQUE`) is available from sketches that boot in `TORQUE` mode
and pass the boot calibration.

| Mode | Use it for | Notes |
|---|---|---|
| [`NORMAL`](https://ustepper.com/docs/usteppers32/html/concepts/control-modes.html) | Simple moves, speed and direction control | Default step/direction motion controller (TMC5130 ramp generator, open loop) |
| [`TORQUE`](https://ustepper.com/docs/usteppers32/html/concepts/compliant-position.html) | Encoder-based position control, torque-limited compliance, direct torque | Recommended for encoder-based control (direct-current vector drive at 5 kHz). The shaft must be free at reset for electrical-angle calibration |
| [`DROPIN`](https://ustepper.com/docs/usteppers32/html/guides/drop-in.html) | Drop-in StepStick-compatible closed-loop operation | Compatibility mode for existing controller boards; external STEP/DIR/ENABLE drive the motion, settings are RAM-only |
| [`CLOSEDLOOP`](https://ustepper.com/docs/usteppers32/html/concepts/closed-loop.html) | Legacy encoder correction around the TMC ramp generator | Deprecated; new designs should use `TORQUE` with `setPosition()` |

## Modbus RTU profile

The Modbus RTU slave exposes 128 holding registers (profile version 2).
Registers 0-69 cover status, motion commands, the compliant-position/torque
profile and telemetry with the legacy behaviour preserved. Registers 70-127
add capability/profile discovery, live target streaming with a watchdog,
buffered trajectory playback, local S32 inputs on D0/D1/D7/D8 and non-blocking
StallGuard homing (registers 80-87). The uStepper S32 WiFi Shield unified
firmware uses this profile at 500000 baud; see
[`docs/ModbusUtilitiesDocumentation.md`](docs/ModbusUtilitiesDocumentation.md)
and the technical manual for the full register map.

## Repository layout

| Path | Contents |
|---|---|
| `src/` | Arduino library sources (`UstepperS32`, `TorqueController`, TMC5130/TLE5012B drivers, Modbus, drop-in, HAL) |
| `examples/` | Runnable sketches grouped by purpose (see below and the [example gallery](https://ustepper.com/docs/usteppers32/html/reference/examples/index.html)) |
| `extras/` | Legacy examples (`extras/legacy_examples/closedLoop`), hardware sources, history and `changeLog.txt` |
| `Schematics.PDF`, `STM32F401.*` | Board schematics, MCU definition and SVD reference files |

Examples are grouped the same way as the Arduino **File → Examples → uStepperS32**
menu:

- `01_Basics` — fixed upload-and-run sketches with no serial commands:
  `BasicMove`, `ContinuousRotation`, `Microstepping`
- `02_Control` — minimal control examples: `BasicTorque`,
  `CompliantPosition`, `EncoderCalibration`
- `03_Applications` — complete application and interface examples: `DropIn`,
  `RC_Position`, `RC_Speed`, `RobotArm`, `GyroBalance`, `ModbusSlave`,
  `ModbusSlaveCompliantPosition`, `ModbusMasterBounce`, `WifiGui`
- `04_Advanced` — tuning, calibration and sensorless/stall features:
  `CompliantPositionTuning`, `TorqueControlTuning`, `CoggingCompensation`,
  `LimitDetection`, `StallGuardIsStalled`, `StallGuardSensitivityCalibration`,
  `EncoderStallDetection`, `EncoderStallSensitivityCalibration`

## Known limitations

- **Microstepping limits the TMC5130 ramp:** AMAX/DMAX are 16-bit, so the
  maximum acceleration depends on the microstepping resolution. The setters
  clamp and return `false`; use the getters to read the applied values. See
  [Speed, acceleration & microstepping](https://ustepper.com/docs/usteppers32/html/guides/speed-and-limits.html).
- **TORQUE current ceiling:** with the shipped AIN divider the driver full-scale
  current is about **1.481 A RMS**. A 1.7 A rated motor saturates around 87 % of
  rated torque; see
  [Torque controller in detail](https://ustepper.com/docs/usteppers32/html/reference/torque-control.html#hardware-path-and-current-scaling)
  for the hardware options.
- **Drop-in settings are RAM-only:** gains, currents, invert and external step
  size are set in the sketch or via the CLI and are lost on reset. Gains use
  physical units (P in RPM per microstep error, I in 1/s, D in s) at the
  1541.85 Hz loop rate.
- **RAM-only tuning and tables:** the cogging compensation table (2048 entries)
  and torque profile settings are recreated at boot; only the encoder
  linearisation record is stored in flash.
- **Flash sector 5 is reserved** for the encoder calibration record. The board
  linker script limits application code to sectors 0–4 so calibration can
  always be saved.
- **`CLOSEDLOOP` is deprecated** for new designs; prefer `TORQUE` mode with
  `setPosition()`.

More detail and recovery steps are in the manual's
[Troubleshooting](https://ustepper.com/docs/usteppers32/html/troubleshooting.html)
and [Known limitations](https://ustepper.com/docs/usteppers32/html/troubleshooting.html#known-limitations).

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for the full version history, or the manual's
[Release notes](https://ustepper.com/docs/usteppers32/html/releases.html) for
highlights and 1.6.0 upgrade notes.

## License

<a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png" /></a><br /><span xmlns:dct="http://purl.org/dc/terms/" property="dct:title">uStepper</span> by <a xmlns:cc="http://creativecommons.org/ns#" href="www.ustepper.com" property="cc:attributionName" rel="cc:attributionURL">ON Development</a> is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/">Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License</a>.

## Modbus RTU Library License Terms

The library for the Modbus RTU is duplicated from another source with the following license terms:

Copyright (c) 2015, André Sarmento Barbosa
              2017, Alexander Emelianov (a.m.emelianov@gmail.com)
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this
list of conditions and the following disclaimer in the documentation and/or other
materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors may
be used to endorse or promote products derived from this software without
specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
