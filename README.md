# uStepper S32

The library contains support for driving the stepper S32, reading out encoder data. A few examples are included to show the functionality of the library.
The library is supported and tested with in Arduino IDE 1.8.15.

For more information, visit www.ustepper.com

## Choosing a control mode

| Mode | Use it for | Notes |
|---|---|---|
| `NORMAL` | Simple moves, speed/direction control | Default step/direction motion controller |
| `TORQUE` | Encoder-based position control, torque-limited compliance, direct torque | Recommended for encoder-based control (direct-current vector drive) |
| `DROPIN` | Drop-in StepStick-compatible closed-loop operation | Compatibility feature for existing controller boards |
| `CLOSEDLOOP` | Legacy encoder correction around the TMC ramp generator | Deprecated; new designs should use `TORQUE` with `setPosition()` |

## Example overview

The examples are grouped by purpose:

- `01_Basics` — fixed upload-and-run examples with no serial commands:
  `BasicMove`, `ContinuousRotation`
- `02_Control` — minimal control examples:
  `BasicTorque`, `CompliantPosition`, `EncoderCalibration`
- `03_Applications` — complete application and interface examples:
  `DropIn`, `RC_Position`, `RC_Speed`, `RobotArm`, `GyroBalance`,
  `ModbusSlave`, `ModbusMasterBounce`, `WifiGui`
- `04_Advanced` — tuning, calibration and sensorless/stall features:
  `CompliantPositionTuning`, `TorqueControlTuning`, `CoggingCompensation`,
  `LimitDetection`, `StallGuardIsStalled`, `StallGuardSensitivityCalibration`,
  `EncoderStallDetection`, `EncoderStallSensitivityCalibration`

The legacy `closedLoop` sketch is kept for reference at
`extras/legacy_examples/closedLoop` (outside the Arduino examples menu).
`CLOSEDLOOP` mode still works for compatibility but is deprecated; for new
position-control designs use `CompliantPosition` and `TORQUE` mode.

Torque control documentation: [`docs/TORQUE_CONTROL.md`](docs/TORQUE_CONTROL.md).

Implementation and verification summary: [`docs/WORK_SUMMARY.md`](docs/WORK_SUMMARY.md).

## How to program

**Follow this after completing the installation section further down.**

uStepper S32 boards are programmed with the built-in STM32 HID bootloader, so
uploading works directly from the Arduino IDE without touching the
"boot" and "reset" switches:

 1. Attach the uStepper S32 to your PC and select it under **Tools -> Port**
    (it enumerates as a USB CDC serial port).
 2. Under **Tools -> Upload method** select **"HID Bootloader 2.2"**.
 3. Compile and press **Upload**.

Notes:
 - Your sketch must initialize the USB CDC port (`Serial.begin(...)`) for the
   upload to reset the board into the bootloader automatically. With the
   uStepper STM32 board package `Serial` is the USB CDC port; UART6 is
   available as `Serial6` and UART2 as `Serial2`.
 - If a sketch never initializes USB CDC, uploading still works, but you may
   have to press the **reset** switch once when the upload starts.
 - Boards still running the original ST DFU-only firmware must be provisioned
   with the HID bootloader once. See the `extras/hid_bootloader` folder of the
   [uStepperSTM32Hardware](https://github.com/uStepper/uStepperSTM32Hardware)
   repository for the binary and flashing instructions.
 - Recovery: holding **boot** and pressing **reset** always enters the ST ROM
   DFU bootloader, so a board can be recovered with
   **"STM32CubeProgrammer (DFU)"**.

Older/unprovisioned boards (STM32CubeProgrammer DFU method):
 - Press and hold down the "boot" switch.
 - Press the "reset" switch and release it again and then.
 - Release the "boot" switch.
 - Press upload in the Arduino IDE.

## Installation

Installation is split into two parts - Hardware and Library. Both are required to use the uStepper S32 boards.
A video tutorial walking you through the below steps can be found here: https://youtu.be/CyVZvoLPSM4

### Hardware Installation 

First of you need to install the STM32 CUBE Programmer from here: https://www.st.com/en/development-tools/stm32cubeprog.html

To add hardware support for uStepper in the Arduino IDE (1.8.8+) do the following:
 - Open Arduino
 - Go to "File->preferences"
 - Almost at the bottom there is a field stating: "Additional Boards Manager URLs" insert this url: https://raw.githubusercontent.com/uStepper/uStepperSTM32Hardware/master/package.json
 - Press OK
 - Go to "Tools->Board->Boards Manager..."
 - Go to the bottom (after it has loaded new files) select "uStepper STM32 boards" and press install

You have now added uStepper STM32 hardware support and should be able to select uStepper STM32 boards under tools -> boards.

### Library Installation

To add the uStepper S32 library do the following:
- Open Arduino IDE (Version 1.8.8 or above)
- Go to "Sketch->Include Library->Manage Libraries..."
- Search for "uStepper S32"
- Select "uStepper S32" and press install
- Close Library Manager

## Documentation
The documentation for this library can be found at the following URL: https://ustepper.com/docs/usteppers32/html/index.html

### Modbus Interface Documentation
[Modbus Documentation](./docs/ModbusUtilitiesDocumentation.md)

## Known bugs / limitations

- Drop-in settings (gains, currents, invert) are RAM only; they are not stored across
  power cycles. Set them in the sketch or via the serial CLI for the current session.
- Drop-in PID tuning depends on the mechanical setup; all gains are specified in
  physical units (P in RPM per microstep error, I in 1/s, D in s) and are applied
  at the corrected 1541.85 Hz loop rate. Use the CLI or the sketch to tune them.
- The motor connector orientation is detected by `checkOrientation()` in NORMAL,
  CLOSEDLOOP and DROPIN modes (the library calls it automatically in DROPIN setup).
  In TORQUE mode the electrical sign is derived from the boot calibration instead.
- TORQUE mode: the hardware full-scale current with the shipped AIN divider is about
  1.48 A RMS. A 1.7 A rated motor saturates at ~87 % of rated torque; see
  `docs/TORQUE_CONTROL.md` for how to change the hardware for full rated torque.
- Encoder calibration uses the reserved flash sector 5; the board linker script
  limits application code to sectors 0-4 so calibration can always be saved.

## Change Log
Version 1.5.0 (review branch):
	- Modbus: restored legacy default mode 0, acceleration register unit = rev/s^2,
	  added compliant-position/torque profile (registers 30..69),
	  new ModbusSlaveCompliantPosition example; examples and the uStepper WiFi Shield
	  ESPHome integration use 500000 baud
	- Unified Loop Mode (register 22): 0 open loop, 1 closed loop, 2 compliant
	  position, 3 direct torque, with runtime switching on TORQUE-calibrated firmware;
	  Operation Mode (17) selects Speed, Absolute Angle or Relative Angle (legacy
	  Relative Steps and Direct Torque alias still accepted on the register map)
	- Compliant velocity mode (Operation Mode 1) and fixed one-shot absolute-angle
	  moves/direction consistency in open/closed loop; default max velocity
	  500 RPM and max acceleration 100 rev/s^2 in the Modbus examples
	- Added compliant stop/hold: `stopCompliant()` / `setBrakeMode(COMPLIANTBRAKE)`
	  / Modbus brake mode 3 / one-shot register 23 stops and holds the current
	  position within the compliance torque limit; TORQUE freewheel brake mode 0
	  now releases the outputs; ESPHome adds "Compliant stop" brake option and
	  "Compliant Stop" switch
	- Two-board rig fixes: true electrical calibration fault reason reported when
	  torque boot calibration fails; open/closed-loop angle coordinate re-aligned
	  to torque zero on runtime loop switch (and raw encoder mapping preserved);
	  open/closed direction from electroSign without a mechanical probe; no
	  spurious loop-overrun count on loop-mode re-entry
	- TMC5130 SPI access now masks only the TIM4 priority with BASEPRI, so the
	  500 kbaud Modbus UART is not starved by the 5 kHz torque loop (fixes
	  intermittent missed Modbus frames in TORQUE mode)
	- Modbus command registers accept any non-zero value (ESPHome switches write
	  0xFFFF for ON); profile registers are initialised from the controller state
	- Fixed TIM4 base rate (was 219.8 Hz instead of the configured 1541.85 Hz)
	- Fixed torque current scaling using board sense resistor / AIN reference values
	  (1.48 A full scale instead of the assumed 2.5 A) and added saturation telemetry
	- Rewrote TLE5012B access with Safety Word/CRC/STAT validation, correct MOD_2
	  handling and fixed encoder stall detection units
	- Modbus: register settings applied only on change, validated floats, corrected
	  documentation, configurable Stream port, baud-correct inter-frame timeout
	- Fixed checkOrientation() in DROPIN, semaphore race, velocity reset spike,
	  flash-erase guard in TORQUE mode, fault re-arm and stop() semantics in TORQUE mode
	- Added optional over-temperature derating, loop overrun counter, hold-band
	  speed gates, effective yield band telemetry; removed dead API
	- Reserved flash sector 5 in the board linker script

Version 1.4.1:
	- Removed internal two-motor rig calibration instructions from the user-facing torque-control documentation
	- Clarified single-motor CoggingCompensation usage and build/upload instructions

Version 1.4.0:
	- Reorganized examples into Basics, Control, Applications and Advanced folders
	- Added minimal BasicMove, BasicTorque and CompliantPosition examples
	- Simplified ContinuousRotation and CoggingCompensation; consolidated encoder calibration example
	- Moved legacy closedLoop example to extras/legacy_examples; documented CLOSEDLOOP mode as deprecated
	- Added README control-mode and example overview

Version 1.3.1:
	- Fixed position-mode torque output shutting off after fast external back-driving (runaway supervisor false trip)
	- Added output re-enable/fault visibility to the manual test firmware

Version 1.3.0:
	- Reworked TORQUE mode to TMC5130 direct-current vector control with three-vector electrical calibration
	- Added strict yield-band/plateau compliant position policy with quiet hold band and near-target detent compensation fade-out
	- Added alpha-beta velocity observer, detent table APIs, friction feed-forward options and hold-band tuning
	- Added torque-control test and validation tooling
	- Fixed near-target oscillation and encoder/commutation robustness issues in torque control

Version 1.2.0:
	- Added encoder-based torque and compliant position control (TORQUE mode)
	- Added encoder linearization calibration with flash storage
	- Added motor/response tuning helpers and simplified torque examples
	- Added HID bootloader upload documentation and USB CDC initialization
	- Fixed encoder-to-step conversion for 400 full-step motors

Version 1.1.0:	
	- Added dropin feature (beta version)
	- Added robotarm implementation and example
	- Added additional examples
	- Fixed bugs and minor issues
	
Version 1.0.0:	
	- Initial release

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