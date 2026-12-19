# Modbus Register Description for uStepper S32

## Connection

On uStepper S32 the Modbus interface is predefined to Serial2 (pins D4/D5, PA2/PA3,
3.3 V TTL). An RS-485 transceiver is required to run a real Modbus RTU bus; one
option is the uStepper S32 WiFi shield, which embeds an RS-485 interface. The
library can also be pointed at any other `Stream` (for example USB CDC `Serial`
or Serial6) with the optional `port` argument:

```cpp
stepper.modbus.modbusEnable(&stepper, 1, 500000);            // Serial2 (default)
stepper.modbus.modbusEnable(&stepper, 1, 115200, &Serial);   // custom Stream*
```

When a custom port is passed the sketch must call `port.begin(baud)` itself.
`modbusEnable()` configures the inter-frame timeout for the selected baud rate.

## Communication Parameters

- **Protocol**: Modbus RTU (slave)
- **Baud Rate**: configurable (set in `modbusEnable()`; examples use 500000)
- **Data Bits**: 8
- **Parity**: None
- **Stop Bits**: 1
- **Slave ID**: configurable (set in `modbusEnable()`)
- **Function codes**: 03 (Read Holding Registers), 06 (Write Single Register),
  16 (Write Multiple Registers)

## Data Encoding

- **32-bit floats** are stored in two consecutive 16-bit holding registers in
  **little-endian word order**: the **low word is at the lower address**, the
  **high word at address + 1**. (Example: Target Angle at registers 8 and 9:
  register 8 = low 16 bits, register 9 = high 16 bits.)
- Integer values are stored in a single 16-bit holding register.
- Float values are validated (NaN/Inf and out-of-range values are ignored).

## Sensor / Status Registers (read)

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Encoder Angle | 0 and 1 | float32 | Degrees | Cumulative angle moved (multi-turn, signed, not wrapped to 0..360). |
| Driver RPM | 2 and 3 | float32 | RPM | Driver target/actual velocity (sign = direction). Updated at 50 Hz. |
| Encoder RPM | 4 and 5 | float32 | RPM | Encoder velocity estimate (sign = direction). |
| Motor State | 6 | uint16 | - | **0 = target position reached, 1 = moving / not reached** (value of `getMotorState(POSITION_REACHED)`). Updated at 50 Hz. |
| Stall Status | 7 | uint16 | - | 1 = stalled (only meaningful when StallGuard is enabled by the sketch; otherwise 0). Updated at 50 Hz. |

## Command / Configuration Registers

**Configuration registers are applied only when their value changes** (write a new
value once). A plain `ModbusSlave` sketch therefore runs with its setup()
defaults until a master writes something.

| Name | Address | Format | Unit | Description |
|---|---|---|---|---|
| Target Angle | 8 and 9 | float32 | Degrees | Absolute target for **Operation Mode 0** (`moveToAngle`). |
| Target RPM | 10 and 11 | float32 | RPM | Target speed for **Operation Mode 1** (`setRPM`). |
| Steps to Move | 12 and 13 | float32 | Microsteps | Relative move for **Operation Mode 2** (`moveSteps`). Register pair is cleared when the move completes or times out (10 s). |
| Relative Angle | 14 and 15 | float32 | Degrees | Relative move for **Operation Mode 3** (`moveAngle`). Register pair is cleared when the move completes or times out (10 s). |
| Brake Mode | 16 | uint16 | - | 0 = freewheel brake (no standstill current), 1 = cool brake (low-side short), 2 = hard brake. Values > 2 are ignored. Ignored in TORQUE mode. |
| Operation Mode | 17 | uint16 | - | 0 = moveToAngle, 1 = setRPM, 2 = moveSteps, 3 = moveAngle. Default `0xFFFF` = no motion command. Values > 3 are ignored (no motion). Writing the mode does not by itself trigger a command-mode move; write the command registers after selecting the mode. |
| Max Acceleration | 18 and 19 | float32 | RPM/s | Converts internally to `fullsteps/s^2` using the configured full steps/rev. |
| Max Velocity | 20 and 21 | float32 | RPM | Converts internally to `fullsteps/s` using the configured full steps/rev. Applies to position moves; Mode 1 (`setRPM`) commands its exact velocity by design. |
| Loop Mode | 22 | uint16 | - | 0 = open loop (`NORMAL`), 1 = closed loop (`CLOSEDLOOP`, encoder feedback). Applied on change; only writable when the sketch was set up in `NORMAL` or `CLOSEDLOOP` mode. In DROPIN/TORQUE the register is a read-only mirror (TORQUE mirrors 1). |
| Reserved | 23 | uint16 | - | Reserved, write 0. |
| Running Current | 24 | uint16 | Percent | 0..100 % of the driver current scale (applied on change). Ignored in TORQUE mode (the torque controller owns the current scaling). |
| Reserved | 25..28 | uint16 | - | Reserved. |

## Operation Modes

- **Mode 0 (`moveToAngle`)**: continuous. When the mode is entered the application
  stops a running motion and preloads the target registers with the current angle
  (so the motor does not jump). Afterwards every write to registers 8/9 is
  followed continuously.
- **Mode 1 (`setRPM`)**: continuous velocity command (validated and clamped in the
  library). Rejected in TORQUE mode.
- **Mode 2 (`moveSteps`)**: command mode. A new command is one write of registers
  12/13 after the mode was selected; it executes once. Completion/timeout clears
  the register pair and re-arms the command detection.
- **Mode 3 (`moveAngle`)**: command mode, same handshake as Mode 2 (registers 14/15).
  Repeating the same value is accepted after completion.

## Mode-specific Notes

- **DROPIN mode**: motion commands (modes 0..3) and Loop Mode writes are ignored;
  DROPIN is controlled by the external STEP/DIR pins.
- **TORQUE mode**: modes 0, 2 and 3 are routed to the torque controller position
  reference (`setPositionDeg`, `moveSteps`, `moveAngle`). Mode 1 (`setRPM`) is
  rejected. Brake/current/loop-mode writes are ignored because IHOLD/IRUN and
  the direct-current vector are owned by the torque controller.
- **CLOSEDLOOP mode** requires `checkOrientation()` to have aligned the motor
  direction with the encoder (as in the closed-loop examples).
- `modbusEnable()` clears all registers to 0 except Operation Mode (17) which
  defaults to `0xFFFF` (no motion).

## Example

See `examples/03_Applications/ModbusSlave/ModbusSlave.ino` (slave) and
`examples/03_Applications/ModbusMasterBounce/ModbusMasterBounce.ino` (master,
requires the `ModbusMaster` library from the uStepper STM32 board package).
