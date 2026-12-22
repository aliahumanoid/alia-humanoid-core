# Joint Controller — Robotic Joint Control System

## Build Quickstart (EN)

- Requirements: PlatformIO (VS Code extension or CLI), Internet on first build.
- Board/Env: `pico2_debug_rev_d` for the published rev_d logic and power boards (Arduino core: Earle Philhower for RP2350). Only the `pico2_debug_rev_d*` environments define `SAFETY_BOARD_REV_D`. The others (`pico2`, the PlatformIO default `pico2_debug`, the `pico2_slot_a/b` images) never drive the power board's enable line or read its monitoring: on rev_d boards the motor supply stays off. See [PINOUT.md](PINOUT.md) and [Known safety limitations](../../../SAFETY_LIMITATIONS.md).
- Serial monitor speed: `115200`.

Commands (from this folder):
```
pio run -t clean -e pico2_debug_rev_d   # Clean
pio run -e pico2_debug_rev_d            # Build
pio run -e pico2_debug_rev_d -t upload  # Upload (when a Pico 2 is connected)
pio device monitor -b 115200
```

`flash_all.sh` builds the `pico2` environment: do not use it on rev_d boards.

Notes:
- Keep all protocol messages that start with `EVT:` unchanged; they are used by the host application.
- This project targets Raspberry Pi Pico 2 (RP2350) with dual Cortex-M33 cores.

### Rev D Split Power-Board Integration (`pico2_debug_rev_d`)

The Rev D split power-board integration is bench-validated end-to-end with a real motor
(`hip_roll_bench_right`, joint `8`): bare board → rails → TPS2492 hot-swap path → telemetry →
FAULT handling → closed-loop control. The `0x82` HEALTH power-board telemetry frame
(`DIAG_HEALTH_EXT_POWER_BOARD_STATE`) is emitted and decoded end-to-end at the host.

Two firmware refinements landed in `src/power_board_rev_d.cpp` during bring-up:
- ADC reference is now overridable via `-DPOWER_BOARD_ADC_REF_MV` (default `3300`, no behaviour
  change) for per-board calibration of the `3V3_AUX` rail.
- `FAULT_N` startup blanking (`FAULT_STARTUP_BLANK_MS = 100`) suppresses the one-shot boot glitch
  during GPIO/pull-up settling; real faults past the window are still detected/counted.

High-current stress (Phase 7) and TPS2492 hardware overcurrent latch-off are not yet exercised.
Board design docs: `hardware/electronics/joint_controller_board/rev_d_power/`.

## Overview
This firmware implements the control system for a tendon‑driven robotic joint actuated by up to 4 LKM motors. It runs on a Raspberry Pi Pico 2 (RP2350) and controls motors over CAN.

## System Architecture

### Hardware
- **Microcontroller**: Raspberry Pi Pico 2 (RP2350)
- **Motors**: Up to 4x LKM motors (Motor CAN bus)
- **Joint Encoders**: Up to 3x MT6835 magnetic encoders via SPI0 (direct reading, one per DOF)
- **Communication**:
   - **Host CAN** (MCP2515, GP08 CS): Impedance targets, commands, telemetry (Host/Jetson ↔ Controller)
   - **Motor CAN** (MCP2515, GP09 CS): Torque commands, status (Controller ↔ Motors)
   - **SPI0**: Direct encoder reading (MT6835)
   - **Serial** (USB CDC): Diagnostics only (disconnected in production)

### Main Software Components

#### 1) LKM_Motor class
Motor control and CAN protocol for LKM motors:
 - Position, speed and torque control
 - Integrated encoder handling: inversion, offset, reduction compensation
 - Synchronous/asynchronous reads
 - Single‑loop and multi‑loop angle commands, incremental moves

#### 2) Encoders class
SPI reader for the external joint encoder:
- Synchronous joint angle readout
- Sync sequence handling and data validation
- Optional direction inversion and angle offsets

#### 3) Mapping system
Implements the relation between joint angle and motor angles:
- Automatic mapping procedures
- Interpolation/extrapolation (processed datasets)
- Flash save/load of compact linear equations and limits

#### 4) Motion control
- Rolling-impedance targets via CAN (SET_IMPEDANCE frames)
- Cascade PID: outer position loop + inner torque loop
- Tendon pretensioning and safety supervision
- Performance monitoring (movement metrics, smoothness)

### Key Features

#### Calibration
1. **Zero setting**
   - Set by hand in the pose of the preset (Initialization, step 4); there is no automatic routine
   - Tendon pretension management
   - Encoder offset calibration

2. **Joint mapping**
   - Automatic creation of joint→motor angle mapping
   - Pretension handling during mapping
   - Validation and flash storage (compact equations)

#### Motion
1. **Impedance control**
   - Rolling impedance targets via CAN (position + stiffness + damping)
   - Cascade PID tracking (outer position, inner torque)
   - Indefinite position holding after target reached

2. **Compliance**
   - Configurable soft-hold with torque ramp-down
   - Passive compliance detection (force-assisted release)

#### Safety
- Tendon tension and stability monitoring
- Safety limits (joint/mapping/motor) enforced
- Emergency stop handling
- Configurable torque/speed limits

### Communication Protocol
The system accepts serial commands from a host (PC/Raspberry Pi). See `src/commands.h` for the authoritative list. Examples:
- `STOP`, `PRETENSION`, `RELEASE`, `STARTUP_SEQUENCE`
- `SET_ZERO_CURRENT_POS`, `RECALC_OFFSET`
- `SET_PID`, `GET_PID`, `SET_PID_OUTER`, `GET_PID_OUTER`
Notes:
- Lines that start with `EVT:` are events parsed by the host — do not rename without versioned Decision.
- In integrated experiments, structured CAN diagnostics are the authoritative observability path;
  USB serial remains service-only. See `software/docs/CAN_DIAGNOSTICS_OPERATIONAL_GUIDE.md`.
- Service-only serial diagnostics include `CAN_DIAG` and `CAN_DIAG_CROSS`; the latter is a
  bench command for temporary `J4↔J5` bridging when isolating board-local `1 Mbps` behavior.

### Flash & Persistence
- Compact linear equations and limits stored in flash
- PID parameters save/load (PIDOnly data structure)

### Performance & Diagnostics
- Cycle time monitoring
- Diagnostic logs (gated via debug macros)

## Usage

### Initialization
1. Power on and hardware init
2. Load equations/limits from flash (if present)
3. Verify CAN communication with motors
4. Set zero only in the pose that matches the preset's `zero_angle_offset` (ankle: plantar stop for DOF 0, inversion stop for DOF 1, not neutral). Tendon joints: motor supply off, then restart the board and map again. Direct-drive roll: place it by hand with motor power off, then power the motor: it supplies the angle. See [Known safety limitations](../../../SAFETY_LIMITATIONS.md)

### Typical Operations
1. **Calibration**
   ```
   SET_ZERO_CURRENT_POS   # only in the pose of Initialization, step 4
   ```

2. **Motion** (via CAN impedance targets)
   ```
   STARTUP_SEQUENCE   # not on a knee or the hip tendon joints, see SAFETY_LIMITATIONS.md
   # Then send SET_IMPEDANCE frames via CAN (position, stiffness, damping)
   ```

3. **Recalculate Offsets**
   ```
   RECALC_OFFSET
   ```

### Maintenance
- Periodically validate mapping/equations
- Check tendon tension
- Update PID parameters as needed

## Technical Notes
- Control frequency defined by `tsample`
- Motion range: 0–110 degrees (typical Phase 0 setup)
- Typical precision: ±0.5 degrees (depends on calibration/mapping)
- Response time depends on PID configuration

## Development Standards

This firmware follows established development practices:
- **English-only** code, comments, and documentation
- **Protocol stability**: EVT messages are machine-parsable and versioned
- **Debug gating**: Logs controlled via LOG_LEVEL macros (default: INFO for release, DEBUG for debug builds)
- **Build reproducibility**: Pinned dependencies in platformio.ini
- **Safety-first**: Angle limits, mapping validation, emergency stop mechanisms
- **Documentation**: Vendor/model names included for hardware reproducibility
