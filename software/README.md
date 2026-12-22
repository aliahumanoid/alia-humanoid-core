# Software Stack

This directory contains the public software stack for the Alia project.

Structure
```
software/
├─ host/                 # Python host: terminal controller and CAN tools
└─ firmware/             # Embedded firmware projects (PlatformIO)
```

Current Status
- Phase 0: see [Current Status](../README.md#current-status-phase-0) in the root README

Operational docs
- `docs/CAN_SYSTEM_ARCHITECTURE.md` - wire-level host↔controller protocol and transport architecture
- `docs/CAN_DIAGNOSTICS_OPERATIONAL_GUIDE.md` - CAN-first observability workflow for integrated experiments
- `docs/SET_IMPEDANCE_OPERATIONAL_GUIDE.md` - operational semantics for impedance commands

Dev Runner

Use the Makefile for the host and for the firmware builds.

- `make host-install` — create the host venv and install its packages
- `make host-test` — check the controller config and run the host tests, no hardware needed
- `make run MODE=firmware-controller ENV=pico2_debug_rev_d` — build controller firmware for the published rev_d logic and power boards. The Makefile default (`ENV=pico2`) does not define `SAFETY_BOARD_REV_D`, so on rev_d boards it does not drive the power board's enable and monitoring; see `firmware/joint_controller/PINOUT.md` and [Known safety limitations](../SAFETY_LIMITATIONS.md)
- `make fw-monitor-controller PORT=/dev/tty.usbmodemXXXXX` — serial monitor 115200

PlatformIO path (optional)
- If you don't have `pio` globally, install it inside the host venv: `host/.venv/bin/pip install platformio`.
- Pass `PIO=host/.venv/bin/pio` to Makefile targets, e.g.:
  - `make run MODE=firmware-controller ENV=pico2_debug_rev_d PIO=host/.venv/bin/pio`

Flash & Monitor via VS Code
- You can use the PlatformIO VS Code extension to upload/monitor without CLI.
- Open `software/firmware/joint_controller` as a project in VS Code and use the PIO toolbar (Upload, Monitor).

Host
- Set up a joint (profile, zero, map) with text commands over USB: [host guide](host/README.md#set-up-a-joint-over-usb)
- Run it from the terminal controller: [single-controller checklist](docs/JETSON_SINGLE_CONTROLLER_BRINGUP_CHECKLIST.md)
