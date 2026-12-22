# Host Software (Python)

Programs that run on the computer connected to the joint controllers: a terminal controller over CAN, diagnostics and firmware update tools.

There is no web page any more: we removed it in December 2026 because we no longer use it. We now set up a joint from a terminal, one step at a time, and check each step before the next. Our own bench scripts for this are not public yet. The board takes the same basic steps as text commands over USB, listed below.

Read [Known safety limitations](../../SAFETY_LIMITATIONS.md) before powering any joint. If this guide disagrees with that page, that page wins.

## Quick Start

**Requirements**: Python 3.11+. These commands need no hardware:

```bash
cd software/host
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m jetson_controller.validate_config
python -m pytest -q
```

## Set up a joint over USB

This sets the joint profile, the zero and the map. The example is the right ankle, today the only complete joint you can take through all the steps, and only after you have lowered its `max_torque` values. Do not map or start a knee or the hip tendon joints with this firmware: [Known safety limitations](../../SAFETY_LIMITATIONS.md) says why.

We checked these commands against the firmware source; we have not run this exact sequence on a joint. Go one step at a time and stop at the first answer that differs.

Open a serial monitor from `software/firmware/joint_controller` with `pio device monitor -b 115200`. Every command starts with `CMD:` and ends with Enter.

### With the motor supply off, board on USB only

1. **Profile.** Send `CMD:GET_IDENTITY`. If `PROFILE` is not your joint, send `CMD:SET_JOINT_PROFILE:ANKLE_RIGHT`, unplug and replug the USB, and ask again.
2. **Auto-start off.** Send `CMD:ANKLE_RIGHT:0:GET_AUTO_START`. The answer must contain `ENABLED=0`; if not, send `CMD:ANKLE_RIGHT:0:SET_AUTO_START:ENABLED=0` and ask again after a replug.
3. **Zero.** The zero is taken at a mechanical stop, not with the foot at neutral.
   - Hold the foot against the plantar stop and send `CMD:ANKLE_RIGHT:0:SET_ZERO_CURRENT_POS`.
   - Hold it against the inversion stop and send `CMD:ANKLE_RIGHT:1:SET_ZERO_CURRENT_POS`.
   - Unplug and replug the USB: until then the motor angles are not valid.
4. **Check the zero.** Send `CMD:ANKLE_RIGHT:0:START_MEASURE`: the angle is the last number in each `EVT:ANGLE(...)` line. Move the foot by hand to the stop opposite the plantar one: it must read close to +25°, and at least +23°. Send `CMD:ANKLE_RIGHT:0:STOP_MEASURE`, then do the same with DOF 1 and the stop opposite the inversion one. If a reading is wrong or missing, do not power the joint.
5. **Tendons.** Check that every tendon is seated and taut.

### With the motor supply on

Set up a stand or a strap that catches the limb, stay out of its reach, and keep the physical stop in your hand.

6. **Map.** Send `CMD:ANKLE_RIGHT:ALL:START_AUTO_MAPPING`. The joint moves through its range by itself. To end it early use the physical stop; `CMD:ANKLE_RIGHT:ALL:STOP_AUTO_MAPPING` is not a safety stop. A complete run prints `RSP:AUTO_MAP_COMPLETE` and then `RSP:LINEAR_EQUATIONS_SAVED`: the board has computed the map and stored it. **The joint is then released and the limb can fall.**
7. **Before the first startup.** Cut the motor supply, unplug the USB, and seat the tendons again.
8. **First startup and small movements.** Follow the [single-controller checklist](../docs/JETSON_SINGLE_CONTROLLER_BRINGUP_CHECKLIST.md) with the terminal controller.

After any new zero, map the joint again before a startup: the board keeps using the old map and does not notice. The full command format is in [PROTOCOL.md](../firmware/joint_controller/PROTOCOL.md).

## What you cannot do without the web page

- Charts of the map and of the movements, and live PID tuning with sliders. PID gains can still be read and set with text commands.
- Fine re-mapping of a joint already in use. The firmware accepts it over CAN, but no public program drives it today.

## Joint Configuration Sync

The terminal controller reads the joint definitions from `software/joint_config.json`, generated from the firmware's `config_presets.h`.

1. Edit `software/firmware/joint_controller/include/config_presets.h`
2. Run `python software/scripts/extract_joint_config.py`
3. Build and flash the firmware: until then the board keeps the old limits
4. Restart the terminal controller

See [JOINT_CONFIG_SYNC.md](../docs/JOINT_CONFIG_SYNC.md) for details.

## Project Structure

- `jetson_controller/` - Terminal controller, CAN protocol, startup, exercises and firmware update
- `diagnostic_history.py`, `probe_history.py` - JSONL records of diagnostics and tendon probes
- `bench_diagnostics.py`, `probe_analysis.py` - Summaries of those records
- `tools/` - Command-line reports built on the two modules above
- `tests/` - Tests that run without hardware
- `logs/` - Session logs and diagnostic histories (gitignored)

## Notes

- On macOS with a CANable flashed to `candleLight`, the reliable host path is
  currently `interface: candle` at `500 kbps`. The repo default still points to
  `slcan`, so bench runs may require a local config override.
- On the same macOS bench, USB enumeration can be visible at the OS level while
  process-local autodetect still returns no CAN adapters. If that happens,
  verify the device in system USB info first, then force the `candle` backend
  explicitly instead of relying on autodetect.

## Bench Diagnostics

For repeatable bench-motion diagnostics, record one exercise window and then
summarize only that time slice from the structured JSONL history:

```bash
cd software/host
python3 -m jetson_controller.exercise --joint hip_roll_bench_right --report-json /tmp/hip_roll_run.json ...
python3 tools/analyze_bench_diagnostics.py --report /tmp/hip_roll_run.json
```

The report anchors the movement window, and the analyzer summarizes:
- health counter deltas
- active fault counts
- event counts
- loop timing samples from `HEALTH_STATUS`
- Rev D power-board status when `HEALTH_STATUS` extension `0x82` is present

## CAN adapter on macOS (CANable2 / candleLight)

The bench CANable2 runs `candleLight` (gs_usb) firmware, not `slcan`. The committed
`controller.yaml` defaults to `interface: slcan` and does **not** work with this adapter,
so the gs_usb path requires a local config override (`controller.yaml` is left untouched).

**Working path: the `candle` interface under arm64.** Notes:
- The venv needs `python-can-candle` (1.2.4) + `candle_api` (0.0.12) installed under arm64.
- Use `controller_candle_bench.yaml` (`interface: candle`, `channel: auto`,
  `bitrate: 500000`) and pass it via `--config`.
- Adapter observed at host CAN bitrate 500 kbps (candle channel id
  `001A00473945501720303651:0`); Pico 2 USB CDC serial at `/dev/cu.usbmodem1401`.

**sudo / DYLD pitfall:** the universal `/usr/local/bin/python3` runs x86_64 by default, so
the arm64 `candle_api` binding fails to load. The raw gs_usb backend needs `sudo` **and**
libusb, but `sudo` strips `DYLD_*` so pyusb cannot find libusb — a dead end. The `candle`
interface under arm64 avoids this and works **without** sudo. For ad-hoc reads use
`arch -arm64 /usr/local/bin/python3` with `python-can-candle`.

**Launch (CAN-only TUI):**
```bash
./jetson_controller/run_hip_roll_bench_right_can_only.sh \
  --config <abs path to controller_candle_bench.yaml>
```

> The dual-pane `run_hip_roll_bench_right.sh` wrapper is currently broken for this use:
> `run.sh` `both` mode rejects the `--joint` pass-through arg. Use the `_can_only` variant.

## License

GPLv3 (from the July 2026 release; earlier MIT snapshots remain MIT) - see repository root `LICENSE` file.
