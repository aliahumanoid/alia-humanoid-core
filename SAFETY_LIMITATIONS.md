# Known safety limitations

This page lists what the published firmware and boards do **not** protect against today, and what
you must do instead if you build or run them. We keep it short and update it as the next firmware
generation closes each item. If something here contradicts another document in this repository,
this page wins.

Alia is a research platform, not a product. Treat every powered joint as able to move unexpectedly.

## What you must always have

- **A physical emergency stop upstream of the motor supply** (a latching mushroom button that cuts
  the motor power feed). It is the only stop that does not depend on our firmware or on the CAN bus.
  Keep it within reach whenever motor power is on.
- **Distance from the limb during powered tests.** Stay out of the limb's reach while torque can be
  applied; touch the joint only with motor power off.
- **A supported limb.** On a tendon-driven joint, cutting motor power does not hold or brake the
  limb: it falls under gravity. Support it before you cut power and before every power-up.

## Firmware and board limitations

| Area | What happens today | What to do |
|---|---|---|
| Watchdog | The released firmware does not enable the RP2350 internal watchdog (it is off unless `SAFETY_ENABLE_INTERNAL_WDT` is defined), and on the `rev_d` logic board the external watchdog described in [PINOUT.md](software/firmware/joint_controller/PINOUT.md) is not active. A firmware hang does **not** cut motor power by itself. | Rely on the physical stop. Do not leave a powered joint unattended. |
| Recovery after an e-stop (`rev_d`) | An e-stop cuts motor power. `PRETENSION` / `PRETENSION_ALL` re-enable it and send torque immediately, while the motor drivers are still booting (about 1.5 s), so the pretension silently does nothing. The host controller may send `PRETENSION_ALL` on its own when it finds an e-stop latched. | Do **not** use `PRETENSION` as a recovery. After any e-stop: power-cycle (motor supply first, then USB), then run the startup again. Do not restart the host controller after an e-stop without that power cycle. |
| Auto-start on boot | With "Auto-start on boot" set from the web page, the board starts the tendon take-up by itself at every restart, also after the power cycle that follows an e-stop. The box on the page does not show what the board has stored. | Leave it off. Before you power the motors, with the board on USB, press the arrow next to the box: "Status Messages" must show `ENABLED=0`. If it shows `ENABLED=1`, tick the box, untick it, unplug and replug the board's USB and ask again. |
| E-stop over CAN during long procedures | While startup, offset recalculation or pretension is running, the host's CAN e-stop is not processed until the procedure ends. During auto-mapping it can wait about 2 s, with the motors still moving. With another powered board or a command stream on the same bus it can be lost instead of delayed. | Use the physical stop during these procedures. |
| Tendon take-up | Pretension, offset recalculation and startup apply motor torque as a step, without a speed limit. A slack tendon is taken up abruptly and stopped by the tendon itself; offset recalculation raises the torque further when it sees slack. | Check that every tendon is seated and taut before startup or recalculation. Never start with a tendon known to be slack. |
| Auto-mapping | One motor of each pair is driven by speed, which `max_torque` does not limit, and the mapping goes on if the host program closes. At the end of auto-mapping the joint is released and the limb can fall, leaving the tendons slack. | Before you start, set up a stand or a strap to catch the limb: do not hold it by hand. Stay at the physical stop. Re-seat the tendons before the next startup. |
| Torque limits | The torque limits in the published presets are motor-driver counts, not N·m. On our bench estimate, the presets set to 1500 counts (both ankles, both hips, the left knee) allow more torque than the 40 mm and 50 mm motors are rated for, even for short peaks. No limit has been verified against the breaking load of the tendon rope. | Do not power these joints at 1500 counts: set `max_torque` in `config_presets.h` to values that suit your motors and your tendon's rated load, rebuild, flash, and test them at low speed with the limb supported. If you cannot tell what torque a count gives on your motors, do not power the joint. Do not start a knee with this firmware, even with lower limits: startup already closes the loop, and a lower limit also makes the torque change more slowly, which in our simulations (not seen on a real knee) can make the knee oscillate. We are not running ours until we have tested new values. |
| Hip roll reduction | The published presets assume a 10:1 reduction for the hip roll motor. The motor in our [specifications](docs/specs/MOTOR_SPECIFICATIONS.md) is 8:1, so with it the joint turns 25 % further than the firmware believes, also at its travel limits. | Before powering the hip roll, set `reduction_gear` to `8.0f` for every `axial_roll` motor in `config_presets.h`. The correction will ship with the next release. |
| Hip outer loop | The published firmware has a known sign error in the hip's outer position loop (the correction pushes away from the target). It is fixed in our development tree and will ship with the next release. | Do not start the hip tendon joints with the published firmware: startup already closes the loop. |
| Stop timing | The time from cutting motor power to zero motor torque has not been measured. | Do not assume a stop is instantaneous. |
| Host web page has no login | By default the page answers only on the computer that runs it. Older copies (`0.0.0.0` in `software/host/config.py`) answer on the whole network: any device there can start or move a joint. Either way, another web page open on the same computer can close the CAN connection. | On an older copy, set `FLASK_HOST=127.0.0.1` before you start the server. Open the page to a network only if you trust every device on it. Close all other web pages on that computer while motor power is on. |
| E-STOP button on the web page | It needs the page's CAN connection: over USB alone it stops nothing, while startup, pretension and auto-mapping still work. A running "Oscillation Test (PID Tuning)" goes on after it, and moves the joint again after the next startup. | Use the physical stop, then reload the page before you recover the joint: this ends the test. |
| Stop key `E` on the Jetson terminal screen | It can act late or not at all. Pressed right behind another key, it waits until you press one more key. If the screen stops with an error, the keys are dead while commands still go to the joint. The alert line never shows the faults that the board reports. | Use the physical stop. Do not take an empty alert line as a sign that all is well. |
| Oscillation check | The firmware has a check meant to stop a joint that oscillates. It counts how often the joint crosses its target, but starts again from zero every time the joint is within 1° of it, so in practice it never acts. It does not run at all while the joint is holding. | Do not rely on it. Stay at the physical stop with the limb supported, and cut motor power as soon as a joint starts to oscillate. |
| Host connection lost or program closed | If commands stop (crash, unplugged cable, program closed), the joint does not go limp: it may finish its move, then it holds its position with motor torque on. The impedance "disable" command also holds. Quitting the Jetson TUI sends an e-stop instead: the limb falls. | Support the limb before you close any host program. Treat the joint as powered until you have cut motor power with the physical stop. |
| Firmware update over CAN | The commands that put a board in update mode and restart it carry no board address: every board on the same bus can obey them, also one that is holding a limb, which then falls. | Update one board at a time, with the other boards unpowered. Details in the [multi-board update plan](software/docs/CAN_MULTI_BOARD_SEQUENTIAL_UPDATE_PLAN.md). |
| Motor supply lost on touch (`rev_d` power board) | Touching the powered board with a bare finger can make the motor supply sag or switch off, while the board still reports power good. Flux residue or moisture may do the same. The motors lose torque and the limb can fall. | Never touch the power board while it is powered. Clean the gate area after soldering, keep the board dry and protected from touch, and support the limb. Details in the [power board README](hardware/electronics/joint_controller_board/rev_d_power/README.md). |
| Set Zero on the ankle | `SET_ZERO_CURRENT_POS` does not mean 0°: it stores the preset's `zero_angle_offset` for the pose the joint is in. For the ankle presets that is −50° (plantar stop) and −25° (inversion stop). With the foot at neutral the readings would be wrong by 50° and 25°, stay inside the limits, and nothing would refuse them; auto-mapping would then drive the foot into its stop. | Motor supply off, board on USB, the page's CAN connection open: over USB alone the page shows no angle. Hold the foot against the plantar stop and set zero on DOF 0, then against the inversion stop and set zero on DOF 1. Unplug and replug the board's USB: until that restart the motor angles are not valid. Start the "Real-Time Encoder Test" and move the foot by hand to the opposite stops: both readings must be close to +25°, and at least +23°, the end of the mapping range. If they are not, or no angle is shown, do not power the joint. Then map the joint again before any startup: until you do, the board uses the map made with the old zero. |

## What we are doing about it

The next firmware generation is built around a few rules: motor power is enabled from a single,
supervised place that first checks that every motor driver is answering; any detected fault cuts
power first and cleans up afterwards; long procedures no longer block the e-stop; and tendon
take-up is slow and speed-limited. Each item above will be marked here when it is validated on
hardware.

— Alia — Humanoid Design
