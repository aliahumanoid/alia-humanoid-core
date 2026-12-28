<p align="center">
  <a href="https://aliahumanoid.com/project/#how-the-joints-are-driven">
    <img src="docs/media/alia-header-design-model.jpg" alt="Alia – Humanoid Design logo, and a line drawing of the design model of both legs inside the human leg model it started from: side, front and three-quarter views and a hip detail; hip 3 DOF, knee 1, ankle 2; thigh 394 mm, shank 440 mm, hips 182 mm apart. Design, not hardware." width="100%">
  </a>
</p>

<table>
<tr>
<td align="center">
<a href="https://aliahumanoid.com/updates/2026/06/walking-gait-12-dof-legs/">
  <img src="docs/media/hero/walking-sim-demo.gif" alt="The 12-DOF legs walking in physics simulation, not on hardware" width="60%">
</a>
</td>
</tr>
<tr>
<td align="center"><i>Walking gait in physics simulation (June 2026): a policy for the 12-DOF legs, trained by motion tracking on one reference gait. Simulation, not hardware.</i></td>
</tr>
</table>

# Alia Humanoid

**Building humanoid mechanics inside real human proportions.**

[![Firmware CI](https://github.com/aliahumanoid/alia-humanoid-core/actions/workflows/firmware-ci.yml/badge.svg)](https://github.com/aliahumanoid/alia-humanoid-core/actions/workflows/firmware-ci.yml)

A research project, starting with the lower body. It is not a commercial product. **Phase 0: public lower-body validation.** We validate one joint at a time on the bench before we put them together.

> **Safety:** before powering any joint, read [Known safety limitations](SAFETY_LIMITATIONS.md).

**Evaluating this project? Start here:** (1) watch a Joint Design Log, the newest is [#003, the hip](https://youtu.be/a9sh70xy4z0); (2) read the [boot-reconstruction technical note](https://aliahumanoid.com/notes/deterministic-boot-offset-reconstruction.html) (the method is published; its implementation is not part of this repository); (3) read the firmware control loop (`software/firmware/joint_controller/src/JointController_ControlLoop.cpp`). Issues with findings are welcome.

<table>
<tr>
<td align="center">
<a href="https://youtu.be/1Z9GlTnYEFs">
  <img src="docs/media/hero/ankle-motion-demo.gif" alt="Right ankle prototype, 2-DOF motion test" width="203">
</a>
</td>
<td align="center">
<a href="https://youtu.be/4jU5Na2z-s8">
  <img src="docs/media/hero/knee-motion-demo.gif" alt="Right knee prototype, 1-DOF motion test" width="280">
</a>
</td>
</tr>
<tr>
<td align="center"><i>Right ankle prototype, 2-DOF motion test · video: Joint Design Log #001</i></td>
<td align="center"><i>Right knee prototype, 1-DOF motion test · video: Joint Design Log #002</i></td>
</tr>
</table>

## Current Status (Phase 0)

Last reviewed: 2026-12-28. Ankle and knee validated as single-controller baselines; hip on the bench; full right leg on the bench: hanging from a gantry, foot off the ground, hip, knee and ankle move together through a slow human walk; walking shown in simulation only. [Full status →](https://aliahumanoid.com/status/)

**Not shown yet:** the three hip axes validated together; walking on hardware; transfer from simulation to hardware, which first needs a foot sole, power boards at scale and batteries; a high-current stress test of the power board.

**Next, in order, no dates:** the left side. Hardware files open in validation-gated steps; see [License](#license).

**Newest video, 28 December 2026:** the right leg, hanging from a stand with the foot off the ground, moves hip, knee and ankle together through a slow human walk (average of 15 people at 1 km/h, at the recorded pace) — [entry](https://aliahumanoid.com/updates/2026/12/right-leg-slow-walk-hanging/) · [YouTube](https://youtu.be/3JTPcOHOKEY) · [X post](https://x.com/AliaHumanoid/status/2137564261463310434). All dated entries: [aliahumanoid.com/updates](https://aliahumanoid.com/updates/).

---

## What We're Building

We design inside real human dimensions instead of a larger envelope. That constraint forces design decisions (motor placement, transmission routing, thermal budget) that a larger robot could avoid. The goal is a robot that fits human environments and works at human scale, using tendon-driven actuation, custom motor placement and tight mechanical integration.

The lower body comes first: a 2-DOF ankle (design range −50° to +25° and ±25°) and a 1-DOF knee (0° to 100°), each driven by antagonistic tendon pairs, and a 3-DOF hip with two tendon-driven axes and a direct-drive axial roll (5 motors). The structure is PA12 nylon made by multi jet fusion, with pin-and-bushing joints and UHMWPE tendons. Design targets for the whole robot, not results: about 175 cm and 25 kg, for slow walking on flat ground.

### What This Repository Contains

The software follows an open-core boundary: this repository carries the **replication core** — firmware, protocols, base host operation, hardware documentation, and results. Advanced lab tooling (calibration campaigns, learning-control experiments, gait tooling) is developed in a private suite and opens progressively as milestones mature. Results, Joint Design Logs and technical notes continue to be published. We publish what fails alongside what works; simulation results are labeled as simulation results. A complete leg, the hip or the knee as we built them, and walking cannot be reproduced from the public files today.

| Folder | Contents |
|---|---|
| `software/firmware/joint_controller/` | Joint-controller firmware (C++, RP2350 / Pico 2) |
| `software/host/` | Python host: the multi-joint controller for the terminal, CAN tools and the joint set-up guide |
| `software/docs/` | Protocol specifications and operational guides |
| `hardware/mechanical/` | 19 STL files (ankle, lower leg, common components), the BOM and the [mechanical release guide](hardware/mechanical/README.md) |
| `hardware/electronics/` | Joint controller logic board (RP2350), per-joint power board, encoder hub and motor CAN/power hub: KiCad source and STEP; fabrication packages for the logic board and the two hubs |
| `docs/specs/` | Joint, motor, tendon and battery specifications |

---

## What Works ✅ / What Doesn't ⚠️

We document **both successes and failures** transparently. Each result appears once, with its conditions and a link to its dated entry or source document; what is not shown yet is listed under [Current Status](#current-status-phase-0).

### ⚠️ Safety Notes

Notes tied to the results below. The full list, which takes precedence over this README, is [Known safety limitations](SAFETY_LIMITATIONS.md).

- After an e-stop, follow [Known safety limitations](SAFETY_LIMITATIONS.md): on `rev_d` boards, power-cycle (motor supply first, then USB) and run the startup again; never recover with `PRETENSION`
- **Hip:** the published firmware has a known sign error in the hip's outer position loop. Do not start the hip tendon axes with it, startup already closes the loop; see [Known safety limitations](SAFETY_LIMITATIONS.md).
- **Auto-mapping** (every tendon-driven joint, the hip included): at the end of a mapping run the joint is released and the limb can fall: before you start, set up a stand or a strap to catch it (do not hold it by hand), and re-seat the tendons before the next startup; see [Known safety limitations](SAFETY_LIMITATIONS.md)
- **Knee:** do not start a knee with the published firmware, even with lower torque limits: startup already closes the loop. We are not running ours until we have tested new values. See [Known safety limitations](SAFETY_LIMITATIONS.md)
- **Web page:** removed. If your copy still has `software/host/main.py`, do not use it: it has no login. See [Known safety limitations](SAFETY_LIMITATIONS.md)
- UHMWPE tendons: in use at current bench loads; the configured motor torque limits have not yet been checked against the rope's breaking load ([Known safety limitations](SAFETY_LIMITATIONS.md))

### ✅ Validated On Hardware (Phase 0)

- **Ankle** (2 DOF), validated as a single-controller baseline (April 2026). Both axes under closed-loop control on the bench. The ranges in the [ankle spec](docs/specs/ANKLE_SPECIFICATIONS.md) are design ranges; its test results list a static load test passed by the PA12 ankle structure at 3× body weight (for the robot's 25 kg design mass) and open items (±8° error when both axes move together, manual tendon pre-tension) — [Joint Design Log #001](https://aliahumanoid.com/updates/2025/11/joint-design-log-001-ankle/)
- **Knee** (1 DOF), validated as a single-controller baseline on the bench, hanging free (April 2026): range of motion and tendon-driven position control validated, 0° to 100° — [Joint Design Log #002](https://aliahumanoid.com/updates/2026/01/joint-design-log-002-knee/)
- **Knee and ankle** coordinated from one host on the bench (`KNEE_RIGHT + ANKLE_RIGHT`); extended recovery cases still open. Protocol v1.0 freeze documented for this baseline — [CAN system architecture §4.5](software/docs/CAN_SYSTEM_ARCHITECTURE.md#45-protocol-v10-freeze-current-bench-baseline)
- Rolling impedance control via CAN with cascade PID on the validated tendon-driven joints — [operational guide](software/docs/SET_IMPEDANCE_OPERATIONAL_GUIDE.md)
- **Per-joint power board** (`rev_d_power`, June 2026) validated on the bench: power rails, hot-swap switching, health telemetry, and closed-loop control of one direct-drive motor at low current (0.08° steady-state error after a 5° step, read by the motor's internal encoder); high-current limits not yet exercised (stress test still to come: 22 A continuous / ~38 A peak) — [bench report](hardware/electronics/joint_controller_board/rev_d_power/BENCH_VALIDATION_REPORT.md) · [known issues](hardware/electronics/joint_controller_board/rev_d_power/README.md) (the motor rail can sag, or switch off while power-good stays asserted, on touch or gate-node contamination; handling rules) · [entry](https://aliahumanoid.com/updates/2026/06/per-joint-power-board/)

### ◐ On the Bench

**Hip** (3 DOF, 5 motors): tendon axes validated; roll validated on a separate bench; all three axes run together on one controller, hanging free. These bench runs used firmware and host tooling that are not in a public release yet; this repository carries the hybrid hip model (`3 DOF / 5 motors`, per-DOF `DriveType` / `DofCapabilityFlags`; hybrid firmware path since April 2026) and the `HIP_ROLL_BENCH_*` profiles. Do not run the hip tendon axes in closed loop with the published firmware: see the hip note under Safety Notes above and [Known safety limitations](SAFETY_LIMITATIONS.md).

- **Two tendon axes at full speed** (August 2026), both mapped, calibrated and driven with the hybrid-aware auto-mapping path: a synthetic gait-like reference (flexion and abduction sines in quadrature, 1.1 s cycle), free swing with no external load, with one learned feed-forward correction from a previous run (uncorrected at the same speed: 6.0° / 2.0° rms): 27 cycles, 2.95° / 1.37° rms, repeatable run to run; most of the abduction error is a repeatable overshoot at direction reversals — [entry](https://aliahumanoid.com/updates/2026/08/hip-bench-full-speed/) · [X post](https://x.com/AliaHumanoid/status/2092992852150108425) (the post calls it the simulation policy's walking trajectory; the reference was a synthetic gait-like cycle)
- **Direct-drive axial roll** (August 2026), on a separate single-motor bench, free shaft (`HIP_ROLL_BENCH_*` profiles): reference persistence across power cycles, sweeps, a segment of the simulated walking trajectory tracked on hardware at about 0.3° rms with the motor's internal position loop, after timing and learned corrections — [entry](https://aliahumanoid.com/updates/2026/08/hip-roll-own-bench/)
- **All three axes on one controller**, hanging free (31 October 2026, Joint Design Log #003): one cycle of our simulated walk replayed as a fixed trajectory (no policy runs on the hardware) at half speed on all three axes, 10 cycles (about 0.25° rms on flexion, 0.1° on the roll), then a synthetic gait-like cycle at full speed on the two tendon axes with the roll held still (about 0.6° rms on flexion, 0.15° on abduction); the joint was stopped twice that day without our asking — [entry](https://aliahumanoid.com/updates/2026/11/joint-design-log-003-hip/) · [YouTube](https://youtu.be/a9sh70xy4z0) · [X post](https://x.com/AliaHumanoid/status/2119707647737819585)

**Full right leg:** hip, knee and ankle mounted together on a gantry; first video published: a slow human walk, hanging, foot off the ground — [entry](https://aliahumanoid.com/updates/2026/12/right-leg-slow-walk-hanging/) · [YouTube](https://youtu.be/3JTPcOHOKEY) · [X post](https://x.com/AliaHumanoid/status/2137564261463310434)

### ⬚ Simulation Only (Not Hardware)

- **Walking gait, 12-DOF legs** (June 2026): a policy trained by motion tracking on one reference gait; exported as one ONNX policy and checked locally, with an observation-parity check between training and inference; domain randomization on actuator gains, latency and mass. Below the 25 kg target mass; torque not capped at the motor limits — [entry](https://aliahumanoid.com/updates/2026/06/walking-gait-12-dof-legs/)
- **Torque check at the 25 kg target mass** (18 June 2026), about 0.63 m/s: every right-leg joint stays inside the motor limits chosen at design time except the hip roll, which rides its limit; cost of transport about 0.34 — [entry](https://aliahumanoid.com/updates/2026/06/torque-check-target-mass/)
- **Push recovery at the 25 kg target mass** (24 June 2026), one shove size, right-leg joints: 0.4 m/s shoves with every motor capped at the torque limit chosen at design time; at the limit about 2 % of the time at worst — [entry](https://aliahumanoid.com/updates/2026/06/push-recovery/)

### 🛠️ Implemented In Firmware, Pending Bench Validation

- MOTION GUARD V2 — gait-aware divergence/stall guards behind a runtime mode switch (ships in LEGACY mode = current behavior; SHADOW/ACTIVE pending bench validation)

---

## Architecture

```
Jetson host (Python)          RP2350 joint controller (C++)          Motors
SET_IMPEDANCE @50Hz  --CAN-->  core0: encoders (MT6835, SPI)   --CAN--> antagonistic
per-DOF gains/tau_ff           core1: cascade PID + safety              tendon pairs
                               (default 250 Hz;                         (+ direct-drive hip roll)
                                625 Hz bench-validated on the ankle)
```

- [CAN system architecture](software/docs/CAN_SYSTEM_ARCHITECTURE.md) — protocol, IDs, freeze policy
- [SET_IMPEDANCE operational guide](software/docs/SET_IMPEDANCE_OPERATIONAL_GUIDE.md) — the impedance streaming interface; its `tau_ff` channel changes tendon tension on tendon joints, not joint torque
- [Firmware update protocol spec](software/docs/CAN_FIRMWARE_UPDATE_PROTOCOL_SPEC.md) — CAN-based firmware updates
- [Software overview](software/README.md) — software architecture, protocols
- [Technical specifications](docs/specs/README.md) — joint, motor, tendon and battery specifications

## Build & Run

**Host (the check and the tests run without hardware):**
```bash
cd software/host && python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m jetson_controller.validate_config && python -m pytest -q
```

**Firmware (PlatformIO, RP2350 Pico 2), for the published rev_d logic and power boards:**
```bash
cd software/firmware/joint_controller && pio run -e pico2_debug_rev_d
```
The default environment does not define `SAFETY_BOARD_REV_D`; see [PINOUT.md](software/firmware/joint_controller/PINOUT.md).

Joint set-up (profile, zero, map): [text commands over USB](software/host/README.md#set-up-a-joint-over-usb). Then bench bring-up: [Jetson single-controller checklist](software/docs/JETSON_SINGLE_CONTROLLER_BRINGUP_CHECKLIST.md). Minimum bench: one joint controller board, a CAN adapter, a 24 V supply and a physical emergency stop that cuts the motor supply. Read [Known safety limitations](SAFETY_LIMITATIONS.md) before powering any joint.

---

## Follow Progress and Report Findings

This repository documents Phase 0 validation work in public. Evidence-based feedback and small software or docs fixes are welcome; [CONTRIBUTING.md](CONTRIBUTING.md) sets the current collaboration boundary, the DCO sign-off (`git commit -s`) and the commit style.

- **Follow:** [aliahumanoid.com](https://aliahumanoid.com) ([Status](https://aliahumanoid.com/status/) · [Updates](https://aliahumanoid.com/updates/) · [Technical notes](https://aliahumanoid.com/notes/)) · [YouTube](https://www.youtube.com/@aliahumanoid) · [X (@AliaHumanoid)](https://x.com/AliaHumanoid). Release notes and history: [PUBLIC_UPDATES.md](PUBLIC_UPDATES.md)
- **Findings, replication measurements and hardware ideas:** open a GitHub issue with evidence, measurements or photos. Hardware geometry (STL/CAD) is not open to pull requests while the public mechanical release is STL-only.
- **Pull requests:** small software or documentation fixes and tests for existing behavior; validation reports go in an issue (above); feature proposals start as an issue. English for code, comments and issues.
- **Security reports and anything exploitable:** privately, as described in [SECURITY.md](SECURITY.md), not in a public issue
- **Email:** info@aliahumanoid.com

---

## References & Acknowledgments

The cascade control structure implemented for antagonistic tendon-driven actuation is inspired by the approach described in:

> **Lukić B., Jovanović K., Šekara T. B. (2019).**  
> *Cascade Control of Antagonistic VSA — An Engineering Control Approach to a Bioinspired Robot Actuator.*  
> Frontiers in Neurorobotics, Vol. 13, Article 69.  
> DOI: [10.3389/fnbot.2019.00069](https://doi.org/10.3389/fnbot.2019.00069)

The paper presents a double-loop cascade for simultaneous position and stiffness control of one antagonistic variable stiffness actuator (VSA). Alia extends the concept to coordinated cascade loops over multiple joints, with per-DOF tuning of the inner (motor position) and outer (joint position) loops. Our simulation work builds on the mjlab framework.

---

## License

| Layer | License | What it means in practice |
|---|---|---|
| Firmware and host software | **GNU GPLv3** from the July 2026 release; earlier snapshots were MIT and stay MIT. Vendored third-party code keeps its own license (the CAN controller library: GNU LGPL 2.1 or later) | Commercial use is allowed; modified versions must stay GPLv3 |
| Protocol specifications | **MIT** | Other tools can implement the protocols without copyleft obligations |
| Hardware files (STL, docs, BOM) | **CC BY-NC-ND 4.0** today. Published path: CC BY-NC-SA 4.0 with STEP files, then CC BY-SA 4.0 with CAD sources. Each step validation-gated, no fixed date | Print and study now; no commercial use or derivatives yet |
| Electronics board files | CC BY-NC-ND 4.0, as the repository states today | Make and study now; no commercial use or derivatives yet |
| Technical notes | Published as prior art | The methods stay free for everyone to use |
| Videos, photos, site text | All rights reserved | Watch, link and quote; ask us before reusing them |
| Name and logo | Not covered by the licenses above | Trade-mark rules apply |

- **Software (firmware + host):** [GNU GPLv3](LICENSE) from the July 2026 release onward. Releases published before July 2026 were MIT and remain MIT — irrevocable for anyone who obtained them. Scope and notices: [LICENSE-NOTICE.md](LICENSE-NOTICE.md).
- **Protocol specifications:** [CAN system architecture](software/docs/CAN_SYSTEM_ARCHITECTURE.md) and [firmware-update protocol](software/docs/CAN_FIRMWARE_UPDATE_PROTOCOL_SPEC.md).
- **Third-party code** keeps its own license: the vendored CAN library in `software/firmware/joint_controller/lib/mcp_can` (v1.5.1) is under the GNU Lesser General Public License, version 2.1 or (at your option) any later version, as stated in its source files.
- **Hardware files**, CC BY-NC-ND 4.0 today: everything in `hardware/` and the specifications in `docs/specs/`; terms and release path in [hardware/LICENSE.md](hardware/LICENSE.md).
- **Images and clips** in `docs/media/` fall under the "Videos, photos, site text" row; the logo, here and in `software/host/static/images/logo.png`, falls under "Name and logo". Copies obtained with snapshots published before July 2026 keep the terms they were published under ([LICENSE-NOTICE.md](LICENSE-NOTICE.md)).

Contributions are accepted under the license of the files they change: GPLv3 for software, MIT for the protocol specifications; hardware contributions follow the phased roadmap in [hardware/LICENSE.md](hardware/LICENSE.md). Terms: [CONTRIBUTING.md](CONTRIBUTING.md#license-acknowledgement). Every commit needs a [DCO sign-off](CONTRIBUTING.md#dco-sign-off-required).

ALIA HUMANOID is a registered EU trade mark (EUTM 019380142).
