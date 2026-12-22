# Public Updates

Structured log of outward-facing progress notes. Updates published as milestones are reached, maintaining transparency without revealing premature details.

> Note (2026-03-07): Entries below retain their original publication context. Where timeline or release-roadmap assumptions later changed, an inline update note has been added rather than rewriting the historical snapshot.

---

## 2026-12 — Web control page removed

We no longer use it. Joint set-up is now documented as text commands over USB; our bench scripts are not public yet.

---

## 2026-11-09 — Joint Design Log #003: the hip

**Published:** [Joint Design Log #003 (Hip)](https://youtu.be/a9sh70xy4z0) on YouTube.

**What the video shows:** the three-axis hip on the bench, hanging free with no ground contact: one cycle of our simulated walk replayed at half speed on all three axes, then a simpler, synthetic gait-like cycle at full speed, one cycle every 1.1 seconds, with the roll held still.

**What it does not show:** walking with ground contact; the full right leg; a policy running on the hardware (the simulated walk is replayed as a fixed trajectory).

**Context:** the ankle (Joint Design Log #001) and the knee (#002) were validated as single-controller baselines; the hip is the third joint of the right leg, with two tendon-driven axes and one direct-drive roll axis. The next step is mounting the joints together in the right leg; no date.

**Announcement:** [X post](https://x.com/AliaHumanoid/status/2119707647737819585)

---

## 2026-07 — Development drop, a published method note, and a software license change

**What ships** (curated release from the private working tree):
- **Firmware:** control-loop rate hardening (bench-validated to 625 Hz on the ankle), joint-map
  fine-capture and 2D-grid improvements, a saved-offset warm-boot fast path (warm boots skip the
  full recalibration when saved offsets are still valid), MOTION GUARD V2 — a gait-aware
  redesign of the divergence/stall safety guards behind a runtime mode switch (ships in LEGACY
  mode = current behavior; bench validation gates any active use), and malloc-free hot-path
  logging on the control core.
- **Host:** impedance-stream `tau_ff` channel, echo-verified one-shot CAN commands with salvo
  pacing, configuration and protocol evolution matching the firmware.
- **Docs:** CAN system architecture and diagnostics operational guides updated.

**Technical note published (2026-07-18):** [Deterministic boot-time offset reconstruction for
antagonistic tendon-driven joints](https://aliahumanoid.com/notes/deterministic-boot-offset-reconstruction.html)
— we published the method deliberately as prior art, with an independent web-archive snapshot.
The firmware implementation is part of the private development tree; the note is sufficient for
an independent implementation.

**License change (software):** from this release, firmware and host software are licensed under
**GPLv3** (previously MIT; already-published MIT snapshots remain MIT — that grant is
irrevocable for anyone who obtained them). **Protocol specifications stay MIT** so third-party
tools can integrate without copyleft obligations. **Hardware licensing is unchanged** (phased CC
roadmap). Rationale: the project owns its copyright fully, and copyleft keeps openness intact
for replicators and researchers while requiring derivatives to share their source.

**Open-core boundary formalized:** this repository carries the replication core — firmware,
protocols, base host operation, hardware documentation, and results. Advanced lab tooling
(calibration campaigns, learning-control experiments, gait tooling) is developed in a private
suite and opens progressively as milestones mature. Results, videos, logs and writeups continue
to be published openly. No stealth pivot — this paragraph is the announcement.

---

## 2026-06-04 — First natural walking gait achieved in simulation

**Milestone:** Alia's lower body walks with a natural, full-amplitude gait in physics simulation, trained via motion-tracking reinforcement learning (BeyondMimic-style approach on the MuJoCo/mjlab stack).

**What was achieved:**
- Full-amplitude forward gait: knee ROM ~57°, foot clearance ~14 cm
- Policy exported to ONNX and verified in a local viewer (observation-parity check between training and inference environments)
- Robustness pass: domain randomization on actuator gains, latency and mass properties, grounded in measured bench data from our real actuators

**What this is not:** hardware walking. The sim-to-real step is gated by missing hardware (foot sole design, control boards, batteries, onboard computer). We document simulation results as simulation results.

**Credits:** built on the open-source mjlab stack and the BeyondMimic motion-tracking approach.

**Announcement:** [X thread](https://x.com/AliaHumanoid/status/2062545958991265831)

---

## 2026-01-26 — Joint Design Log #002 published

**Video documentation:** Second technical deep-dive published on YouTube — Joint Design Log #002 documenting the knee joint mechanics.

**Content covered:**
- Tendon-driven 1-DOF knee joint (flexion/extension, 100° range of motion)
- 2 motors in antagonistic configuration mounted on thigh
- Large pulley at knee axis for mechanical advantage
- Magnetic encoder (MT6835) measuring joint angle directly
- Real-time trajectory control: host sends waypoints at 50-100 Hz, controller buffers and interpolates
- Flash-stored calibration for zero position persistence across power cycles
- CANBUS communication between controller and host

**Watch:** [Joint Design Log #002 on YouTube](https://youtu.be/4jU5Na2z-s8)

**Announcement:** [X thread](https://x.com/AliaHumanoid/status/2015812906101657848)

Next joint: hip (3 DOF).

**Update 2026-03-07:** The original "~6 months from project start" target for Phase 1 did not hold. The project remains in Phase 0 lower-body validation. The current release plan is: next release step = STEP files under CC BY-NC-SA when validation permits; full CAD source under CC BY-SA comes later.

---

## 2025-11-13 — Joint Design Log #001 published

**Video documentation:** First technical deep-dive published on YouTube — Joint Design Log #001 documenting the lower leg assembly with focus on ankle joint mechanics.

**Content covered:**
- Tendon-driven 2-DOF ankle joint (plantarflexion/dorsiflexion -50° to +25°, inversion/eversion ±25°)
- 4 motors in antagonistic configuration, 50:1 to 67:1 mechanical advantage (planetary gearbox + pulley differential)
- Variable impedance control through co-contraction
- Human-scale proportions: 60mm ankle diameter, 110-120mm calf diameter
- CAD visualization + physical prototype footage (31 video clips + 8 CAD animations)

**Watch:** [Joint Design Log #001 on YouTube](https://youtu.be/1Z9GlTnYEFs)

This is the first of 8 planned joint design logs documenting the full humanoid robot assembly. Phase 0 — validate mechanics, document honestly.

**Update 2026-03-07:** The timing and licensing roadmap referenced in this November 2025 note has since been revised. The project is still in Phase 0 validation; the next release step is STEP files under CC BY-NC-SA, while full CAD source release under CC BY-SA is planned later.

---

## 2025-10-31 — Initial public release: Phase 0 ankle prototype

**Hardware released (19 STL files):**
- Right ankle assembly (6 parts): 2-DOF tendon-driven joint for plantarflexion/dorsiflexion + inversion/eversion
- Right lower leg assembly (4 parts): structural frame, encoder board cover, power board cover
- Common components (9 parts): motor mounts (MG4005/MG5010), pulleys (10mm/18mm), MT6835 encoder mounts, cable management

**Software released:**
- Joint controller firmware (RP2040 dual-core): real-time control, auto joint mapping, PID loops, safety limits
  *(Note: firmware target migrated to RP2350 in Oct 2025; encoder firmware eliminated in Dec 2025 — encoders now read directly by joint controller via SPI0)*
- Joint encoder firmware (MT6835 magnetic sensors): SPI communication, angle readout *(since eliminated — see note above)*
- Python Flask host application: web UI, serial protocol, trajectory control, joint configuration

**Electronics released:**
- Joint controller board (Rev A): Gerber files + KiCad source (schematic + PCB layout)
- Dual RP2040/RP2350 Pico support, MT6835 encoder interface, motor driver integration

**Documentation & media:**
- Alia logo and visual identity
- README with hero images and 16s ankle motion demo (GIF)
- Gallery: CAD renders, prototype photos, internal mechanism cutaways
- Contributing guidelines with DCO enforcement
- Phase 0-3 licensing roadmap (CC BY-NC-ND → CC BY-SA → CLA → open-core)

**Update 2026-03-07:** The hardware release roadmap has since been refined. See `hardware/LICENSE.md` for the current sequence: STL-only now, STEP as the next release step, and full CAD source later.

**License:** Hardware under CC BY-NC-ND 4.0, Software under MIT

**Status:** Phase 0 active validation — right ankle prototype functional, left ankle + foot in development

---

## 2025-10-20 — Software refactoring phase in progress
> Major codebase cleanup in progress across firmware (joint_controller & joint_encoders) and host application. Firmware improvements completed: unified logging system (ERROR/WARN/INFO/DEBUG), English-only codebase, full Doxygen documentation, removal of 449+ lines of dead code, modular architecture. Host application: protocol fixes in progress, 3 critical bugs identified and fixed. Build verification: 0 linter errors on firmware. **Pending**: complete host application cleanup, hardware validation testing of all firmware changes, joint definition synchronization. Next: finish host cleanup, hardware tests, final pre-publication review.

## 2025-10-01 — Repository bootstrap complete
> Established public repository `alia-humanoid-core` with Phase 0 scaffold: licensing clarity (MIT for software), governance foundation (DCO enforcement), and contribution guidelines. Branch protection active. Next: discipline for periodic transparent updates and initial mechanical design validation.
