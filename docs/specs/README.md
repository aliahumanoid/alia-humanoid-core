# Technical Specifications — Alia Humanoid

> **Status**: Phase 0 Reference Documentation  
> **Last Updated**: 2026-10-12

---

## Overview

This directory contains authoritative technical specifications for all mechanical subsystems of the Alia humanoid robot.

**Purpose**:
- Documentation consistency across public specs and implementation
- Public technical reference and content creation
- Future collaborator onboarding
- BOM management

---

## License

The specifications in this directory are hardware documentation, licensed under CC BY-NC-ND 4.0 with the hardware files: see [hardware/LICENSE.md](../../hardware/LICENSE.md). The protocol specifications are not here: [CAN_SYSTEM_ARCHITECTURE.md](../../software/docs/CAN_SYSTEM_ARCHITECTURE.md) and [CAN_FIRMWARE_UPDATE_PROTOCOL_SPEC.md](../../software/docs/CAN_FIRMWARE_UPDATE_PROTOCOL_SPEC.md), in `software/docs/`, are MIT, as marked at the top of each.

---

## Specification Documents

| Document | Scope | Status |
|----------|-------|--------|
| [ANKLE_SPECIFICATIONS.md](ANKLE_SPECIFICATIONS.md) | 2-DOF ankle joint (kinematics, motors, transmission) | ✅ Validated |
| [KNEE_SPECIFICATIONS.md](KNEE_SPECIFICATIONS.md) | 1-DOF knee joint | ✅ Validated |
| [MOTOR_SPECIFICATIONS.md](MOTOR_SPECIFICATIONS.md) | QDD motor classes (50mm, 40mm) | Phase 0 |
| [TENDON_SPECIFICATIONS.md](TENDON_SPECIFICATIONS.md) | UHMWPE tendons, routing, terminations | Phase 0 |
| [BATTERY_SPECIFICATIONS.md](BATTERY_SPECIFICATIONS.md) | Battery pack | Phase 0 |

---

## Robot Parameters

| Parameter | Value |
|-----------|-------|
| Target Height | 175 cm |
| Target Mass | 25 kg |
| Design Gait | Slow walking |
| Actuation | Antagonistic tendon-driven |

---

## Validation Status

| Joint | ROM | Torque | Control | Integration |
|-------|-----|--------|---------|-------------|
| Ankle | ✅ | ✅ | ✅ | 🔄 In progress |
| Knee | ✅ | ✅ | ✅ | 🔄 In progress |
| Hip | ✅ (CAD stops, encoder-zeroed) | ✅ (design) | ✅ tendon DOFs on the hip, roll on a single-motor bench | 🔄 First 3-DOF runs on the bench (hip specification with the next release) |

---

## Document Conventions

### Status Indicators

| Symbol | Meaning |
|--------|---------|
| ✅ | Validated / Complete |
| ⚠️ | Needs attention / Partial |
| 🔄 | In progress |
| ⏳ | Planned / Future |
| [TBD] | To Be Determined |

### Units

- Linear: mm (millimeters)
- Angular: degrees (°)
- Torque: Nm (Newton-meters)
- Force: N (Newtons)
- Mass: g or kg
- Speed: RPM or °/s

---

## Related Documentation

| Location | Content |
|----------|---------|
| `../../software/docs/CAN_SYSTEM_ARCHITECTURE.md` | CAN architecture, protocol, and streaming |
| `../../hardware/mechanical/BOM.csv` | Bill of Materials |
| `../../software/firmware/` | Controller firmware |

---

## Contributing

Specification updates require:
1. Engineering validation (test data)
2. Decision-log entry (if disclosure-sensitive)
3. Version increment in document control section

---

**Next Review**: After next lower-body validation checkpoint
