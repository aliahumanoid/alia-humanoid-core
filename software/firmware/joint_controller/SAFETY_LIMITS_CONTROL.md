# Safety Limits Control System

## Overview

The firmware checks angle limits while a joint is moving or holding, to reduce the risk of damage; it does not guarantee safety, see [Known safety limitations](../../../SAFETY_LIMITATIONS.md). The checks run within `executeControlLoop`, before computing new control outputs: joint angles at every outer loop cycle while moving and about every tenth control cycle (40 ms at 250 Hz) while holding, motor angles only in `HOLDING`. Movement is controlled exclusively via SET_IMPEDANCE (0x01D/0x01E). The outer loop rate is configurable via `outer_loop_divisor` (default: 250 Hz).

## Operation

### Execution Context

Safety checks are performed within `executeControlLoop` during impedance-based movement:
- At each outer control loop iteration (configurable via `outer_loop_divisor`)
- After reading current joint angles
- Before computing new PID outputs and motor torques
- For all active DOFs in the movement

### Three‑Level Safety Checks

For each DOF, the JointController performs:

1. **`isAngleInLimits(dof, angle)`**  
   Physical limits from DOF config (`min_angle` / `max_angle`); wider bounds to protect against mechanical damage.

2. **`isAngleInMappingLimits(dof, angle)`**  
   Mapping‑derived limits; automatically handles extended ranges when linear equations exist; more conservative for safe operation.

3. **`checkMotorsInRange(dof, violation_message)`**  
   In `HOLDING` only, compares each motor with its mapping range ± 50°. It catches a motor driven outside its range; it does not reliably detect a broken tendon.

### Behavior on Violation

When a safety violation is detected:

```cpp
String safety_message;
if (!checkSafetyForDof(dof_idx, q_curr[dof_idx], safety_message, false)) {
    stopAllMotors();
    Serial.println("SAFETY ERROR: " + safety_message);
    return MovementResult(MOVEMENT_ERROR, "SAFETY ERROR: " + safety_message + "\n");
}
```

1. **Immediate stop**: `stopAllMotors()` halts all motor activity
2. **Error logging**: detailed violation message printed to serial
3. **Movement termination**: function returns with `MOVEMENT_ERROR` exit code
4. **Core0 notification**: error propagated via `MovementResult` return value
5. **After the stop**: the joint holds at its current angle with torque on. A mapping‑limit violation, or a motor range violation that persists, cuts motor power instead, and the limb falls

The movement function exits immediately upon detecting a violation. Core0 receives the error through the inter‑core `shared_data_ext` structure and can inform the host or take corrective action.

### Conservative Limit Fallback (direct_drive joints)

For a `direct_drive` joint the tendon mapping equations are unavailable, so the mapping‑derived conservative limits cannot be computed. In that case the safety layer falls back to a **fixed 1.5° margin inside the hard limit**, applied symmetrically. A commanded SET_IMPEDANCE setpoint outside the resulting conservative range is **clamped inward** rather than rejected.

This path is graceful: WARN + clamp + inward‑only recovery, with **no fault raised and no E‑stop**. It is distinct from the hard‑violation path above (`stopAllMotors()` + `MOVEMENT_ERROR`).

Example log (hip_roll_bench_right, hard limits ±40°, commanded +40°):
```
SET_IMPEDANCE q=40.00 clamped to safe [-38.5,38.5] -> 38.50
outside conservative limits (equations unavailable)
```

**Validated on rev_d_power hardware (2026-06):** joint 8 = hip_roll_bench_right (direct_drive, single motor, hard limits ±40°). Commanding +40° was clamped to +38.5° (the 1.5° margin), behaving gracefully and symmetrically with no fault or E‑stop. The 1.5° fallback margin is intended/safe behaviour and was deliberately **kept** (not changed) during the bench validation session.

## Example Error Messages

**Joint limit violation**:
```
SAFETY ERROR: JOINT LIMIT VIOLATED - DOF 0: angle=92.50 deg [physical range: -90.0 / 90.0]
```

**Mapping limit violation**:
```
SAFETY ERROR: MAPPING LIMIT VIOLATED - DOF 1: angle=27.30 deg [safe range: -25.0 / 25.0]
```

**Motor range violation** (the message text mentions tendon breakage):
```
SAFETY ERROR: !!! POSSIBLE TENDON BREAKAGE !!! AGONIST motor DOF 0 out of range: 245.3 deg [safe range: -160.0 / 180.0]
SAFETY ERROR: !!! POSSIBLE TENDON BREAKAGE !!! ANTAGONIST motor DOF 1 out of range: -195.7 deg [safe range: -170.0 / 150.0]
```

These messages trigger immediate movement termination and motor stop.

## Key Features

- **Motion-integrated protection**: safety checks run at the outer loop rate during movement execution
- **Three layers**: physical limits → mapping limits → motor range (in `HOLDING` only)
- **On a violation**: motors stop, then hold or power cut (see above)
- **Zero performance impact**: checks integrated into control loop, no separate monitoring overhead

## Integration & Safety Notes

- Safety checks are integrated into the control loop (`executeControlLoop` in `JointController_ControlLoop.cpp`)
- The checks run in `MOVING` and `HOLDING`, with valid encoder readings. Auto-mapping checks only the joint limits, now and then; pretension and offset recalculation check none of them
- Movement termination on violation prevents continued operation in unsafe conditions
- Emergency stop (handled in `core1_loop`) provides independent safety mechanism with higher priority
- Error reporting via `MovementResult` allows host software to log incidents and take corrective action

This provides movement-integrated safety validation that immediately terminates unsafe operations without adding separate monitoring overhead.
