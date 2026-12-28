---
name: motor-control-review
description: >-
  Review chassis control loops, power limiting, kinematics, IMU/VQF attitude
  fusion, dt/timebase consistency, and actuator safety defaults. Use when
  modifying PID, power control, heading fusion, or actuator command paths.
---

# Motor & Realtime Control Review Workflow

## Steps

1. **Check Control Architecture & Timebase (E1)**:
   - Read `.agents/rules/06-realtime-control.md` and `docs/engineering/control-architecture.md`.
   - Verify nominal `dt` vs. measured `dt` consistency: never silently convert period-bound PID/power gains to variable `dt` without explicit re-tuning approval.
2. **Check Algorithm Purity & Numeric Safety**:
   - Verify algorithm modules (`user/algorithm/`) remain pure, reentrant, and free of global/RTOS/HAL dependencies.
   - Check unit conversions, `NaN`/`Inf` guards before integer/CAN/PWM conversion, integral windup clamps, and power/current saturation limits.
3. **Check Safe Defaults & Recovery**:
   - Trace boot, remote timeout, IMU stale/invalid, motor feedback timeout, and operator e-stop paths to confirm deterministic zero output and well-defined recovery conditions.
   - Verify no duplicate data chains or split input-to-mode mappings (`01-c-cpp.md`, `02-embedded-memory.md`).
4. **Verify**:
   - Run relevant host suites (`chassis_*_regression.py`, `supercap_regression.py`, `imu*_regression.py`, `can_devices_regression.py`) and `cmake --build build/Debug`.
   - Explicitly separate E2/E3 results from E4 on-robot validation (power limit, thermal behavior, dynamic stability).
