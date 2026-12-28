---
name: host-simulation
description: >-
  Design, build, and run host-side C/Python physics and peripheral state-machine
  simulations with ASan/UBSan. Use when adding unit tests, validating algorithms
  (VQF, PID, power/RLS/QCP, calibration), or simulating sensor/bus faults.
---

# Host Simulation Workflow

## Steps

1. **Reuse Existing Harness Patterns**:
   - Inspect `tests/host/README.md` and similar scripts in `tests/host/*_regression.py` (e.g., `imu_sim_regression.py` for CMSIS-DSP/VQF + BMI088 silicon state machine, `chassis_regression.py` for control loops).
2. **Compile Real Production C Code on Host**:
   - Compile the actual `user/` C files directly with `gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all`.
   - Stub only the lowest hardware/RTOS boundary (e.g., `cmsis_os2.h`, bus transfer callbacks), keeping protocol/control/algorithm logic real.
3. **Cover Normal Path First, Then Fault Paths**:
   - Assert normal steady-state and dynamic accuracy first (preventing false-reject regressions).
   - Add fault injection cases: timeout, link loss & reconnect, out-of-range/NaN inputs, saturation, partial/corrupted frames, and recovery.
4. **Run & Document**:
   - Execute with `python3 -I tests/host/<suite>.py` and verify integration with `python3 -I tests/host/run_regression.py`.
   - Record coverage and E2 boundaries in `tests/host/README.md` and `docs/engineering/verification-status.md`.
