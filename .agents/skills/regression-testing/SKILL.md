---
name: regression-testing
description: >-
  Execute targeted or full regression verification (host suites, known-risk
  probes, cross-compilation, git diff checks, and resource footprint comparison).
  Use before reporting completion of any code modification.
---

# Regression Testing Workflow

## Steps

1. **Select Suites from Regression Matrix**:
   - Consult `.agents/rules/09-testing.md` §3 based on modified modules; for cross-cutting changes run the full suite.
2. **Run Target Cross-Compilation (E3)**:
   - Execute `cmake --build build/Debug` and record `RAM`, `CCMRAM`, and `FLASH` usage.
   - If DMA buffers or large statics changed, inspect `build/Debug/sentry_chassis.map` and `*.su`.
3. **Run Host Regression Suites (E2)**:
   - Full run: `python3 -I tests/host/run_regression.py`
   - Optional known-risk probes (when auditing known issues): `python3 -I tests/host/run_regression.py --probes` (non-zero exit indicates unfixed probes; never mask failures).
4. **Run Hygiene Checks**:
   - Execute `git diff --check` and inspect `git status` / `git diff --stat` to confirm scope cleanliness and zero stray files.
5. **Report Verification Summary**:
   - List exact commands run, pass/fail counts, resource deltas, evidence level achieved (`E2`/`E3`), and remaining `E4` hardware checks.
