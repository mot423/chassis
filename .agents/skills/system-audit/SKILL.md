---
name: system-audit
description: >-
  Perform a comprehensive embedded system audit covering architecture boundaries,
  memory/DMA safety, RTOS concurrency, fault recovery, and verified baselines.
  Use when auditing a module, reviewing major PRs/refactors, or answering the
  12-item hardware/DMA/RTOS pre-completion checklist.
---

# System Audit Workflow

Use this runbook for structured, evidence-tagged audits without modifying already-working hardware paths unless explicitly authorized.

## Steps

1. **Scope & Baseline**:
   - Inspect `git status` and `git diff` to identify touched files and existing user work.
   - Read applicable L1 rules in `.agents/rules/` and project facts in `docs/engineering/`.
2. **Architecture & Ownership Check**:
   - Verify downward module dependencies (`task -> control -> module/algorithm`) and algorithm purity (`01-c-cpp.md`).
   - Confirm single writer for shared state, zero chain-copy duplicates (`02-embedded-memory.md`), and single owner per peripheral/DMA Stream (`04-dma-interrupt.md`).
3. **12-Item Hardware/Memory/DMA/RTOS Checklist**:
   - Evaluate every applicable item in `.agents/rules/04-dma-interrupt.md` §5.
   - Cross-check `.map` and `.su` artifacts in `build/Debug/` for actual RAM/CCMRAM placement and stack footprint.
4. **Fault & Recovery Audit**:
   - Check error grading (transient vs. link loss vs. operator stop vs. fatal), safe zero-output defaults, and watchdog coverage (`07-fault-recovery.md`).
5. **Report (Evidence-Tagged)**:
   - Separate **Confirmed Facts (E1–E4)**, **Inferences**, and **Unverified Hardware Assumptions (E0)**.
   - Classify recommendations into: (a) behavior-preserving fixes, (b) optimizations requiring measurement, and (c) hardware/timing changes requiring explicit approval and target testing.
