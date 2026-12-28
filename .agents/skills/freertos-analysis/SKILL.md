---
name: freertos-analysis
description: >-
  Review FreeRTOS/CMSIS-RTOS2 tasks, priorities, stack budgets, blocking waits,
  synchronization primitives, and deadlock/starvation risks. Use when adding or
  modifying tasks, critical sections, mutexes, semaphores, or scheduling logic.
---

# FreeRTOS & Concurrency Analysis Workflow

## Steps

1. **Map Tasks & Priorities (E1)**:
   - Cross-check `docs/engineering/task-schedule.md`, `Core/Src/freertos.c`, and `Core/Inc/FreeRTOSConfig.h` (tick rate, heap size, `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`).
   - Verify `osThreadAttr_t.stack_size` (bytes) vs. native FreeRTOS words.
2. **Check RTOS Abstraction & Blocking**:
   - Confirm CMSIS-RTOS2 APIs are used (`05-freertos.md`), with no unauthorized native `xTask*`/`vTask*` calls outside allowed critical sections.
   - Confirm every task blocks on a clear event (`osSemaphoreAcquire`) or absolute period (`osDelayUntil`), with no high-priority busy-waiting.
3. **Audit Shared-Data Synchronization**:
   - For every shared variable/buffer, list all writers, readers, and execution contexts (Task / ISR / DMA).
   - Verify the exact matching primitive (`osMutex`, `osKernelLock` with `previous_lock == 0` guard, FreeRTOS task/ISR critical section, or `PRIMASK`), minimal lock scope, and zero invalid ISR calls.
4. **Check Stack & Resource Evidence (E3/E4)**:
   - Inspect `build/Debug/**/*.su` for static frame sizes of modified task entry functions and callees; check task high-water marks via `mcu-rtos` when debugging on hardware.
5. **Report**:
   - Output concurrency matrix (object, writer, reader, sync mechanism, lock scope) and any priority inversion, starvation, or unverified stack risks.
