---
name: stm32-debug
description: >-
  Diagnose STM32F407 hardware, peripheral, clock, HardFault, and runtime issues
  using firmware artifacts and EmberProbe/OpenOCD skills. Use when investigating
  peripheral malfunctions, bus errors, hangs, or target crashes.
---

# STM32 Debug Workflow

## Steps

1. **Gather Target Facts (E1)**:
   - Read `docs/engineering/hardware.md`, `docs/engineering/memory-map.md`, and `docs/engineering/known-issues.md`.
   - Check relevant CubeMX init code in `Core/Src/` and `.ioc` without modifying generated regions (`08-code-generation.md`).
2. **Select Diagnostic Path**:
   - **Crash / HardFault / Hang**: activate `mcu-fault-analyzer` (and `mcu-rtos` if paused in FreeRTOS).
   - **Peripheral / Bus / DMA State**: activate `mcu-peripheral-debug` to inspect SVD registers (UART SR/CR, DMA SxCR/NDTR/LISR/HISR, SPI SR, CAN ESR/TSR).
   - **Live Variables / Trends**: activate `mcu-variables` or `mcu-rtt`; avoid relying solely on halted-breakpoint timing for DMA/UART recovery checks (`05-freertos.md`).
   - **Memory / Footprint**: activate `mcu-elf-analyze` or inspect `build/Debug/sentry_chassis.map` and `*.su`.
3. **Isolate Root Cause**:
   - Distinguish hardware/wiring issues, HAL timeout/tick-boundary effects (`03-stm32-hardware.md`), ISR/DMA concurrency (`04-dma-interrupt.md`), and application logic.
4. **Verify & Report**:
   - Report evidence level (`E1`–`E4`). Never claim a hardware issue is fixed (`E4`) based only on build success (`E3`) or host simulation (`E2`).
