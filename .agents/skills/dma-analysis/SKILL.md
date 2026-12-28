---
name: dma-analysis
description: >-
  Audit STM32F407 DMA streams, channels, buffer placement, circular wrap logic,
  and UART TX/RX error separation. Use when changing or debugging DMA buffers,
  UART IDLE/DMA reception, SPI/UART DMA transmission, or HAL error callbacks.
---

# DMA Analysis Workflow

## Steps

1. **Verify Hardware Mapping (E1)**:
   - Check `docs/engineering/hardware.md` and `Core/Src/dma.c`, `Core/Src/usart.c`, `Core/Src/spi.c` for Stream, Channel, direction, alignment, Circular/Normal mode, and NVIC priority (`>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`).
2. **Verify Memory Reachability (E1/E3)**:
   - Confirm every DMA source/destination buffer is static/persistent (never task stack) and placed in main SRAM (`0x20000000`), NOT `CCMRAM` (`0x10000000`), by checking `build/Debug/sentry_chassis.map`.
3. **Audit Lifecycle & Concurrency**:
   - For TX DMA: confirm buffer remains immutable from submit until TX-complete, error, or successful abort.
   - For RX Circular DMA + IDLE: confirm ring margin > single frame, wrap accounting, multi-frame/half-frame parsing, and separation of semaphore wait vs. link timeout (`04-dma-interrupt.md`).
4. **Audit TX/RX Error Separation**:
   - Trace `HAL_UART_ErrorCallback()` per `huart` instance: verify `RxState`, `ErrorCode` (`PE/NE/FE/ORE`), and DMA error path so TX errors never reset RX and RX errors never abort unrelated TX.
5. **Verify**:
   - Run `python3 -I tests/host/uart_regression.py` and `python3 -I tests/host/serial_links_regression.py` (E2), plus `cmake --build build/Debug` (E3). Explicitly flag hardware fault-injection tests as E4 pending unless run on target.
