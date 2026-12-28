# 内存映射与链接区段（STM32F407）

> **核对日期**：2026-12-15
> **证据等级**：E1（`STM32F407xx_FLASH.ld`、`Core/Inc/FreeRTOSConfig.h`），E3（`build/Debug/sentry_chassis.elf` 链接报告）

## 1. 链接脚本内存区段（`STM32F407xx_FLASH.ld`）

| 区段 | 起始地址 | 容量 | DMA 可访问性 | 说明 |
|---|---|---|---|---|
| `FLASH` | `0x08000000` | `1024 KiB` | 只读（DMA2 可读） | 代码与常量 |
| `RAM`（主 SRAM） | `0x20000000` | `128 KiB` | **可访问** | 普通 `.data`/`.bss`、FreeRTOS 堆、任务栈、所有 DMA 缓冲区、主栈（`_estack`） |
| `CCMRAM` | `0x10000000` | `64 KiB` | **不可被 DMA 访问** | 仅 CPU 内核可访问；`FORBIDDEN` 放置任何 DMA 源/目的缓冲或 DMA 描述依赖数据 |

> 修改链接脚本、区段属性或芯片型号后，必须重新核对上述地址与容量，不可长期引用旧值。

## 2. 堆与静态占用基线（E3）

- **FreeRTOS 堆**：`heap_4.c`，`configTOTAL_HEAP_SIZE = 32768` 字节（32 KiB，位于主 `RAM`）。
- **最近一次构建基线**（2026-12-15，`cmake --build build/Debug`）：
  - `RAM`：`57,440 B / 128 KB`（`43.82%`）
  - `CCMRAM`：`0 B / 64 KB`（`0.00%`）
  - `FLASH`：`114,988 B / 1 MB`（`10.97%`）
- **核对方法**：新增或移动 DMA 缓冲区后，通过 `build/Debug/sentry_chassis.map` 确认符号地址位于 `0x20000000`–`0x2001FFFF`；调整任务栈前结合 `build/Debug/**/*.su` 与目标任务高水位测量（E4）。
