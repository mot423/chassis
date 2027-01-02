# 当前工程硬件配置与外设映射（STM32F407）

> **核对日期**：2027-01-02
> **证据等级**：E1（来自 `Core/Src/`、`Core/Inc/`、`.ioc` 与 `STM32F407xx_FLASH.ld`；物理接线与波形属 E4 待现场复核）
> **维护约定**：修改 CubeMX 外设/DMA/NVIC/时钟后须同步更新本文件。

## 1. MCU 与内核特性

- **目标芯片**：STM32F407（Cortex-M4F，带单精度 FPU，**无 Cortex-M7 风格 D-Cache**）。
- **不得跨系列推断**：禁止按 STM32H7/F7/G4 经验推断本芯片 DMA request、Stream 或缓存能力；也不得因无 D-Cache 跳过 DMA 可达性、对齐与生命周期检查。
- **硬件看门狗**：`Core/Inc/stm32f4xx_hal_conf.h` 当前注释了 `HAL_IWDG_MODULE_ENABLED` 与 `HAL_WWDG_MODULE_ENABLED`（未启用）。
- **高分辨率计时**：使用 DWT 周期计数器（`user/module/dwt/user_dwt.c`），用于 BMI088 微秒延时与 INS 实测 `dt`。

## 2. 外设实例、波特率与 DMA 映射

| 外设 | 用途 | 关键参数 | DMA Stream / Channel | DMA 模式 | 所有者模块 |
|---|---|---|---|---|---|
| `SPI1` | 板载 BMI088（加计+陀螺） | `Prescaler = 16`（5.25 MHz） | RX: `DMA2_Stream0` CH3；TX: `DMA2_Stream3` CH3 | Normal（当前驱动为阻塞整帧 SPI） | `bmi088_driver` / `bmi088_middleware`（`INS_Task`/`Calib_Task` 串行交接） |
| `I2C3` | 板载 IST8310（三轴磁力计，7 位地址 `0x0E`） | `400 kHz` Fast Mode（`DutyCycle = 2`，PA8 SCL / PC9 SDA，外部 4.7 kΩ 上拉）；PG6 `RSTN_IST8310`、PG3 `DRDY_IST8310`（`EXTI3` 下降沿） | 无（启动期阻塞 `3 ms`；运行期 `HAL_I2C_Mem_Read_IT` 非阻塞中断读 + `3 ms` 超时非阻塞中止复位） | — | `ist8310_driver` / `ist8310_middleware`（仅 `INS_MAG_ENABLE != 0U` 时由 `INS_Task` 独占） |
| `USART1` | 导航上位机通信 | `460800 bps` | RX: `DMA2_Stream2` CH4 (`Circular`)；TX: `DMA2_Stream7` CH4 (`Normal`) | RX Circular / TX Normal | `uart_commun` / `UartCom_Task` |
| `USART3` | 遥控器 DBUS 接收 | `100000 bps` | RX: `DMA1_Stream1` CH4 (`Circular`) | RX Circular | `remote` / `Remote_Task` |
| `USART6` | 裁判系统收发 | `115200 bps` | RX: `DMA2_Stream1` CH5 (`Circular`)；TX: `DMA2_Stream6` CH5 (`Normal`) | RX Circular / TX Normal | `judge` / `Judge_Task` |
| `CAN1` | 云台板与超级电容通信 | `Prescaler = 3` | 中断收发（`CAN1_RX0` / `CAN1_TX`） | — | `user_can` / `can_commun` |
| `CAN2` | 底盘四轮电机通信 | `Prescaler = 3` | 中断收发（`CAN2_RX1` / `CAN2_TX`） | — | `user_can` / `motor` / `Chassis_Task` |
| `TIM10` / `TIM4` | IMU 恒温加热 PWM / 蜂鸣器 | 见 `heater` / `buzzer` | — | — | `heater` / `buzzer` |

## 3. NVIC 中断优先级约束

- FreeRTOS 可调用内核 API 的中断优先级上限：`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`（`Core/Inc/FreeRTOSConfig.h`）。
- 当前 `CAN1/CAN2`、`USART1/3/6`、`I2C3_EV/ER`、`DMA1_Stream1`、`DMA2_Stream0/1/2/3/6/7`、`EXTI3`、`EXTI4`、`EXTI9_5` 抢占优先级均为 `5`（可合法调用 FreeRTOS `FromISR` API）。
- `PendSV` 抢占优先级为 `15`；HAL 时基使用 `TIM7`。
