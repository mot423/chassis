# Sentry Chassis — STM32F407 哨兵底盘固件

面向 RoboMaster 哨兵机器人（四轮 45° 对称全向轮）的底盘控制工程，基于 STM32F407、FreeRTOS (CMSIS-RTOS2) 与 CMake/Ninja 构建。

除了底盘运动控制、功率限制和通信任务外，仓库还包含板载 IMU 姿态解算与温控、基于 CCMRAM 的离线标定采集及配套 Python 拟合/网页工具，以及一套用于桌面端排查逻辑问题的 C/Python 回归脚本。

---

## 主要特点

### 1. 底盘控制与功率限制
- `Chassis_Task` 固定 `2 ms (500 Hz)` 周期运行，速度环、跟随角环、驻车位置环均采用 SI 物理单位和实际步长 `dt_s`。
- 支持自由直控、云台跟随、快/慢/正弦变速小陀螺、自动导航，以及小陀螺卡死自动换向和自由不限功率模式下的低速驻车保持。
- 基于电机功率模型 $P = k_1\sum\tau^2 + \sum(\tau\omega) + k_2\sum\omega^2 + P_0$ 实现 QCP 功率分配与 RLS 参数跟踪，结合裁判功率上限、虚拟缓冲能量环和超级电容电量做功率控制；超电离线时退回电机反馈估算。
- 不限功率模式下保留供电功率上限（`480 W`）和电机反馈温度线性降额/截断保护（`80~100 °C`）。

### 2. 板载 IMU 姿态解算与恒温控制
- BMI088 由 `PC5 (INT3, 1 kHz)` / `PC4 (INT1, 400 Hz)` 外部中断触发采样，结合 DWT 实测步长 `dt` 送入 VQF（姿态 `float` + 滤波 `double`）；中断超时 `5 ms` 时兜底唤醒并停喂 `WATCH_IMU`。
- 可通过 `INS_VQF_USE_9D` 切换纯 6D 或融合板载 IST8310（`I2C3 400 kHz` + `PG3 EXTI3 200 Hz`）的 9D 模式；磁力计初始化失败或连续总线异常时自动退回 6D。
- 使用 `TIM10` PWM 控制 `40 °C` 恒温加热，带超温（`≥ 60 °C`）锁存和连续读温异常（约 `3 s`）关断锁存。
- 本地 IMU 姿态（遥控世界系、前馈、防卡死）与自动导航世界航向（`0x1004` 雷达航向 + `0x320` 云台相对角 `0~4 ms` 有界外推）分开维护，超过 `100 ms` 未更新即判为过期。

### 3. 可开关的离线标定与本地工具
离线标定功能统一由 [user/calib/calib_config.h](user/calib/calib_config.h) 宏开关控制。正式比赛全部设为 `0U` 时，不创建标定任务、不占用 CCMRAM；开启时通过只读快照复用现有采样链路，减少重复驱动代码。

| 标定项 | 板端任务 | 主机工具 | 说明 |
|---|---|---|---|
| **底盘功率模型辨识** | `PowerId_Task`（`500 Hz` / 64 KiB CCMRAM，1600 帧） | [chassis_power_id_studio.py](tools/chassis_power_id_studio.py) | 通过 SWD/EmberProbe 导出录制数据，支持延迟扫描、参数拟合、留出集验证与导出 C 宏 |
| **IMU 温漂辨识** | `ThermalId_Task`（`200 Hz` / 64 KiB CCMRAM，1400 窗） | [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 支持冷机基线、升温、保温、降温分段采集，以及低温工作区/全温区对照拟合与回滞检查 |
| **上电静止零偏校准** | `Calib_Task`（一次性动态任务，完成后退出） | 集成于 [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 可选加速度计自检，恒温稳定后静态采集 10 s 零偏并交接结果 |
| **蜂鸣器提示** | `user/module/buzzer/`（`TIM4_CH3` PWM） | — | 用不同提示音区分启动、达温、降温、完成和异常状态 |

> 具体操作流程见 [docs/offline_calib_manual.md](docs/offline_calib_manual.md)。

### 4. 通信 DMA 与基础容错
- `USART1`（导航 `460800`）、`USART3`（DBUS `100000`）、`USART6`（裁判 `115200`）均使用循环 DMA + IDLE 中断接收，TX/RX 错误分开处理；DMA 缓冲区全部位于主 SRAM，避免与仅 CPU 可见的 CCMRAM 冲突。
- 核心只读状态采用单写者 + `osKernelLock()` 原子快照读取；遥控异常帧或离线时清零目标，急停档位（`s2=2`）锁存；`CAN1` 每 `100 ms` 检查并尝试恢复 bus-off。
- CubeMX 生成代码（`Core/`）与业务代码（`user/`）分开存放，标定任务按需动态创建，不改动常驻任务配置。

### 5. 桌面端主机测试脚本
- `tests/host/` 下包含 18 个 C/Python 回归脚本，可在 Linux 上用 GCC（开启 ASan/UBSan）直接编译运行部分 C 模块，不接开发板也能检查底盘运动/功率、IMU/VQF 状态机、温控锁存、CAN/UART 链路边界及标定工具数据格式。
- 支持 `--probes` 参数运行少量已知未修复问题的复现用例。

---

## 系统概览

```mermaid
flowchart LR
    subgraph Sensors["传感与外部链路"]
        BMI["BMI088 (SPI1 5.25MHz + INT1/INT3)"]
        IST["IST8310 (I2C3 400kHz + EXTI3)"]
        DBUS["DBUS 遥控 (USART3 100k DMA)"]
        JUDGE["裁判系统 (USART6 115.2k DMA)"]
        NAV["导航上位机 (USART1 460.8k DMA)"]
        GIMBAL["云台 / 超电 (CAN1)"]
    end

    subgraph RTOS["STM32F407 FreeRTOS 任务"]
        INS["INS_Task (High, 1kHz DRDY)\nVQF 6D/9D · 40°C温控 · 世界航向"]
        REM["Remote_Task\n模式切换 · 急停锁存"]
        CHASSIS["Chassis_Task (AboveNormal, 500Hz)\n全向解算 · PID · RLS/QCP 功率控制"]
        COM["CanCom / UartCom / Judge\n收发与 bus-off 恢复"]
        WDG["Watchdog_Task\n链路状态监视"]
    end

    subgraph Calib["离线标定（编译宏开关）"]
        CAL["PowerId / ThermalId / Calib\n64 KiB CCMRAM · Buzzer 提示"]
        STUDIO["本地 Python / Web 工具\n拉取数据 · 拟合 · 报告"]
    end

    MOTORS["4× 底盘电机 (CAN2, 500Hz)"]

    BMI & IST --> INS
    DBUS --> REM
    JUDGE & NAV & GIMBAL <--> COM
    INS -- "快照" --> CHASSIS & COM & CAL
    REM --> CHASSIS
    COM --> CHASSIS
    CHASSIS --> MOTORS
    CHASSIS -. "遥测" .-> CAL
    CAL <-. "SWD / EmberProbe" .-> STUDIO
    INS & REM & COM --> WDG
```

---

## 硬件与任务

- **主控**：`STM32F407`（Cortex-M4F，单精度 FPU，无 D-Cache；`1024 KiB Flash` / `128 KiB SRAM` / `64 KiB CCMRAM`）
- **RTOS**：CMSIS-RTOS2 / FreeRTOS（`1000 Hz` Tick，`heap_4` `32 KiB`，`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`）

| 外设 | 用途 | 参数 / 模式 |
|---|---|---|
| `SPI1` | BMI088 陀螺仪 + 加速度计 | `5.25 MHz` 阻塞读，`PC5 (INT3)` 1 kHz / `PC4 (INT1)` 400 Hz EXTI |
| `I2C3` | IST8310 三轴磁力计 | `400 kHz` Fast Mode，`PG3 (EXTI3)` 200 Hz（由 `INS_MAG_ENABLE` 控制） |
| `USART1` | 导航上位机通信 | `460800 bps`，RX Circular DMA + IDLE / TX Normal DMA |
| `USART3` | 遥控器 DBUS 接收 | `100000 bps`，RX Circular DMA + IDLE |
| `USART6` | 裁判系统收发 | `115200 bps`，RX Circular DMA + IDLE / TX Normal DMA |
| `CAN1` | 云台板与超级电容通信 | `4 ms` 周期发送 + `100 ms` bus-off 检查恢复 |
| `CAN2` | 四轮底盘电机控制 | `2 ms (500 Hz)` 控制下发与反馈解析 |
| `TIM10` / `TIM4` | IMU 恒温加热 / 蜂鸣器 | `TIM10_CH1` 温控 PWM / `TIM4_CH3` 提示音 PWM |

### RTOS 任务表

| 任务名 | 优先级 | 栈大小 | 调度方式 | 职责 |
|---|---|---|---|---|
| `ins_task` | `osPriorityHigh` | `2048 B` | 硬件 DRDY 阻塞（`5 ms` 超时） | 1 kHz IMU 采集、VQF 解算、温控、世界航向发布 |
| `chassis_task` | `osPriorityAboveNormal` | `2048 B` | `osDelayUntil(2 ms)` | 底盘运动学、PID、RLS/QCP 功率与超电控制 |
| `judge_task` | `osPriorityNormal` | `1024 B` | 信号量阻塞 + 超时 | 裁判协议解包与功率/缓冲状态发布 |
| `cancom_task` | `osPriorityNormal` | `1024 B` | `4 ms` 周期 | 云台/超电 CAN1 通信与总线恢复 |
| `remote_task` | `osPriorityLow` | `512 B` | 信号量阻塞 + 超时 | DBUS 解码、模式切换、急停与超时保护 |
| `uartcom_task` | `osPriorityLow` | `1024 B` | `2 ms` + 信号量 | 导航上位机协议帧收发 |
| `watchdog_task` | `osPriorityLow` | `512 B` | `2 ms` 周期 | `WATCH_REMOTE` / `WATCH_IMU` / `WATCH_HOST` 状态监视 |
| `calib / power_id / thermal_id` | 动态按需创建 | `1536~2048 B` | 对应标定宏非零时创建 | 离线标定用，正式比赛不创建 |

---

## 构建与运行

### 1. 交叉编译固件（CMake + Ninja + ARM GCC）

```bash
git clone git@github.com:mot423/chassis.git
cd chassis

# Debug 构建
cmake --preset Debug
cmake --build build/Debug

# Release 构建
cmake --preset Release
cmake --build build/Release
```

> 上场编译前请检查 [user/calib/calib_config.h](user/calib/calib_config.h)，确保 `CAL_ON_STARTUP`、`CHASSIS_POWER_ID_ENABLE`、`IMU_THERMAL_ID_ENABLE` 均为 `0U`。

### 2. 运行桌面端主机回归

依赖：`gcc`（支持 ASan/UBSan）、`python3`、`numpy`。

```bash
# 运行全部主机回归脚本
python3 -I tests/host/run_regression.py

# 运行单项脚本示例
python3 -I tests/host/imu_thermal_id_regression.py
python3 -I tests/host/chassis_power_id_regression.py
python3 -I tests/host/calib_regression.py
python3 -I tests/host/heater_regression.py

# 运行已知问题探针
python3 -I tests/host/run_regression.py --probes
```

### 3. 启动离线标定本地网页工具

```bash
# IMU 温漂 & 静止零偏工具（默认 http://127.0.0.1:8766）
python3 tools/imu_thermal_id_studio.py

# 底盘功率模型辨识工具（默认 http://127.0.0.1:8765）
python3 tools/chassis_power_id_studio.py
```

---

## 目录结构

```text
chassis/
├── Core/                      # STM32CubeMX 生成的外设与 FreeRTOS 初始化代码
├── Drivers/ & Middlewares/    # STM32 HAL、CMSIS-DSP 与 FreeRTOS 源码
├── user/
│   ├── algorithm/             # 算法：angle / pid / ramp / qcp / rls / vqf
│   ├── module/                # 外设与协议封装：bmi088 / ist8310 / buzzer / dwt / judge / led / motor / remote / supercapacitor / watchdog
│   ├── control/               # 控制层：chassis / heater / imu / heading / can / uart / commun / watchdog
│   ├── task/                  # FreeRTOS 常驻任务：ins_task / chassis_task / commun_task / judge_task / remote_task / watch_task
│   └── calib/                 # 离线标定模块：calib_config.h / imu_calib / imu_thermal / power_id
├── tools/                     # Python 离线拟合脚本与本地 Web 工具
├── tests/host/                # 主机端 C/Python 仿真与回归脚本
├── docs/
│   ├── offline_calib_manual.md# 离线标定与本地工具使用说明
│   ├── local_imu_solution.md  # 单板 IMU 姿态与温漂说明
│   └── engineering/           # 硬件映射 / 内存映射 / 任务表 / 通信协议 / 控制架构 / 已知缺口 / 验证状态
└── AGENTS.md                  # 协作与验证分级约定（E0–E4）
```

---

## 相关文档

- 离线标定使用手册：[docs/offline_calib_manual.md](docs/offline_calib_manual.md)
- 本地 IMU 与温漂说明：[docs/local_imu_solution.md](docs/local_imu_solution.md)
- 硬件映射与 DMA/NVIC：[docs/engineering/hardware.md](docs/engineering/hardware.md)
- 内存映射：[docs/engineering/memory-map.md](docs/engineering/memory-map.md)
- 任务调度表：[docs/engineering/task-schedule.md](docs/engineering/task-schedule.md)
- 通信链路与协议：[docs/engineering/communication.md](docs/engineering/communication.md)
- 控制架构：[docs/engineering/control-architecture.md](docs/engineering/control-architecture.md)
- 验证状态与已知缺口：[docs/engineering/verification-status.md](docs/engineering/verification-status.md) · [docs/engineering/known-issues.md](docs/engineering/known-issues.md)

---

## 当前状态与待实测项

- **已完成**：源码与外设配置核对、桌面端主机回归测试、STM32F407 ARM GCC 交叉编译，详见 [docs/engineering/verification-status.md](docs/engineering/verification-status.md)。
- **已知待完善项**：硬件看门狗（IWDG）尚未启用、跨链路健康汇总与部分历史单测仍待清理，记录在 [docs/engineering/known-issues.md](docs/engineering/known-issues.md)。
- **待实车标定/复测**：整车功率模型参数（`k1 / k2 / P0`）、冷机温漂参数、磁力计整车校准，以及长时间满载温升与任务栈高水位，需要按 [docs/offline_calib_manual.md](docs/offline_calib_manual.md) 在目标车上完成实测后再用于正式比赛。
