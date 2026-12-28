# Sentry Chassis — STM32F407 哨兵底盘实时控制与离线辨识固件

[![MCU](https://img.shields.io/badge/MCU-STM32F407%20(Cortex--M4F)-blue)](#硬件与外设基线)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20%2F%20CMSIS--RTOS2-green)](#rtos-任务调度)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja%20(ARM%20GCC)-orange)](#快速开始)
[![Tests](https://img.shields.io/badge/Host%20Tests-GCC%20ASan%2FUBSan-brightgreen)](#host-仿真与回归测试)

面向 **RoboMaster 哨兵机器人（四轮 45° 对称全向轮底盘）** 的嵌入式实时控制工程，基于 **STM32F407 + FreeRTOS (CMSIS-RTOS2) + CMake/Ninja** 构建。除高实时性底盘运动与功率闭环外，本工程完整内置了 **1 kHz 硬件中断驱动的 VQF 姿态解算**、**零侵入 64 KiB CCMRAM 离线标定前端**、**EmberProbe 风格 Web 实时可视化辨识工作台** 以及 **Host 侧 ASan/UBSan 物理仿真回归体系**。

---

## 核心工程亮点

### 1. 四轮全向动力学控制与功率/超电闭环
- **统一 SI 物理单位控制链**：`Chassis_Task` 固定 `2 ms (500 Hz)` 周期运行，全套速度环、跟随角度环、驻车位置环均采用物理时间 `dt_s` 语义与抗积分饱和/积分分离设计。
- **二次约束规划功率分配（QCP + RLS）**：基于 $P = k_1\sum\tau^2 + \sum(\tau\omega) + k_2\sum\omega^2 + P_0$ 功率模型，结合裁判功率上限、虚拟缓冲能量环与超级电容电量线性 Boost（离线自动切换为电机反馈保守估算），在功率受限时最优分配平移与自转力矩。
- **实战机动与硬件保护**：
  - 支持自由直控、云台跟随、快/慢/正弦变速小陀螺、自动导航与 **小陀螺卡死自动换向**；
  - 自由不限功率模式下支持低速静止 **自动驻车（HOLD 位置环 + 速度阻尼）**，拨杆即零延迟退出；
  - 不限功率模式内置供电功率上限（`480 W`）与电机反馈温度线性降额/截断保护（`80~100 °C`）。

### 2. 1 kHz 硬件 DRDY 姿态融合与独立世界航向
- **硬件中断驱动零轮询浪费**：BMI088 由 `PC5 (INT3, 1 kHz)` 与 `PC4 (INT1, 400 Hz)` EXTI 硬件触发采样，配合 DWT 周期计数器实测积分步长 `dt` 送入混合精度 **VQF**（姿态 `float` + 滤波 `double`），中断超时 `5 ms` 自动兜底且停喂 `WATCH_IMU`。
- **6D / 9D 宏一键切换与自动降级**：通过 `INS_VQF_USE_9D` 切换纯 6D 或融合板载 IST8310（`I2C3 400 kHz` + `PG3 EXTI3 200 Hz`）的 9D 模式；磁力计初始化失败或连续总线异常时自动脱机并无感退化为 6D，绝不阻塞 1 kHz 陀螺主环。
- **片上 40 °C 恒温闭环与粘滞安全锁存**：`TIM10` PWM 驱动加热电阻，超温（`≥ 60 °C`）单次粘滞锁存、读温异常连续 12 拍（约 `3 s`）锁存并归零输出，瞬态读错当拍关断 PWM 同时保留积分。
- **本地 IMU 与自动导航航向解耦**：本地姿态快照（遥控世界系、前馈、防卡死）与自动导航世界航向（`0x1004` 雷达航向 + `0x320` 云台相对角带 `0~4 ms` 有界外推）独立发布，超期 `100 ms` 自动抑制依赖姿态的控制与通信帧。

### 3. 零侵入 CCMRAM 离线标定 + EmberProbe 风格 Web 工作台
所有离线标定由唯一总控文件 [user/calib/calib_config.h](user/calib/calib_config.h) 开关控制，**正式比赛全部置 `0U` 时严格占用 `0 B` CCMRAM、不创建任何标定线程**，且通过只读快照复用正式采集链路，无重复驱动实现。

| 标定模块 | 板端采集前端 | 主机辨识与可视化工作台 | 核心特性 |
|---|---|---|---|
| **底盘功率模型辨识** | `PowerId_Task`（`500 Hz` / 64 KiB CCMRAM，1600 帧） | [chassis_power_id_studio.py](tools/chassis_power_id_studio.py) | 无线切片拉取、延迟 $\Delta t$ 扫描、四象限激励覆盖引导、独立留出集验证、分段工作流进度条与一键导出 C 宏/离线 HTML 报告 |
| **IMU 宽温区温漂辨识** | `ThermalId_Task`（`200 Hz` / 64 KiB CCMRAM，1400 窗） | [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 5 阶段全自动免值守扫温（**加热前 0% PWM 冷机基线 20 s → 低温工作区加密平滑升温至 52 °C → 保温 30 s → 慢降温回落至 $T_{\text{cold}}+3\,^\circ\text{C}$ → 自动冻结并拉取拟合**）；支持默认 `≤42 °C` 低温工作区拟合 + 全段 52 °C 非线性对照、一阶自相关 $N_{\text{eff}}$ 95% CI 门控与回滞检验 |
| **恒温静止零偏校准** | `Calib_Task`（动态一次性线程，完成后自动交接退出） | 集成于 [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 支持加速度计机械自检、两轮恒温稳态确认、10 s / 10000 样本静止采集与实时收敛轨迹可视化 |
| **多音调蜂鸣器提示** | `user/module/buzzer/`（`TIM4_CH3` PWM + 10 ms RTOS 定时器） | — | 业务解耦的纯音频曲调模块，采用标准十二平均律音高（`G6~B7`）与多段旋律区分启动/达温/降温/完成/故障 |

> 完整标定操作步骤见 [docs/offline_calib_manual.md](docs/offline_calib_manual.md)。

### 4. 高可靠 DMA / RTOS 并发与故障安全设计
- **DMA 收发分离与零链式拷贝**：`USART1`（导航 `460800`）、`USART3`（DBUS `100000`）、`USART6`（裁判 `115200`）全部采用 **循环 DMA + IDLE 中断** 接收，TX/RX 错误严格隔离互不连带；核心只读状态采用单一写入者 + `osKernelLock()` 原子快照，杜绝中间层冗余克隆；全部 DMA 缓冲严格位于主 SRAM（`0x20000000`），与仅 CPU 可见的 CCMRAM（`0x10000000`）彻底隔离。
- **链路超时与总线自愈**：遥控残帧/离线清零不锁存、急停档位（`s2=2`）锁存；`CAN1` 每 `100 ms` 自动检测并恢复 bus-off；电机/IMU/导航失联均回退安全零输出或降级维持。
- **严格的生成代码边界**：CubeMX（`Core/`）与业务代码（`user/`）清晰分层，离线标定动态建线程不入侵 CubeMX 常驻任务配置。

### 5. Host-side ASan / UBSan 仿真与回归测试矩阵
无需目标板即可在 Linux 主机上用 GCC `AddressSanitizer + UndefinedBehaviorSanitizer` 联合编译并验证真实 C 模块：
- 覆盖 **BMI088 硅片状态机 + VQF 闭环**、**恒温器故障锁存**、**静止零偏校准**、**UART DMA 环绕与错误隔离**、**CAN 设备与超电边界**、**底盘运动学/驻车/功率辨识前后端二进制契约**、**温漂冷机基线与非线性低温截断拟合** 等 15+ 回归套件，并附带显式已知风险探针（`--probes`）。

---

## 系统架构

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

    subgraph RTOS["STM32F407 FreeRTOS 核心任务"]
        INS["INS_Task (High, 1kHz DRDY)\nVQF 6D/9D · 40°C恒温 · 世界航向"]
        REM["Remote_Task\n模式仲裁 · 急停锁存"]
        CHASSIS["Chassis_Task (AboveNormal, 500Hz)\n全向逆解 · SI PID · RLS/QCP 功率闭环"]
        COM["CanCom / UartCom / Judge\n收发与 bus-off 自愈"]
        WDG["Watchdog_Task\n链路活性监视"]
    end

    subgraph Calib["零侵入离线标定（编译宏开关）"]
        CAL["PowerId / ThermalId / Calib\n64 KiB CCMRAM · Buzzer 旋律提示"]
        STUDIO["EmberProbe Web Studio\nPython 无线拉取 · 辨识 · 报告"]
    end

    MOTORS["4× 底盘驱动电机 (CAN2, 500Hz)"]

    BMI & IST --> INS
    DBUS --> REM
    JUDGE & NAV & GIMBAL <--> COM
    INS -- "只读快照" --> CHASSIS & COM & CAL
    REM --> CHASSIS
    COM --> CHASSIS
    CHASSIS --> MOTORS
    CHASSIS -. "只读遥测" .-> CAL
    CAL <-. "SWD / EmberProbe" .-> STUDIO
    INS & REM & COM --> WDG
```

---

## 硬件与外设基线

- **主控**：`STM32F407`（Cortex-M4F，单精度 FPU，无 D-Cache；`1024 KiB Flash` / `128 KiB SRAM` / `64 KiB CCMRAM`）
- **RTOS**：CMSIS-RTOS2 / FreeRTOS（`1000 Hz` Tick，`heap_4` `32 KiB`，`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`）

| 外设 | 用途 | 关键参数 / 模式 |
|---|---|---|
| `SPI1` | BMI088 陀螺仪 + 加速度计 | `5.25 MHz` 阻塞突发读，`PC5 (INT3)` 1 kHz / `PC4 (INT1)` 400 Hz EXTI |
| `I2C3` | IST8310 三轴磁力计 | `400 kHz` Fast Mode，`PG3 (EXTI3)` 200 Hz（由 `INS_MAG_ENABLE` 门控） |
| `USART1` | 导航上位机通信 | `460800 bps`，RX Circular DMA + IDLE / TX Normal DMA |
| `USART3` | 遥控器 DBUS 接收 | `100000 bps`，RX Circular DMA + IDLE |
| `USART6` | 裁判系统收发 | `115200 bps`，RX Circular DMA + IDLE / TX Normal DMA |
| `CAN1` | 云台板与超级电容通信 | `4 ms` 周期发送 + `100 ms` bus-off 自动恢复 |
| `CAN2` | 四轮底盘电机控制 | `2 ms (500 Hz)` 控制下发与反馈解析 |
| `TIM10` / `TIM4` | IMU 恒温加热 / 蜂鸣器 | `TIM10_CH1` 温控 PWM / `TIM4_CH3` 可变音高 PWM |

### RTOS 任务调度

| 任务名 | 优先级 | 栈预算 | 调度方式 | 职责 |
|---|---|---|---|---|
| `ins_task` | `osPriorityHigh` | `2048 B` | 硬件 DRDY 阻塞（`5 ms` 超时） | 1 kHz IMU 采集、VQF 融合、温控、世界航向发布 |
| `chassis_task` | `osPriorityAboveNormal` | `2048 B` | `osDelayUntil(2 ms)` | 底盘运动学、SI PID、RLS/QCP 功率与超电闭环 |
| `judge_task` | `osPriorityNormal` | `1024 B` | 信号量阻塞 + 超时 | 裁判协议解包与功率/缓冲状态发布 |
| `cancom_task` | `osPriorityNormal` | `1024 B` | `4 ms` 周期 | 云台/超电 CAN1 通信与总线恢复 |
| `remote_task` | `osPriorityLow` | `512 B` | 信号量阻塞 + 超时 | DBUS 解码、模式切换、急停与超时保护 |
| `uartcom_task` | `osPriorityLow` | `1024 B` | `2 ms` + 信号量 | 导航上位机双向协议帧收发 |
| `watchdog_task` | `osPriorityLow` | `512 B` | `2 ms` 周期 | `WATCH_REMOTE` / `WATCH_IMU` / `WATCH_HOST` 状态监视 |
| `calib / power_id / thermal_id` | 动态按需创建 | `1536~2048 B` | 仅对应标定宏非零时创建 | 离线标定专用，正式比赛零创建 |

---

## 快速开始

### 1. 获取代码与交叉编译固件（CMake + Ninja + ARM GCC）

```bash
git clone git@github.com:mot423/chassis.git
cd chassis

# 配置并编译 Debug 固件
cmake --preset Debug
cmake --build build/Debug

# 或编译 Release 固件
cmake --preset Release
cmake --build build/Release
```

> 正式比赛前，请确认 [user/calib/calib_config.h](user/calib/calib_config.h) 中 `CAL_ON_STARTUP`、`CHASSIS_POWER_ID_ENABLE`、`IMU_THERMAL_ID_ENABLE` 全部设为 `0U`。

### 2. Host 仿真与回归测试

依赖：`gcc`（支持 ASan/UBSan）、`python3`、`numpy`。

```bash
# 运行全部 Host 回归套件
python3 -I tests/host/run_regression.py

# 运行单项核心回归示例
python3 -I tests/host/imu_thermal_id_regression.py
python3 -I tests/host/chassis_power_id_regression.py
python3 -I tests/host/calib_regression.py
python3 -I tests/host/heater_regression.py

# 运行已知风险探针（不掩盖未关闭缺口）
python3 -I tests/host/run_regression.py --probes
```

### 3. 启动离线标定可视化工作台（EmberProbe Studio）

```bash
# IMU 温漂自动扫温 & 静止零偏工作台（默认 http://127.0.0.1:8766）
python3 tools/imu_thermal_id_studio.py

# 底盘功率模型辨识工作台（默认 http://127.0.0.1:8765）
python3 tools/chassis_power_id_studio.py
```

---

## 目录结构

```text
chassis/
├── Core/                      # STM32CubeMX 生成的外设与 FreeRTOS 初始化代码
├── Drivers/ & Middlewares/    # STM32 HAL、CMSIS-DSP 与 FreeRTOS 源码
├── user/
│   ├── algorithm/             # 纯算法库：angle / pid / ramp / qcp / rls / vqf
│   ├── module/                # 硬件与协议抽象：bmi088 / ist8310 / buzzer / dwt / judge / led / motor / remote / supercapacitor / watchdog
│   ├── control/               # 核心控制层：chassis / heater / imu / heading / can / uart / commun / watchdog
│   ├── task/                  # FreeRTOS 常驻任务：ins_task / chassis_task / commun_task / judge_task / remote_task / watch_task
│   └── calib/                 # 零侵入离线标定：calib_config.h / imu_calib / imu_thermal / power_id
├── tools/                     # Python 离线辨识脚本与 EmberProbe 风格 Web Studio
├── tests/host/                # Host 侧 C/Python 物理仿真与 ASan/UBSan 回归套件
├── docs/
│   ├── offline_calib_manual.md# 三合一离线标定与工作台操作手册
│   ├── local_imu_solution.md  # 单板 IMU 姿态与温漂专项设计方案
│   └── engineering/           # 硬件映射 / 内存映射 / 任务表 / 通信协议 / 控制架构 / 已知缺口 / 验证基线
└── AGENTS.md                  # 嵌入式工程协作与证据分级规范（E0–E4）
```

---

## 工程文档索引

- 离线标定与 Web 工作台手册：[docs/offline_calib_manual.md](docs/offline_calib_manual.md)
- 本地 IMU 与温漂技术方案：[docs/local_imu_solution.md](docs/local_imu_solution.md)
- 硬件映射与 DMA/NVIC 基线：[docs/engineering/hardware.md](docs/engineering/hardware.md)
- 内存映射与资源基线：[docs/engineering/memory-map.md](docs/engineering/memory-map.md)
- RTOS 任务调度表：[docs/engineering/task-schedule.md](docs/engineering/task-schedule.md)
- 通信链路与协议总览：[docs/engineering/communication.md](docs/engineering/communication.md)
- 控制架构与采样周期：[docs/engineering/control-architecture.md](docs/engineering/control-architecture.md)
- 验证状态与已知缺口：[docs/engineering/verification-status.md](docs/engineering/verification-status.md) · [docs/engineering/known-issues.md](docs/engineering/known-issues.md)

---

## 验证口径与当前状态

本仓库遵循 `E0–E4` 分级证据规范（详见 [AGENTS.md](AGENTS.md)）：
- **已完成（E1–E3）**：源码与硬件资源映射核对、Host 侧 ASan/UBSan 仿真回归、STM32F407 ARM GCC 交叉编译与内存段确认。
- **持续实车标定项（E4）**：整车质量/摩擦系数与功率模型参数（`k1 / k2 / P0`）、冷机上电运动温漂复测、磁力计整车硬/软铁校准及长时间满载温升与栈高水位实测，须按 [docs/offline_calib_manual.md](docs/offline_calib_manual.md) 在目标车上完成闭环确认后再投入正式赛程。
