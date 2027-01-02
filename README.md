# Sentry Chassis — STM32F407 哨兵底盘固件

面向 RoboMaster 哨兵机器人（四轮 45° 对称全向轮）的底盘控制固件，基于 STM32F407、FreeRTOS (CMSIS-RTOS2) 与 CMake/Ninja 构建。

工程侧重于把底盘控制、板载 IMU 姿态解算、功率建模、离线标定工具、主机侧回归测试以及面向嵌入式开发的 Agent 协作规范做成一套边界清晰、可复用、可验证的实现。

---

## 核心工程特点

### 1. 统一 SI 物理量纲与显式时间语义
- `Chassis_Task` 固定 `2 ms (500 Hz)` 周期运行（`osDelayUntil`），速度环、跟随角环、驻车位置环均采用 **SI 物理单位**（`m/s`、`rad/s`、`N·m`）与显式步长 `dt_s`（底盘固定周期注入 `period_s = 0.002 s`，IMU 陀螺积分采用 DWT 实测步长）。
- **工程价值**：$K_p / K_i / K_d$ 具备明确的物理刚度与阻尼含义，可直接与四轮动力学逆解、功率模型和前馈项在同一量纲下联立；当控制频率、减速比、轮径变化或跨车移植时，无需围绕原始编码器/电流刻度重新推算经验比例，兼顾复用性与调参效率。
- 运动控制覆盖自由直控、云台跟随、普通小陀螺与独立正弦变速小陀螺、自动导航，以及小陀螺堵转自动换向、无云台切入小陀螺航向锁定和自由不限功率模式下的低速驻车保持（HOLD 位置环 + 速度阻尼）。

### 2. 模型化功率分配与多重执行器保护
- 基于电机功率模型 $P = k_1\sum\tau^2 + \sum(\tau\omega) + k_2\sum\omega^2 + P_0$，结合 **QCP 二次约束求解** 与 **RLS 参数跟踪**，协同裁判功率上限、虚拟缓冲能量环与超级电容电量完成四轮力矩分配。
- **工程价值**：相比按总指令简单等比压缩在高速小陀螺叠加平移时容易丢姿态或频繁触碰功率上限，模型化分配能在约束边界内更均衡地协调平移与自转；同时，模型参数与离线辨识工具打通，减少纯经验硬调。
- 异常与安全兜底：超级电容离线自动切换为电机反馈保守估算；不限功率模式仍保留总供电上限（`480 W`）与电机反馈温度线性降额/截断保护（`80~100 °C`）。

### 3. 硬件 DRDY 1 kHz 姿态融合、恒温容错与双航向解耦
- **硬件触发与混合精度融合**：BMI088 由 `PC5 (INT3, 1 kHz)` / `PC4 (INT1, 400 Hz)` EXTI 唤醒 `ins_task`（`osPriorityHigh`），以 DWT 实测步长驱动混合精度 **VQF**（姿态 `float` + 二阶滤波 `double`），`5 ms` 超时兜底并停喂 `WATCH_IMU`。支持通过 `INS_VQF_USE_9D` 切换 6D 或融合 IST8310（`I2C3 400 kHz` 非阻塞 `HAL_I2C_Mem_Read_IT` + `PG3 EXTI3 200 Hz`）的 9D 模式，磁力计初始化失败或连续总线异常时自动冻结 `delta` 退回 6D，零阻塞陀螺主环。
- **恒温分级容错**：`TIM10` 40 °C 恒温闭环将“瞬态读温异常”（当拍关断 PWM、保留积分）与“持续异常约 `3 s` / 超温 `≥ 60 °C`”（粘滞锁存关断）分开处理，兼顾抗瞬态干扰与热安全。
- **本地 IMU 与自动导航航向解耦**：底盘本地姿态（遥控世界系、前馈、防卡死）与自动导航世界航向（`0x1004` 雷达航向 + `0x320` 云台相对角 `0~4 ms` 有界外推）独立发布，统一按 `100 ms` 判过期并抑制依赖姿态的控制和通信帧，防止单路失效污染全局状态。

### 4. MCU 采数 + PC 辨识的离线标定链路
- 将高频采集与复杂辨识拆开：MCU 仅负责高频采样和借 `64 KiB` CCMRAM 做轻量录制，多工况拟合、时间延迟扫描、留出集验证与温漂回滞分析放在 `tools/` 的 Python 脚本与本地 Web 工具中完成，确认后的参数以配置头文件回灌固件。
- 全部标定由 [user/calib/calib_config.h](user/calib/calib_config.h) 统一开关，正式比赛全置 `0U` 时不创建标定任务、`0 B` CCMRAM 占用；开启时通过只读快照复用正式采样链路，不维护重复驱动。

| 标定项 | 板端任务 | 主机工具 | 关注点 |
|---|---|---|---|
| **底盘功率模型辨识** | `PowerId_Task`（`500 Hz` / 64 KiB CCMRAM，1600 帧） | [chassis_power_id_studio.py](tools/chassis_power_id_studio.py) | 一键自动静止 P0 + 架空自动空转 K2（五重安全熔断）、运动触发 ARM、自动拉包防重、延迟扫描与留出集验证 |
| **IMU 温漂辨识** | `ThermalId_Task`（`200 Hz` / 64 KiB CCMRAM，1400 窗） | [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 冷机基线→升温→保温→降温分段采集，低温工作区/全温区对照拟合与回滞检验 |
| **上电静止零偏校准** | `Calib_Task`（一次性动态任务，完成后退出） | 集成于 [imu_thermal_id_studio.py](tools/imu_thermal_id_studio.py) | 可选加速度计机械自检，恒温稳态确认后静态采集 10 s 零偏并交接结果 |
| **蜂鸣器状态提示** | `user/module/buzzer/`（`TIM4_CH3` PWM，主响度对齐 `4000 Hz` 谐振峰） | — | 用不同提示音区分标定启动、达温、降温、完成与安全熔断，便于脱离屏幕操作 |

> 完整操作流程见 [docs/offline_calib_manual.md](docs/offline_calib_manual.md)。

### 5. DMA/内存边界约束与主机端真实 C 回归
- **通信与内存隔离**：`USART1`（导航 `460800`）、`USART3`（DBUS `100000`）、`USART6`（裁判 `115200`）全部采用循环 DMA + `IDLE` 接收，TX/RX 错误独立隔离；DMA 缓冲全部放在主 SRAM，仅 CPU 可访问的 CCMRAM 专用于离线录制；核心共享状态采用单写者 + `osKernelLock()` 快照，避免跨层反复拷贝和读写撕裂；`CAN1` 每 `100 ms` 轮询并尝试恢复 bus-off。
- **主机侧 ASan/UBSan 回归**：算法层与外设解耦，`tests/host/` 下 18 组 C/Python 脚本直接编译真实控制/驱动/协议 C 源码，在 Linux 上开启 GCC ASan/UBSan 覆盖 BMI088 硅片状态机 + VQF 闭环、温控故障锁存、UART DMA 环绕与错误隔离、CAN/超电边界、底盘运动与驻车、以及标定二进制契约，并用 `--probes` 单独跟踪已知未关闭风险。

### 6. 面向嵌入式的四层 Agent 工程规范与控制纪律
- **四层按需加载结构**：仓库内置面向编码 Agent（Codex / Antigravity / Claude Code）的分层规范，避免单一冗长提示词污染上下文，也防止模型凭其他 STM32 系列经验臆断：
  - **L0 核心边界（[AGENTS.md](AGENTS.md)）**：定义指令与安全优先级、L0–L4 任务分级、六步工作流、Git 安全边界与 `E0–E4` 证据等级；
  - **L1 专项工程规则（`.agents/rules/01~09`）**：按修改领域触发 C/C++、内存所有权、STM32 外设、DMA/ISR 12 项审查、FreeRTOS、实时控制、故障分级（L0–L5）、CubeMX `USER CODE` 边界与测试矩阵；
  - **L2 专项审查技能（`.agents/skills/`）**：固化 DMA/RTOS/控制审查、主机仿真、STM32 调试、系统审计与回归执行手册；
  - **L3 项目事实文档（`docs/engineering/`）**：带核对日期独立记录本板硬件、内存、任务、通信、控制基线与已知缺口，和通用规则彻底解耦。
- **沉淀的工程控制思路**：
  - **审查与改码分离**：禁止顺手重构已验证的硬件时序、片选、超时值与恢复路径，错误可见性、参数调整与结构重构分阶段推进；
  - **控制周期与时间基准纪律**：任务周期与控制器采样时间保持单一常量源，明确区分固定名义 `dt` 与变采样实测 `dt`（不把固定周期 PID 机械改成变步长），不输出缺少物理定义的派生量；
  - **故障分级与宽容度边界**：将瞬态通信毛刺、链路超时、操作者急停与不可恢复故障分层处置，避免单次干扰升级为停机或误复位；
  - **标定分工与验证口径（`E0–E4`）**：坚持“MCU 采数 → 离线辨识验收 → 正式固件仅消费已验证常量”，拒绝预埋零参数死代码，并严格区分源码审查（E1）、主机回归（E2）、交叉编译（E3）与实板实测（E4），不用编译或仿真通过冒充上板正确。

---

## 待提升与已知不足

以下缺口已记录在 [docs/engineering/known-issues.md](docs/engineering/known-issues.md) 与 [docs/engineering/verification-status.md](docs/engineering/verification-status.md)，后续按阶段补齐：

- **硬件看门狗与系统级监督**：`IWDG/WWDG` 尚未启用，`Watchdog_Task` 当前为 `osPriorityLow` 且未实现关键任务集合心跳汇总，缺少异常复位原因记录，各链路超时仍由对应任务本地判定。
- **实车标定与少量遗留测试**：功率模型（`k1 / k2 / P0`）、宽温区温漂补偿、磁力计硬/软铁校准及加热 PID 仍待实车闭环定型；`tests/host/` 中存在个别未同步的历史用例及 `--probes` 已知缺陷复现用例待修复清理。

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
        CHASSIS["Chassis_Task (AboveNormal, 500Hz)\n全向逆解 · SI PID · RLS/QCP 功率控制"]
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
    INS -- "只读快照" --> CHASSIS & COM & CAL
    REM --> CHASSIS
    COM --> CHASSIS
    CHASSIS --> MOTORS
    CHASSIS -. "遥测" .-> CAL
    CAL <-. "SWD / EmberProbe" .-> STUDIO
    INS & REM & COM --> WDG
```

---

## 硬件与任务基线

- **主控**：`STM32F407`（Cortex-M4F，单精度 FPU，无 D-Cache；`1024 KiB Flash` / `128 KiB SRAM` / `64 KiB CCMRAM`）
- **RTOS**：CMSIS-RTOS2 / FreeRTOS（`1000 Hz` Tick，`heap_4` `32 KiB`，`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`）

| 外设 | 用途 | 参数 / 模式 |
|---|---|---|
| `SPI1` | BMI088 陀螺仪 + 加速度计 | `5.25 MHz` 阻塞读，`PC5 (INT3)` 1 kHz / `PC4 (INT1)` 400 Hz EXTI |
| `I2C3` | 板载 IST8310 三轴磁力计 | `400 kHz` Fast Mode，非阻塞 `HAL_I2C_Mem_Read_IT` + `PG3 (EXTI3)` 200 Hz（由 `INS_MAG_ENABLE` 控制） |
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
| `chassis_task` | `osPriorityAboveNormal` | `2048 B` | `osDelayUntil(2 ms)` | 底盘运动学、SI PID、RLS/QCP 功率与超电控制 |
| `judge_task` | `osPriorityNormal` | `1024 B` | 信号量阻塞 + 超时 | 裁判协议解包与功率/缓冲状态发布 |
| `cancom_task` | `osPriorityNormal` | `1024 B` | `4 ms` 周期 | 云台/超电 CAN1 通信与总线恢复 |
| `remote_task` | `osPriorityLow` | `512 B` | 信号量阻塞 + 超时 | DBUS 解码、模式切换、急停与超时保护 |
| `uartcom_task` | `osPriorityLow` | `1024 B` | `2 ms` + 信号量 | 导航上位机协议帧收发 |
| `watchdog_task` | `osPriorityLow` | `512 B` | `2 ms` 周期 | `WATCH_REMOTE`（蓝灯）/ `WATCH_IMU`（红灯）/ `supercap.online`（绿灯）状态监视 |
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

> 正式比赛编译前请检查 [user/calib/calib_config.h](user/calib/calib_config.h)，确认 `CAL_ON_STARTUP`、`CHASSIS_POWER_ID_ENABLE`、`IMU_THERMAL_ID_ENABLE` 均为 `0U`。

### 2. 主机侧仿真与回归测试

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

### 3. 启动离线标定本地 Web 工具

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
│   ├── algorithm/             # 纯算法库：angle / pid / ramp / qcp / rls / vqf
│   ├── module/                # 外设与协议封装：bmi088 / ist8310 / buzzer / dwt / judge / led / motor / remote / supercapacitor / watchdog
│   ├── control/               # 控制层：chassis / heater / imu / heading / can / uart / commun / watchdog
│   ├── task/                  # FreeRTOS 常驻任务：ins_task / chassis_task / commun_task / judge_task / remote_task / watch_task
│   └── calib/                 # 离线标定模块：calib_config.h / imu_calib / imu_thermal / power_id
├── tools/                     # Python 离线拟合脚本与本地 Web 工具
├── tests/host/                # 主机端 C/Python 仿真与回归脚本
├── .agents/
│   ├── rules/                 # L1 专项嵌入式工程规则（01~09）
│   └── skills/                # L2 审查、仿真、调试与回归技能手册
├── docs/
│   ├── offline_calib_manual.md# 离线标定与本地工具使用说明
│   ├── local_imu_solution.md  # 单板 IMU 姿态与温漂说明
│   └── engineering/           # L3 项目事实：硬件 / 内存 / 任务 / 通信 / 控制 / 已知缺口 / 验证状态
└── AGENTS.md                  # L0 嵌入式 Agent 核心协作与证据分级规范（E0–E4）
```

---

## 相关文档

- Agent 核心工程规范：[AGENTS.md](AGENTS.md) · 专项规则：`.agents/rules/` · 专项技能：`.agents/skills/`
- 离线标定使用手册：[docs/offline_calib_manual.md](docs/offline_calib_manual.md)
- 本地 IMU 与温漂说明：[docs/local_imu_solution.md](docs/local_imu_solution.md)
- 硬件映射与 DMA/NVIC：[docs/engineering/hardware.md](docs/engineering/hardware.md)
- 内存映射：[docs/engineering/memory-map.md](docs/engineering/memory-map.md)
- 任务调度表：[docs/engineering/task-schedule.md](docs/engineering/task-schedule.md)
- 通信链路与协议：[docs/engineering/communication.md](docs/engineering/communication.md)
- 控制架构与采样周期：[docs/engineering/control-architecture.md](docs/engineering/control-architecture.md)
- 验证状态与已知缺口：[docs/engineering/verification-status.md](docs/engineering/verification-status.md) · [docs/engineering/known-issues.md](docs/engineering/known-issues.md)
