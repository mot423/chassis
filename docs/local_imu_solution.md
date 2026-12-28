# 本地 IMU 姿态精度、温控安全与抗扰动解决方案

> **编制/整合日期**：2026-12-16（整合原 `问题.md` 与 `ins_calibration_thermal_plan.md`；与融合系统方案对齐）  
> **适用范围**：STM32F407IGH6 哨兵底盘单板本地 IMU 链路（`../user/module/bmi088`、`user/control/imu/`、`user/control/heater/`、`user/algorithm/calibration/`、`user/algorithm/vqf/`、`user/task/ins_task/`、`tests/host/`）  
> **系统分工**：
> - **本文为本地单板 IMU 解决方案**：覆盖“静态 10 分钟漂不到 0.1°，但小陀螺高速转 40 秒差 100°+”的根因排查、BMI088 与实时采样重构（模块一）、温控安全容错（模块二）、零偏不确定度口径（模块三）、40 °C 目标温度、宽温区温补与时间对齐（模块四）、偏心安装（模块五）及车体碰撞观测防护（模块六）；
> - **融合系统级航向方案**（底盘 / 云台 / 导航三端雷达世界系互补滤波、`0x320` 相对角、云台无扰 `transmute` 与云台 IMU 反推长期兜底）见 [`imu_fusion_heading_plan.md`](imu_fusion_heading_plan.md)。
>
> **模块分级与状态**：
> - **模块一（BMI088 驱动、DRDY/DWT 采样与实时性基线，L4）**：已落地至当前工作区，待 E4 上板验证；
> - **模块二（温控故障锁存与读温失败保护，L4）**：已落地至当前工作区，待 E4 单独验证；
> - **模块三（零偏不确定度口径拆分与收紧，L1/L2）**：已落地至当前工作区，待 E4 验证；
> - **模块四（温补）/ 模块五（偏心）/ 模块六（碰撞观测防护）**：**仅保留设计，默认不实现**，待实测数据证明必要后另立阶段。
>
> **证据基线**：源码核对 **E1**；主机回归 **E2**；ARM 交叉编译 **E3**；DRDY 实测 `gyr_dt` 分布、40 °C 预热与稳态表现、PID 整定、读温无效窗口时长、`k_T`、杆臂 `r` 与碰撞冲击幅值/时长均为 **E4 待上板实测**。

---

## 0. 问题背景、范围与硬性边界

### 0.1 问题背景与历史 5 大隐患对齐状态（E1）
典型现象：**“静态 10 分钟漂不到 0.1°，但小陀螺高速转 40 秒差 100°+”**——静态表现排除了静态零偏不准，问题集中在高速旋转/强振动工况（10~15 rad/s 转 40 s 累计 23,000°~34,000°，100° 仅占总转角 0.3%~0.5%，等效平均误差 2.5 °/s）。

| # | 原始隐患 | 当前源码状态（E1） | 本文对应位置 |
|---|---|---|---|
| 1 | SPI1 过慢（328 kHz）+ 逐字节阻塞读 + 任务优先级倒挂 + 软件双精度 + 固定 `dt = 0.001f` 丢拍 | **已修复（待 E4）**：SPI1 提至 `5.25 MHz` 突发读、`ins_task` 提至 `osPriorityHigh`、INT3/INT1 硬件 DRDY + DWT 实测 `gyr_dt`、温度降频至 `0.25 s` | **模块一（第 1 节）** |
| 2 | BMI088 陀螺仪 Z 轴灵敏度（Scale Factor，出厂公差典型 `±1%`、温漂 `±0.03 %/K`）未标定 + `36 °C` 温控裕量偏小 | **比例因子未标定（待 8.1 定位实验量化）**；目标温度规划升至 `40.0 °C`（当前 `bias_config.h:21` 仍为 `36.0f`） | **第 4 节、6.5 节、8.1 节** |
| 3 | 无合理机械减振导致的高频振动整流（VRE / g-sensitivity，典型 `0.05 (°/s)/g`） | **芯片侧已强化，机械侧待 E4 治理**：已改加速度 `OSR4 (~40 Hz) / ±24 g`、陀螺 `±2000 °/s`；ADC 前 MEMS 机械整流不可靠软件复原，仍须高刚度居中或高阻尼减振治本 | **模块一、模块五、模块六** |
| 4 | VQF 单精度 IIR 截断 + 先验标准差过大 + 运动零偏/倾角拉偏担忧 | **已修复 + 机理修正**：① IIR 保留 `double` 消除 `b0 ≈ 3.47e-7` 截断；② 先验标准差已拆收；③ **机理修正**：VQF 惯性系低通对匀速向心项衰减 `~1.6e-3`（~0.1° 振荡），6D 竖直轴几乎冻结，**不再改动 `motionBiasEstEnabled` 与 `tauAcc`** | **模块一、模块三、模块五（6.1 节）** |
| 5 | `INS_Task` 先读加速度再查 `ACC_STATUS` 的 DRDY 顺序 Bug | **已修复（待 E4）**：改为 PC4（INT1）硬件 EXTI 标志直接触发读取 | **模块一（第 1 节）** |

> **边界提示**：单颗 6D MEMS 在连续高速小陀螺 40 s（70~90 圈）后的工程极限通常仍在 `1°~5°`。若需全模式长时间近零漂移，需配合融合系统方案 [`imu_fusion_heading_plan.md`](imu_fusion_heading_plan.md)（雷达世界系互补滤波与第 8.1 节云台 IMU + `0x320` 扩展）。

### 0.2 纳入范围
1. **模块一（BMI088 与实时采样基线）**：SPI1 `5.25 MHz` 突发读、`OSR4 / ±24 g / ±2000 °/s`、INT3/INT1 EXTI DRDY、DWT 实测 `gyr_dt`、`ins_task` 提级 `osPriorityHigh`、VQF 二阶 IIR 保留 `double`（第 1 节）。
2. **模块二（温控故障锁存与读温失败保护）**：最高优先级安全缺陷修复（第 2 节）。
3. **模块三（零偏不确定度口径拆分与收紧）**：消除语义混用、收紧启动先验（第 3 节，收益见 3.2）。
4. **目标温度设定为 40 °C**：`TEMP_TARGET_C = 40.0f` 规划与上板预热/稳态/重标复核（第 4 节）。
5. **模块四（宽温区零偏温补与时间对齐）**：仅设计与标定规程，默认不实现（第 5 节）。
6. **模块五（偏心安装）**：机械治理优先 + 先量化后决策，默认不实现软件杆臂补偿（第 6 节）。
7. **模块六（车体碰撞 IMU 观测防护）**：保留详细方案、数学原理、弊端边界与实测决策门槛，默认不实现（第 7 节）。

### 0.3 明确不改动项（在模块一已落地基线之上）
- **不再改动 VQF 参数与算法结构**（保持 `motionBiasEstEnabled = true`、`tauAcc = 3.0f` 默认值，保留模块一已落地的 `vqf_double_t = double` 混合精度与 `updateGyrDt()` 接口）。
- **不再改动 BMI088 驱动标称物理量输出**（保留模块一已落地的 `bmi088_driver.c` 配置与接口）。
- **不再改动 CubeMX `.ioc`、`../Core` 生成代码、FreeRTOS 线程栈/优先级**（保留模块一已落地的 SPI1 16 分频与 `ins_task` `osPriorityHigh`）。
- **温控周期保持 `HEATER_CONTROL_PERIOD_S = 0.25 s` 不变**，PID 结构保持现状。温度寄存器每 1.28 s 刷新，同一样本被零阶保持约 5 个周期；由于 `heater_update()` 传入真实 `dt`，积分累计 `Σe·0.25 s ≈ e·1.28 s`，与“仅在新数据时按 1.28 s 更新”等价，P 项亦等价，无增益失真。前提是 `HEATER_KD = 0`（若启用 D 项，会在新样本到来时出现单拍尖峰，须另行处理）。
- **暂不做陀螺比例因子 `GYR_SCALE_*` 写入固件**：当前无转台/无可信多圈角度基准，仅在 6.5 节与 8.1 节提供定圈正反转定位实验以量化其占比。
- 不引入“冷机先用 VQF 零偏、到温后硬切离线零偏”与“`±0.5~1 °C` 窄带温漂拟合”。

## 1. 模块一：BMI088 驱动、硬件 DRDY/DWT 采样与实时性基线（L4，已落地待 E4）

### 1.1 原问题根因（对应 0.1 节隐患 1、3、4、5）
- **SPI1 过慢与逐字节阻塞读**：原 `Core/Src/spi.c:49` 为 256 分频（`328.125 kHz`），旧驱动每 1 ms 逐字节读 24 字节耗时 `~0.75~0.85 ms`，叠加热敏读取与任务抢占极易丢拍，固定 `VQF_GYR_DT = 0.001f` 在高速旋转下直接积分出上百度误差。
- **任务优先级倒挂**：原 `ins_task` 仅 `osPriorityNormal`，低于 `chassis_task`（`osPriorityAboveNormal`）。
- **加速度 DRDY 检查顺序 Bug**：原实现先读加速度数据寄存器（自动清 `drdy_acc`）再查 `ACC_STATUS`，导致绝大多数新加速度样本被跳过，`updateAcc()` 实际频率远低于 `400 Hz`。
- **单精度 IIR 系数截断**：原 `VQF_SINGLE_PRECISION` 将 `vqf_double_t` 设为 `float`，在 `tauAcc = 3.0 s`、`accTs = 0.0025 s` 下 `b0 ≈ 3.47e-7` 严重截断。
- **抗振寄存器配置不足**：旧加速度计采用 `OSR2`（~80 Hz 带宽），对高频滚子/电机振动抗混叠较弱，且缺少饱和样本检测与机械自检路径。

### 1.2 已落地的 BMI088 与实时采样改动清单（E1 源码核对）
| 改动项 | 落点位置 | 当前实现基线（E1） |
|---|---|---|
| **SPI1 提速 + 整帧突发读** | `Core/Src/spi.c:49`、`../user/module/bmi088/bmi088_driver.c` | `SPI_BAUDRATEPRESCALER_16`（APB2 84 MHz → **5.25 MHz**，BMI088 上限 10 MHz）；改为 `read_burst()` 整帧突发读，大幅压缩总线占用 |
| **BMI088 抗振量程与带宽配置** | `user/module/bmi088/bmi088_driver.c:46-59` | 加速度计：`400 Hz ODR` + **`BMI088_ACC_BWP_OSR4`**（`-3 dB` 带宽约 `40 Hz`）+ **`±24 g`**（`BMI088_ACC_RANGE_24G`，防冲击单边削波）；陀螺仪：`1000 Hz ODR / 116 Hz` 带宽 + **`±2000 °/s`**（`BMI088_GYRO_RANGE_2000`） |
| **饱和检测与机械自检** | `user/module/bmi088/bmi088_driver.c:204-221,316-342,608-622` | `decode_vec3()` 检测 `INT16_MIN/INT16_MAX` 输出 `saturated` 标志（`ins_task.c:115` 丢弃饱和加速度样本）；`bmi088_init(true)` 支持赛前静止加速度机械自检 + 陀螺 BIST + `rate_ok` 复核 |
| **硬件 EXTI DRDY 同步** | `user/control/imu/ins_drdy.h/.c`、`user/task/ins_task/ins_task.c:62,72,103-118` | 由 BMI088 **INT3（PC5 / EXTI9_5，1 kHz）** 驱动陀螺采样、**INT1（PC4 / EXTI4，400 Hz）** 标志驱动加速度采样（首拍或超时兜底才经 SPI 查 `ACC_STATUS`），彻底修复原 DRDY 顺序 Bug；等待超时 `5 ms` 兜底且超时不喂 `WATCH_IMU` |
| **DWT 实测 `gyr_dt` 积分** | `user/task/ins_task/ins_task.c:77-94`、`user/algorithm/vqf/vqf.h:30` | 由 DWT 周期计数器实测相邻 INT3 间隔 `dt_us`（合法窗 `200~20000 µs`，超界或超时恢复首拍回退 `VQF_GYR_DT`），调用 `updateGyrDt()` 消除固定周期假设误差 |
| **任务提级与温度降频** | `Core/Src/freertos.c:55`、`user/task/ins_task/ins_task.c:122-136` | `ins_task` 优先级提至 **`osPriorityHigh`**（高于 `chassis_task`）；片上温度仅每 `HEATER_CONTROL_PERIOD_S = 0.25 s` 读一次，不再 1 kHz 轮询 `0.78 Hz` 温度寄存器 |
| **VQF 混合精度修复** | `user/algorithm/vqf/vqf.h:10-26`、`../user/algorithm/vqf/vqf.c` | 姿态与矩阵运算走单精度 FPU + CMSIS-DSP，二阶 Butterworth IIR 系数与状态保留 `vqf_double_t = double` 消除 `b0` 截断；保留 `motionBiasEstEnabled = true`、`tauAcc = 3.0f` 默认参数不变 |

### 1.3 上板验证要点（E4，见 8.3 验收矩阵）
- 统计 `INS_Task` 连续运行期间的 `dt_us` 均值/最大值/超窗次数、INT3 超时次数与 `accel_sample.saturated` 计数，确认 `1 kHz` 陀螺与 `400 Hz` 加速度无系统性丢拍。
- 结合 8.1 节“低速 vs 高速 + 正反转定圈定位实验”，剥离模块一修复后剩余的动态航向误差来源（比例因子 vs VRE 振动整流）。

---

## 2. 模块二：温控故障锁存与读温失败保护（L4，已落地待 E4）

### 2.1 现状缺陷（改造前 E1，已在工作区修复待 E4）
| # | 位置 | 缺陷 |
|---|---|---|
| D1 | `user/control/heater/heater.c:50-61` | 任意单拍温度无效（NaN、`< -40 °C`、`> 125 °C`）或 `dt` 非法即永久锁存，只能 `heater_init()` 清除；`INS_Task` 运行期不会再调用 `heater_init()`。 |
| D2 | `user/task/ins_task/ins_task.c:128` | `(void)heater_update(...)` 丢弃返回值，故障不可见。 |
| D3 | `user/task/ins_task/ins_task.c:125-129` | `bmi088_read_temp()` 持续失败时**根本不调用** `heater_update()`，TIM10 占空比冻结在上一次输出，存在持续加热失控风险。 |
| D4 | `user/task/ins_task/calib_task.c:154-162` | `have_temp` 置真后若读温失败，继续用**陈旧 `sensor_temp_c`** 驱动 PID。 |
| D5 | `user/task/ins_task/calib_task.c:193` | 同一陈旧 `sensor_temp_c` 继续传入 `cal_session_push()`，预热阶段可能用旧值累计“温度稳定”次数，采样阶段用旧值做温度漂移判定。 |
| D6 | `user/task/ins_task/calib_task.c:140` | `!have_temp` 期间**每 1 ms 读一次温度**；若直接对每次失败计数，几毫秒即触发锁存。 |
| D7 | `user/task/ins_task/ins_task.c:167-170` + `calib_task.c:46-53` | 校准中超温 → `heater_update()` 返回 `false` → 校准失败 → `startup_ready()` 回退路径**再次调用 `heater_init()` 清除超温锁存并重新使能加热**，破坏“超温硬锁存”的安全前提。 |

### 2.2 故障分级与容错策略（对齐 `07-fault-recovery.md`）
| 异常类型 | 当拍动作 | 锁存策略 |
|---|---|---|
| **超温**：`isfinite(T) && T >= TEMP_LIMIT_C`（60 °C）且 `T <= 125 °C` | PWM 立即归零、清积分 | **单次立即锁存，且 `heater_init()` 不可清除**（本次上电周期内粘滞，仅 MCU 复位清除） |
| **瞬态无效**：`bmi088_read_temp() != BMI088_OK`、NaN、`< -40 °C`、`> 125 °C`、`dt` 非法 | PWM 立即归零、不更新积分、`invalid_streak++` | **按控制周期计数**（每个 0.25 s 周期至多计 1 次）；连续达到 `HEATER_INVALID_FAULT_LIMIT = 12U`（≈ 3.0 s ≥ 2 × 1.28 s 温度刷新周期）锁存；期间任一有效读数清零计数并恢复闭环 |
| **偏离目标**：有效读数但 `|T - TEMP_TARGET_C| > TEMP_TOL_C` | 正常 PID | 不锁存，仅状态位 `temp_in_tol = false` |
| **初始化失败**：`HAL_TIM_PWM_Start() != HAL_OK` | PWM 保持 0 | 锁存 `HEATER_FAULT_INIT`，`heater_init()` 可重试清除 |

> **阈值依据**：BMI088 温度寄存器每 1.28 s 刷新；加速度计软复位/上电（含 `bmi088_init(true)` 自检路径）后首个有效温度出现前可能持续返回 `0x80` 无效码（**E0，须上板记录开机 `invalid_streak` 峰值确认**）。原方案 `4 × 0.25 s = 1.0 s` 小于一个刷新周期，存在开机误锁风险，故改为 3.0 s。瞬态无效期间 PWM 已为 0，延长锁存门限不降低安全性。

### 2.3 接口设计（`../user/control/heater/heater.h`）
```c
#ifndef SENTRY_CHASSIS_HEATER_H
#define SENTRY_CHASSIS_HEATER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    HEATER_FAULT_NONE = 0,
    HEATER_FAULT_INIT,          /* PWM 启动失败，heater_init 可重试清除 */
    HEATER_FAULT_OVERTEMP,      /* 超温，本次上电周期内粘滞，heater_init 不清除 */
    HEATER_FAULT_SENSOR_STREAK  /* 连续无效温度/读温失败达到门限 */
} heater_fault_t;

typedef struct
{
    heater_fault_t fault;
    uint8_t invalid_streak;     /* 当前连续无效控制周期数 */
    bool has_valid_temp;        /* 自 heater_init 起是否收到过有效温度 */
    bool temp_in_tol;           /* 最近一次有效温度满足 |T - TEMP_TARGET_C| <= TEMP_TOL_C */
    float last_valid_temp_c;
    float last_output;          /* 最近一次输出 [0, HEATER_OUT_MAX]，故障/瞬态无效时为 0 */
} heater_status_t;

/* 使能 TIM10_CH1 PWM 并清除非超温故障；已锁存超温时保持 PWM 为 0 并返回 false。 */
bool heater_init(void);
/* 每个温控周期至多调用一次（与 heater_report_read_error 二选一）。
 * 返回 true：未锁存（含瞬态无效当拍停加热）；false：已锁存故障。 */
bool heater_update(float temperature_c, float sample_period_s);
/* 本温控周期 bmi088_read_temp() 失败时调用：当拍关断 PWM 并累计 1 次。返回值同 heater_update。 */
bool heater_report_read_error(void);
void heater_stop(void);
/* 只读快照，供调试观测（EmberProbe/RTT）。 */
void heater_get_status(heater_status_t *out);

#endif
```

**接口契约变化**：
- `heater_init()`：新增“超温锁存不可清除”语义（修复 D7）。首次上电静态区为零，不影响正常启动。
- `heater_update()`：单拍无效不再立即返回 `false`；仍保持“返回 `false` ⇒ 已锁存”的既有契约，`../../task/ins_task/calib_task.c` 的 `break` 退出逻辑与 `../tests/host/calib_regression.py` 保持兼容。
- `heater_update()` 与 `heater_report_read_error()` 共用同一私有函数处理 `invalid_streak` 与锁存，避免重复。
- 新增常量（`../user/control/imu/bias_config.h`）：
  ```c
  #define HEATER_INVALID_FAULT_LIMIT  12U  /* 连续无效温控周期锁存门限，按 0.25 s 周期约 3.0 s（≥ 2 × 1.28 s 温度刷新周期） */
  ```

### 2.4 `heater.c` 实现要点
```c
static void heater_fault_latch(heater_fault_t fault);      /* 置故障、清积分/previous_error、PWM=0、last_output=0 */
static bool heater_invalid_cycle(void);                     /* PWM=0、不动积分、streak++，达门限锁存 SENSOR_STREAK */

bool heater_init(void)
{
    if (heater_state.fault == HEATER_FAULT_OVERTEMP)
    {
        heater_stop();
        return false;
    }
    /* 原 PID 初始化；状态清零（fault/streak/has_valid_temp）；PWM 置 0 后启动 */
}

bool heater_update(float temperature_c, float sample_period_s)
{
    if (heater_state.fault != HEATER_FAULT_NONE) { heater_stop(); return false; }

    if (isfinite(temperature_c) && temperature_c >= TEMP_LIMIT_C && temperature_c <= 125.0f)
    {
        heater_fault_latch(HEATER_FAULT_OVERTEMP);
        return false;
    }
    if (!isfinite(temperature_c) || temperature_c < -40.0f || temperature_c > 125.0f
        || !isfinite(sample_period_s) || sample_period_s <= 0.0f)
    {
        return heater_invalid_cycle();
    }

    heater_state.invalid_streak = 0U;
    heater_state.has_valid_temp = true;
    heater_state.last_valid_temp_c = temperature_c;
    heater_state.temp_in_tol = fabsf(temperature_c - TEMP_TARGET_C) <= TEMP_TOL_C;
    /* 原 PID 计算与 CCR 写入保持不变，额外记录 last_output */
    return true;
}
```
> 瞬态无效当拍**不更新积分**、保留既有积分值；恢复后首拍沿用原 PID 计算（`previous_error` 不清零，`HEATER_KD = 0` 时无影响）。

### 2.5 `../user/task/ins_task/ins_task.c` 温控段（原 120~131 行）
```c
static bool heater_ok;   /* 文件级，供调试观测 */

const uint32_t heater_elapsed_ticks = now_tick - last_heater_tick;
if ((float)heater_elapsed_ticks * 0.001f >= HEATER_CONTROL_PERIOD_S)
{
    float temp_c = 0.0f;
    if (bmi088_read_temp(&temp_c) == BMI088_OK)
    {
        imu_temperature_c = temp_c;
        heater_ok = heater_update(imu_temperature_c, (float)heater_elapsed_ticks * 0.001f);
    }
    else
    {
        heater_ok = heater_report_read_error();   /* 修复 D2/D3：读温失败也关断 PWM 并计数 */
    }
    last_heater_tick = now_tick;
}
```
- 周期门控不变，保证每 0.25 s 至多计数一次。
- `startup_ready()` 结构不变；D7 由 `heater_init()` 超温粘滞语义修复，回退路径 `(void)heater_init()` 在超温后返回 `false` 且 PWM 保持 0，姿态解算照常继续。

### 2.6 `../../task/ins_task/calib_task.c` 读温改造（原 137~165、193 行）
1. **读温改为周期门控（修复 D6）**：删除 `!have_temp` 时每拍读温的条件，仅在 `heater_update_due`（首拍）或距上次温控 `>= HEATER_CONTROL_PERIOD_S` 时读温：
   - 成功：`sensor_temp_c = temp_c; have_temp = true; temp_fresh = true;` 并调用 `heater_update(sensor_temp_c, dt)`；
   - 失败：`temp_fresh = false;` 调用 `heater_report_read_error()`，**不再用陈旧温度驱动 PID（修复 D4）**；
   - 任一返回 `false`：`break` 结束校准（沿用现有失败路径与错误提示音）；
   - 两种情况均更新 `last_heater_tick = now_tick; heater_update_due = false;`。
2. **陈旧温度不进入校准统计（修复 D5）**：向 `cal_session_push()` 传入 `temp_fresh ? sensor_temp_c : NAN`。
3. **`calibration_session.c` / `calibration.c` 对非有限温度的处理**（最小改动）：
   - `CAL_SESSION_WARMUP`：到达观测时刻且 `!isfinite(temp_c)` 时 `stable_n = 0U` 并返回 `CAL_BUSY`（不建立/不比较参考温度）；
   - `CAL_SESSION_SAMPLE`：`gyro_cal_push()` 在 `!isfinite(temp_c)` 时**跳过温度统计**（不更新 `temp_count/mean/min/max`，不做漂移判定），陀螺/加速度统计照常；持续失败由加热器 3 s 锁存终止校准。
   - 不改变 `CAL_GAP`（20 ms）判据：读温失败不阻断陀螺推送，避免单次毛刺触发间隔失败。

### 2.7 模块二回归测试
- 新增 heater 主机单测（桩 `tim.h`/`__HAL_TIM_*`）：
  - 单次无效 → PWM=0、返回 `true`、streak=1；有效读数后 streak 清零并恢复输出；
  - 连续 11 次无效不锁存，第 12 次锁存 `SENSOR_STREAK` 并返回 `false`；
  - `T >= 60 °C` 单次锁存 `OVERTEMP`；随后 `heater_init()` 返回 `false` 且 CCR=0；
  - `SENSOR_STREAK` / `INIT` 故障可被 `heater_init()` 清除；
  - `heater_report_read_error()` 与 `heater_update()` 共享计数（交替调用）。
- 扩展 `../tests/host/calib_regression.py`：读温失败时不调用 `heater_update`、调用 `heater_report_read_error`；`!have_temp` 期间读温频率受周期门控；`cal_session_push` 收到 `NAN`；预热阶段 NaN 清零 `stable_n`；采样阶段 NaN 跳过温度统计。
- 现有断言 `heater_calls == 2`（校准失败回退再 init）保持成立。

---

## 3. 模块三：零偏不确定度口径拆分与收紧（L1/L2，已落地待 E4）

### 3.1 现状（改造前 E1，已在工作区修复待 E4）
- `vqf.c:121,984`：`biasSigmaInit = 0.5 °/s` → `biasP0 = 2500 (cdeg/s)²`。
- `bias_config.h:8-9`：`GYR_BIAS_SIGMA = GYRO_SIGMA_MIN = 0.0175 rad/s`（≈1.0 °/s）→ `setBiasEstimate()` 写入 `biasP ≈ 10053 (cdeg/s)²`，方差为 VQF 未校准默认值的 4 倍。
- `calibration.c:14,124-131`：同一常量同时充当“静止采样单样本噪声验收上限”与“传给 VQF 的先验标准差”，并把单样本标准差直接写入 `result->sigma`，语义混用。

### 3.2 预期收益（修正评估，E1 推导）
- `biasP` 每个加速度步长（400 Hz）按 `biasV = 0.0025 (cdeg/s)²` 回涨（≈1 (cdeg/s)²/s，上限 `biasP0`）；静止测量权重 `biasRestW = 9²/0.0025 + 9 ≈ 32409`。
- 先验等效静止样本数 `≈ biasRestW / P0`：`0.0026 rad/s`（P0≈222）约 146 样本 ≈ 0.37 s；`0.0010 rad/s`（P0≈33）约 990 样本 ≈ 2.5 s。**静止数秒内 restBiasEst 即主导，先验松紧影响仅限启动初期**。
- 6D 模式运动中竖直轴零偏权重 `biasVerticalW = biasMotionW / 1e-4`，航向轴零偏在运动中几乎冻结，**收紧先验对 yaw 漂移影响很小**。
- 结论：本模块主要价值是**消除语义混用、避免启动初期水平轴零偏被过度修改**；不作为航向精度改进项。

### 3.3 代码改动
**(1) `../user/control/imu/bias_config.h`**（替换原 8~9 行）
```c
#define CAL_GYR_SIGMA_MAX    0.0175f  /* 静止校准单样本三轴最大标准差验收上限，单位 rad/s（≈1.0 °/s），剔除振动污染 */
#define GYR_BIAS_PRIOR_SIGMA 0.0026f  /* 离线固定零偏传给 VQF 的先验标准差，单位 rad/s（≈0.15 °/s） */
#define GYRO_SIGMA_MIN       0.0010f  /* 传给 VQF 的零偏标准差下限，亦为启动校准结果的标准差，单位 rad/s（≈0.057 °/s），须 > 0 */
```

**(2) `calibration.c`**
- `gyro_cal_default()`：`.max_gyr_sigma = CAL_GYR_SIGMA_MAX`。
- `gyro_cal_finish()`：验收仍用单样本标准差；`result->sigma` 直接取 `GYRO_SIGMA_MIN`（10000 点均值标准误差约 3e-5 rad/s，必然被下限托底，且样本相关性使其偏乐观，故不再计算）：
  ```c
  const float gyro_sigma = max_sigma(gyro_cal->gyr_n, gyro_cal->gyr_m2);
  if (gyro_sigma > gyro_cal->config.max_gyr_sigma) {
      return CAL_GYR_NOISE;
  }
  ...
  result->sigma = GYRO_SIGMA_MIN;  /* 恒温现场标定残差由上电重复性/零偏不稳定性主导 */
  ```
- `calib_task.c:203` 的 `fmaxf(result->sigma, GYRO_SIGMA_MIN)` 保留作消费端防御。

**(3) `ins_task.c:166`**
```c
gyro_bias_sigma = fmaxf(GYR_BIAS_PRIOR_SIGMA, GYRO_SIGMA_MIN);
```

**(4) 测试**
- `tests/host/calib_regression.py:221`：`GYR_BIAS_SIGMA` → `GYR_BIAS_PRIOR_SIGMA`。
- 新增真实 `calibration.c` 用例：单样本噪声超 `CAL_GYR_SIGMA_MAX` 返回 `CAL_GYR_NOISE`；合格时 `result->sigma == GYRO_SIGMA_MIN`。

---

## 4. 目标温度设定（40 °C）与上板复核（E4）

1. **目标温度**：规划设定为 `TEMP_TARGET_C = 40.0f`（距 `TEMP_LIMIT_C = 60 °C` 保留 20 °C 安全裕量），不做前置被动稳态峰值摸底与分支决策。**源码核对（E1）**：当前 `user/algorithm/calibration/bias_config.h:21` 仍为 `36.0f`，须在上板执行本节复核并同步重标 40 °C 零偏时一并切换。
2. **预热与稳态复核（E4）**：
   - 冷机上电确认在 `CAL_WARMUP_S = 180 s` 内能够升温并稳定在 `40.0 ± 0.5 °C`（覆盖 `2 × 5` 次稳定观测）；
   - 运行小陀螺期间观察 `imu_temperature_c` 与 `heater_status.last_output`，确认未触底失锁；
   - 如超调（`≥ 1.0 °C`）或稳态波动（`≥ ±0.3 °C`）偏大，再保持 `0.25 s` 周期不变微调 `HEATER_KP` / `HEATER_KI`（先 `KI = 0` 调 `KP`，再加 `KI` 消静差）。
3. **40 °C 恒温点重标 `GYR_BIAS_X/Y/Z`**：临时 `CAL_ON_STARTUP = 1U` 完成预热与 10 s 静止采集，回填 `../user/control/imu/bias_config.h` 后改回 `0U`。

---

## 5. 模块四：宽温区零偏温补与时间对齐设计（仅设计，默认不实现）

### 5.1 问题背景、机理与三层应对路线

#### 现状核对（E1）
| 启动路径 | 零偏启用时机 | 冷机预热段影响 |
|---|---|---|
| `CAL_ON_STARTUP = 0U`（比赛默认） | `startup_ready()` 启动即加载恒温点固定零偏 `GYR_BIAS_X/Y/Z`，不等待 `heater_status.temp_in_tol` | 冷机到温前即使用恒温标定值，瞬时零偏误差为 $\mathbf{k}_T \cdot (T - T_{\text{ref}})$ |
| `CAL_ON_STARTUP = 1U`（静态标定） | `cal_session` 经两轮温度稳定观测（`±TEMP_TOL_C` 连续 `TEMP_STABLE_N` 次）后才进入静止采样 | 已有到温门控，但仅用于赛前标定 |

#### 为什么不能单靠 VQF 吸收冷机温漂（E1 推导）
- 静止时 `restBiasEst` 会追踪当前零偏；一旦开始运动，6D 模式下 `biasVerticalForgettingFactor = 1e-4` 使竖直轴零偏基本冻结。
- 最坏工况：冷机静止数十秒，VQF 将冷态零偏学入 `restBiasEst`；随后车体立即运动，芯片继续升温，零偏持续漂移而 z 轴估计几乎不动，误差全部积分进航向角。
- 因此，温补必须在 `updateGyrDt()` **之前**扣除，使 VQF 仅面对近乎与温度无关的残差零偏。

#### 量级估算（E0，按 BMI088 典型 $|k_T| \approx 0.00026\text{ rad/(s}\cdot\text{°C)} \approx 0.015\text{ °/s/°C}$）
- **不补偿**：20 °C 升至 36 °C（$\Delta T = 16\text{ °C}$），零偏误差约 `0.24 °/s`，60 s 航向漂移约 `14°`。
- **实测温度线性补偿**：即使存在 1~2 °C 读数与热传导滞后，残差约 `0.015~0.03 °/s`，60 s 航向漂移可压至约 `1~2°`。
- **PID 超调/未稳的影响**：线性补偿绑定的是**实测温度 $T$** 而非目标温度；只要超调未超出 $\pm\Delta T_{\max}$，超调段同样随实测 $T$ 同步扣除，**PID 暂态不稳不破坏补偿公式本身**（主要影响标定稳态判据与双芯片瞬态热梯度）。

#### 启用前提与三层递进路线
比赛常规流程中准备阶段若已上电预热，冷机工况很少出现（**E0，按赛程确认**）。按“先测后建、按需升级”分三层实施：
1. **第一层（运维 + 实测门禁，默认采用）**：
   - 准备阶段尽早上电预热；
   - 可选小改动：在 `heater_status.temp_in_tol` 连续稳定达到门限后置位只读状态 `thermal_ready`（或蜂鸣器提示一声），供操作手/上层知晓已达恒温态，不阻塞姿态输出；
   - 按 8.3 第 6 项实测“冷机上电立即运动”前 60 s 航向漂移。若漂移可接受则止步于此。
2. **第二层（主方案：实测温度线性温补，默认不实现）**：
   - 仅当 8.3 第 6 项漂移不可接受时另立阶段（L2）实施 5.2 节设计；
   - 先上线系数全为 `0.0f` 的等价框架并完成 E2/E3 回归，再按 5.4 规程实测写入显著的 `k_T`。
3. **第三层（扩展分支：热梯度/动态滞后项 $k_{dT}\cdot dT/dt$）**：
   - 仅当第二层在冷机自然升温对照测试（5.4 节）与冷机运动复测中仍因双芯片热传导滞后不达标时，另立阶段审批评估。

> **明确排除的做法**：
> - 禁止冷机时阻塞 `INS_Task` 等待到温再出姿态（比赛要求上电立即可用）；
> - 禁止用 `TEMP_TARGET_C` 替代实测温度 $T$，禁止用 `temp_in_tol` 开关补偿（等价于第 0 节已排除的到温硬切，会产生零偏跳变）。

---

### 5.2 第二层：线性温补模型、接口与数据流（实现时遵循）

#### 模型
$$\boldsymbol{\omega}_{\text{comp}} = \boldsymbol{\omega}_{\text{raw}} - \mathbf{k}_T \cdot \operatorname{clamp}(T - T_{\text{ref}}, \pm\Delta T_{\max})$$

#### 文件与配置边界
- 预处理函数置于独立头文件 `user/algorithm/calibration/gyro_preprocess.h`，**不放入 `../user/control/imu/bias_config.h`**（配置头不承载代码）：
  ```c
  /* user/algorithm/calibration/gyro_preprocess.h */
  static inline void gyro_temp_offset(float offset[3], float temp_c)
  {
      const float dt = fminf(fmaxf(temp_c - GYR_BIAS_REF_TEMP_C,
                                   -GYR_BIAS_TEMP_DELTA_MAX_C),
                             GYR_BIAS_TEMP_DELTA_MAX_C);
      offset[0] = GYR_BIAS_TEMP_COEFF_X * dt;
      offset[1] = GYR_BIAS_TEMP_COEFF_Y * dt;
      offset[2] = GYR_BIAS_TEMP_COEFF_Z * dt;
  }
  ```
- 配置项（`../user/control/imu/bias_config.h`）：
  - `GYR_BIAS_REF_TEMP_C`：离线零偏 $b_0$ 对应的参考温度（°C）；
  - `GYR_BIAS_TEMP_COEFF_X/Y/Z`：三轴温漂斜率（`rad/(s·°C)`），**安全默认 `0.0f`**（未实测写入前补偿恒为 0，与现状严格等价）；
  - `GYR_BIAS_TEMP_DELTA_MAX_C`：允许补偿的最大温差半宽（°C），**取 5.4 实际标定覆盖的温度跨度，不做外推**（低于标定下限时按边界钳位补偿，残差记入验收记录）。

#### 有效性与容错状态机（`../user/task/ins_task/ins_task.c` 与 `calib_task.c` 保持一致）
| 运行场景 | 补偿偏移 `gyro_temp_bias[3]` 行为 | 说明 |
|---|---|---|
| 启动初态（尚未收到有效温度） | 保持 `{0, 0, 0}` | 规避 `ins_task.c:61,123` 开机前 0.25 s 未读温以及芯片复位初期返回 `0x80` 无效码时，误把初始 `imu_temperature_c = 0.0f` 当 0 °C 补偿；实现时可参考 `../../task/ins_task/calib_task.c` 在 `../user/task/ins_task/ins_task.c` 增加首拍立即读温 |
| 读温成功且加热器未锁存 | 按新实测温度重算偏移，并记录 `last_valid_temp_tick = now_tick` | 按 0.25 s 温控周期更新，1 kHz 采样直接复用 |
| 读温失败 / 无效，且加热器未锁存、`(now_tick - last_valid_temp_tick) <= 3000U` | **保持**上一次有效偏移 | 与 3 s 锁存窗口对齐；板级热时间常数为分钟级，短时保持误差极小，避免冷机下突然归零引发 $k_T\cdot\Delta T$ 零偏跳变 |
| 加热器已锁存故障，或有效温度超时 `> 3000 ms` | 偏移清零 `{0, 0, 0}`（跳过补偿） | 防止陈旧或失控温度长期污染角速度 |

#### 数据流与拍内一致性（E1）
- **`../user/task/ins_task/ins_task.c`**：读温位于 `updateGyrDt()`（L93）与 `gyro_z` 发布（L147）之间。必须在读完陀螺后（L90）立即计算并暂存 `gyro_comp[3] = gyro_sample.data - gyro_temp_bias`，同一拍内 `updateGyrDt(gyro_comp, gyr_dt)` 与 `gyro_z = gyro_comp[2] - current_gyro_bias[2]` **必须复用同一份 `gyro_comp`**，避免拍内前半用旧偏移、后半用新偏移。
- **`../../task/ins_task/calib_task.c`**：静止采样经同一预处理后再送入 `cal_session_push()`，标定所得 $b_0$ 自动折算到 $T_{\text{ref}}$；单拍 `temp_fresh == false` 时遵循同一“短时保持 / 锁存清零”规则。
- **可选只读诊断位（不介入补偿）**：
  - `thermal_ready`：`heater_status.temp_in_tol` 连续稳定达到门限后置真；
  - `thermal_transient`：基于 ≥ 10 s 窗口估算的 $|dT/dt|$ 超过阈值（如 `0.05 °C/s`，**E0 待实测定限**）时置真，仅用于日志与上层航向置信度提示。

---

### 5.3 高频 IMU（1 kHz）与极低频温度（0.78 Hz）的时间戳对齐设计

BMI088 温度传感器位于**加速度计芯片（Acc die）**内（陀螺为独立 Gyro die），片上刷新周期为 **1.28 s**（0.78 Hz）、分辨率 `0.125 °C/LSB`，**无硬件 DRDY 中断、无片上时间戳**，软件每 `0.25 s` 轮询一次。必须将**在线实时端**与**离线辨识 / `dT/dt` 端**分别设计：

#### 1. 在线实时端：采用零阶保持（ZOH），禁止插值/外推与多余滤波
- **纯时间错位误差量级（E0 核算）**：
  - 片上刷新相位未知引入平均滞后 `0.64 s`（范围 `[0, 1.28 s]`），`0.25 s` 轮询再叠加平均 `0.125 s`，合计平均滞后 $\tau_{\text{lag}} \approx 0.76\text{ s}$（最坏约 `1.53 s`）。
  - 滞后引起的瞬时零偏误差 $\delta b(t) \approx k_T \cdot \frac{dT}{dt} \cdot \tau_{\text{lag}}$，对整个升温过程积分得总航向误差：
    $$\Delta\psi_{\text{lag}} = \int \delta b(t)\,dt = k_T \cdot \tau_{\text{lag}} \cdot \Delta T_{\text{total}}$$
  - 按典型 $k_T \approx 0.015\text{ °/s/°C}$、20 °C 温升计算，**全程累计航向误差仅约 `0.23°`**，比双芯片物理热传导滞后（数秒至数十秒）小 1~2 个数量级。
- **为什么不做在线插值/外推/低通**：
  - **禁止缓存 IMU 做线性内插**：等待下一帧温度会引入 `1.28 s` 姿态与角速度延迟，破坏实时控制环。
  - **禁止用相邻刷新差分做实时外推**：`0.125 °C` 量化步长导致差分噪声达 `±0.1 °C/s`，既放大噪声，又会在加热停止/超调拐点反向出错。
  - **不必加一阶低通平滑**：快速升温时每 1.28 s 跳变约 `0.3~0.6 °C`，对应零偏阶跃仅 `0.005~0.01 °/s`，远低于 1 kHz 陀螺本底噪声（约 `0.05~0.1 °/s` RMS）；低通反而增加 1~2 s 滞后。
- **在线时序保障**：陀螺读取、温控读取、VQF 更新与航向发布均在 `INS_Task` **单线程串行执行**（E1），无跨任务并发撕裂；配合 5.2 节的“首拍防零值 + 拍内复用 `gyro_comp` + `last_valid_temp_tick` 保鲜期”即可闭环。

#### 2. 离线日志与标定端：避开 1.28 s 阶梯平台，做窗口/沿对齐
- **严禁直接按 0.25 s 轮询间隔对温度做相邻差分**：1.28 s 刷新周期下连续约 5 拍读到同一数值，相邻差分会出现“4 拍 0 + 1 拍巨大尖峰”的假导数。
- **统一时间基准采集**：所有日志统一打单调 `tick_ms`（`osKernelGetTickCount()` 或 DWT 换算）：
  - 陀螺：`(t_ms, ω_x, ω_y, ω_z)`（日志带宽受限时可按 10~100 ms 盒式均值降采样）；
  - 温度与加热：`(t_ms, T_raw, T_valid, heater_last_output)`。
- **对齐方法**：
  - **5.4 准静态标定**：稳态下 $dT/dt \approx 0$，10 s 均值对 ±1 s 时间错位不敏感，**天然免对齐**。
  - **冷机自然升温动态辨识**：
    - **同窗均值 + 半周期平移（推荐）**：对陀螺与有效温度按同一 `10 s` 窗口（覆盖 ~8 个刷新周期）求均值，对齐到窗口中心 $t_c$，并将温度序列整体向过去平移 $\Delta t \approx 0.76\text{ s}$ 消除 ZOH 系统延迟；
    - **跳变沿法（快速升温段补充）**：提取每次 `T_raw` 发生数值跳变的时刻 $t_{\text{edge}}$，以 $t_{\text{edge}} - 0.125\text{ s}$ 估计真实刷新时刻，再线性插值到陀螺窗口中心 $t_c$。

#### 3. 物理热滞后与时间错位的统一（第三层扩展依据）
- 对 Acc die 与 Gyro die 间的一阶热传导滞后 $\tau_{\text{thermal}}$（**E0，量级待测**），一阶泰勒展开有：
  $$T_{\text{gyro}}(t) \approx T_{\text{acc}}(t - \tau_{\text{thermal}}) \approx T_{\text{acc}}(t) - \tau_{\text{thermal}}\frac{dT}{dt}$$
- 扩展模型：
  $$\boldsymbol{\omega}_{\text{comp}} = \boldsymbol{\omega}_{\text{raw}} - \mathbf{k}_T \cdot \operatorname{clamp}(T - T_{\text{ref}}, \pm\Delta T_{\max}) - \mathbf{k}_{dT} \cdot \frac{dT}{dt}$$
  其中 **$k_{dT}\cdot dT/dt$ 项在数学上同时吸收 0.76 s 采样/ZOH 滞后与双芯片物理热传导滞后**，无需在实时端强行重构亚秒级温度时间戳。
- **若启用第三层，在线 `dT/dt` 计算规范**：
  - 用固定长度环形缓冲区按 `1 s` 步长记录最近 `12~16 s` 的 `(tick_ms, T_valid)`（静态内存 `< 150 B`）；
  - 用窗口头尾差分或窗口最小二乘斜率计算 $dT/dt$（覆盖 ≥ 8 个 1.28 s 刷新周期，将 `0.125 °C` 量化误差压至 `< 0.01 °C/s`）；
  - 开机窗口未填满（`< 10 s`）或温度无效超时（`> 3 s`）时复位缓冲并置 $dT/dt = 0$，平滑退化为纯静态线性补偿。

---

### 5.4 `k_T` 标定与动态验证规程（E4）

#### A. 准静态多档标定
1. 冷机静止，以 4~5 °C 步进设定加热目标，总跨度 ≥ 15 °C；**升温、降温各扫一遍**以检查热滞后/回滞。
2. **到温稳态判据（防 PID 暂态污染）**：每档到温后同时满足 **稳定 ≥ 3 min**、**最近 60 s 内 $|dT/dt| < 0.01\text{ °C/s}$**、**`heater_status.last_output` 无大幅振荡**（若 PID 未稳则继续等待或先按第 4 节整定 `HEATER_KP/KI`），再采 10 s 陀螺均值与温度均值。
3. 最小二乘拟合斜率，写入固件的判据：
   - 量级合理：$|k_T| \le 0.001\text{ rad/(s}\cdot\text{°C)}$（BMI088 典型约 `±0.00026`）；
   - **按斜率 95% 置信区间判定**：区间不含 0 才写入；区间含 0 说明温漂不显著，保持 `0.0f`（不使用 $R^2$ 门限——真实斜率小时 $R^2$ 天然偏低）；
   - 升温/降温两组斜率差异显著时说明回滞主导，不写入。

#### B. 冷机自然升温动态对照（检验 Acc/Gyro 双芯片热梯度）
1. 冷机静止上电，启用常规加热，全程按 5.3 节日志格式记录至恒温稳态。
2. 用 5.3 节“10 s 同窗均值 + 半周期/跳变沿对齐”分别做单变量（仅 $T$）与双变量（$T$ + $dT/dt$）回归：
   - 若动态拟合斜率与准静态 $k_T$ 一致且残差小，说明第二层静态线性补偿已足够；
   - 若动态/静态差异显著或 $k_{dT}$ 显著，说明双芯片热梯度主导，须在评估第三层前保留该组数据作依据。

#### C. 闭环复测
- 准静态标定与冷机快速升温工况的热梯度不同，写入 `k_T` 后**必须用 8.3 第 6 项“冷机上电立即运动”工况复测前 60 s 航向漂移**，确认相比未补偿有明确净改善后方能定版。

---

## 6. 模块五：偏心安装（机械优先 + 先量化后决策）

### 6.1 机理修正与源码核对（E1 + 推导）
- **加速度计向心项对倾角影响很小**：VQF 在惯性系对加速度做二阶低通（`vqf.c:604-606`，`tauAcc = 3 s`，截止约 0.075 Hz）。机体系固定的向心加速度在惯性系中以自转频率旋转（12 rad/s 时约 1.9 Hz），衰减约 `(0.075/1.9)² ≈ 1.6e-3`；`r = 0.1 m` 时残差约 0.02 m/s²，对应约 0.1° 量级、均值为零的振荡。`motionBiasEst` 使用同一滤波后量，污染同样被抑制。**原方案“离心力拉歪 roll/pitch 并污染零偏”的判断不成立。**
- **偏心对陀螺的真实影响是 g 敏感度**：BMI088 陀螺线加速度灵敏度典型约 `0.05 (°/s)/g`；偏心造成的机体系常值向心加速度（`r = 0.1 m`、12~20 rad/s 时 1.5~4.1 g）会整流出约 0.07~0.2 °/s 的直流伪零偏，且在固定安装下表现为一个与旋转方向无关的偶函数项（$\propto \omega_z^2$）。**加速度计杆臂补偿无法消除该项**。
- **量程与带宽现状（E1 修正）**：核对 `user/module/bmi088/bmi088_driver.c:46-59`，当前实际配置为加速度计 **`±24 g`（`BMI088_ACC_RANGE_24G`）、400 Hz ODR / OSR4（-3 dB 带宽约 40 Hz）**，陀螺 **`±2000 °/s`、1000 Hz ODR / 116 Hz 带宽**。原“±6 g 易饱和”前提已过时，常规偏心向心加速度远未触及 `±24 g` 上限，仅极端硬冲击可能触发饱和丢弃（`ins_task.c:115`）。

### 6.2 治理策略
1. **机械优先（推荐，唯一能同时降低 g 敏感度与冲击风险的手段）**：C 板 BMI088 尽量靠近旋转中心（水平偏心 `< 3 cm`）；高刚度支架、无悬臂共振；线束留松弛弧度。
2. **先量化**：按 6.4 节多转速聚窗采集估算 `r`，同步记录 `accel_sample.saturated` 计数、`roll/pitch` 振荡幅值，并按 6.5 节做定圈正反转实验分离 g 敏感度影响。仅当 `|r| > 3 cm` 且拟合稳定、且实测倾角偏移/饱和/中心线加速度需求确实超限时，再另立阶段评估在线软件补偿。
3. **软件补偿保留设计，默认不实现**：分为 6.3 节加速度计杆臂补偿（默认关闭）与 6.5 节陀螺侧评估，不在未量化前预埋死代码。

### 6.3 在线加速度计杆臂补偿设计（保留设计，默认不实现）
1. **坐标系与符号严格定义**：
   - 设 $\mathbf{r} = (r_x, r_y, 0)$ 为 **IMU 传感器坐标系下，从底盘参考中心指向 IMU 敏感芯片中心的位移向量（单位 m）**（反向定义会使向心误差放大一倍）。
   - 因加速度计测得比力 $\mathbf{f} = \mathbf{a} - \mathbf{g}$，且 $\boldsymbol{\omega}\times(\boldsymbol{\omega}\times\mathbf{r}) = (\boldsymbol{\omega}\cdot\mathbf{r})\boldsymbol{\omega} - |\boldsymbol{\omega}|^2\mathbf{r}$，在 `updateAcc()` 前反解底盘参考中心比力：
     $$\mathbf{f}_{\text{center}} = \mathbf{f}_{\text{imu}} + |\boldsymbol{\omega}|^2\mathbf{r} - (\boldsymbol{\omega}\cdot\mathbf{r})\boldsymbol{\omega}$$
   - 只要 C 板与底盘刚性固连、$\mathbf{r}$ 固定指向底盘几何中心，该式对**原地小陀螺**与**小陀螺 + 高速平移**均严格成立（仅在跨云台/底盘非刚体连接时失效）。
2. **明确不加切向项 $\dot{\boldsymbol{\omega}}\times\mathbf{r}$**：1 kHz 陀螺数值差分求 $\dot{\boldsymbol{\omega}}$ 会将高频噪声放大 `1000×`，加滤波又引入相位滞后；启停切向瞬态已由 VQF `tauAcc = 3 s` 充分抑制，保留切向项弊大于利。
3. **带宽与群延迟匹配（防高频振动平方整流）**：
   - 加速度计 OSR4 带宽约 `40 Hz`，陀螺带宽 `116 Hz`。若直接用 1 kHz 瞬时陀螺平方，40~116 Hz 机械振动噪声会被平方整流为直流假加速度（$\overline{(\omega_0 + n)^2} = \omega_0^2 + \sigma_n^2$）。
   - 必须对**已去零偏（及温补）的 $\boldsymbol{\omega}$** 维护一个轻量一阶低通（截止频率约 `25~40 Hz`，匹配 OSR4 带宽与群延迟）得到 $\boldsymbol{\omega}_{\text{lpf}}$，再用 $\boldsymbol{\omega}_{\text{lpf}}$ 计算向心项。
4. **异常保护与零开销短路**：
   - 陀螺超时、读失败或 `gyro_sample.saturated == true` 时**直接跳过补偿**（严禁用陈旧或饱和角速度平方）；
   - 配置参数校验 $|\mathbf{r}| \le 0.3\text{ m}$，并对补偿向量幅值做安全限幅；
   - 默认 `r = {0, 0, 0}` 时直接短路返回，零浮点开销且与现状严格等价。
5. **独立头文件概念接口**（不放入 `../user/control/imu/bias_config.h`）：
   ```c
   static inline void acc_lever_arm_comp(float f_out[3], const float f_in[3],
                                         const float w_lpf[3], const float r[3],
                                         bool w_valid)
   {
       f_out[0] = f_in[0]; f_out[1] = f_in[1]; f_out[2] = f_in[2];
       if (!w_valid || (r[0] == 0.0f && r[1] == 0.0f && r[2] == 0.0f)) return;

       const float w2 = w_lpf[0] * w_lpf[0] + w_lpf[1] * w_lpf[1] + w_lpf[2] * w_lpf[2];
       const float wr = w_lpf[0] * r[0] + w_lpf[1] * r[1] + w_lpf[2] * r[2];
       f_out[0] += w2 * r[0] - wr * w_lpf[0];
       f_out[1] += w2 * r[1] - wr * w_lpf[1];
       f_out[2] += w2 * r[2] - wr * w_lpf[2];
   }
   ```

### 6.4 杆臂 `r` 的量化与标定软算法（E4，MCU 聚窗 + 离线脚本求解）
遵循“MCU 高频前端聚合 + 主机脚本白盒拟合”分工，避免单转速公式受底盘动态抬头/重力泄漏污染：
1. **MCU 高频聚合输出**：静止及各匀速旋转档位内，每 `50~100 ms` 同步输出一次聚合包：
   `(t_ms, f_mean[3], acc_sat_cnt, ω_mean[3], ω_sq_mean[3], roll, pitch)`。
   其中非线性项 $\overline{\omega_z^2}$ 必须在 MCU 端**逐拍平方后再求均值**（避免转速波动时以 $(\bar\omega_z)^2$ 替代 $\overline{\omega_z^2}$）。
2. **离线脚本白盒回归（推荐 2~3 个转速档 × 正反转）**：
   - 静止采 3~5 s 得 $\bar{\mathbf{f}}_{\text{rest}}$；在 2~3 个匀速档（如 `6 / 10 / 14 rad/s`）正转、反转各采 3~5 s；
   - 以 $\bar f_x - \bar f_{x,\text{rest}}$ 对 $-\overline{\omega_z^2}$ 做线性回归（$f_y$ 同理），输出斜率 $r_x, r_y$、截距、95% 置信区间及正反转残差对比：
     - 截距显著非零或呈非线性 → 存在底盘动态倾角变化（重力泄漏）或支架弹性变形；
     - 正反转明显不对称 → 存在未稳态切向加速度或机械松动。
   - 单转速快速交叉核对式：
     $$r_x = -\tfrac{1}{2}\left(\tfrac{\bar f_{x,cw}-\bar f_{x,rest}}{\overline{\omega_{z,cw}^2}} + \tfrac{\bar f_{x,ccw}-\bar f_{x,rest}}{\overline{\omega_{z,ccw}^2}}\right),\quad r_y \text{ 同理}$$
   - `r_z` 在平面自转下不可观测，保持 `0.0f`。

### 6.5 偏心引起的陀螺 g 敏感度辨识思路（E4，正反转正交分离）
- 固定偏心下向心加速度在机体系方向不变、大小正比于 $\omega_z^2$，其经陀螺 g 敏感度整流的航向伪零偏是**偶函数（正反转同号）**：$\delta\omega_{z,g} \approx c_g\cdot\omega_z^2$；而比例因子误差是**奇函数（正反转异号）**：$\delta\omega_{z,s} = s\cdot\omega_z$。
- **定圈正反转实验**：底盘原地匀速正转 $N$ 圈、反转 $N$ 圈回到同一机械/激光标记点，记同向航向误差 $e_{\text{cw}}, e_{\text{ccw}}$：
  - **反对称部分** $\tfrac{e_{\text{cw}} - e_{\text{ccw}}}{2}$ → 锁定陀螺比例因子误差（含微量安装倾角 $\cos\theta$ 误差）；
  - **对称部分** $\tfrac{e_{\text{cw}} + e_{\text{ccw}}}{2}$ → 锁定零偏残差 + 偏心 g 敏感度 / 振动整流（随 $\omega_z^2$ 增长）。
- **处置原则**：优先通过机械居中减小偏心（唯一治本）；仅当结构不可改动且多转速定圈实验证明显著的 $c_g\cdot\omega_z^2$ 漂移时，另立阶段在陀螺侧评估二阶补偿，不寄希望于加速度计杆臂补偿改善航向。

---

## 7. 模块六：车体碰撞下的 IMU 观测防护与权衡（仅设计，默认不实现）

### 7.1 现状防护与真实漏洞（E1 源码核对）

**当前工程已具备的基础防护：**
- 硬件量程余量：`bmi088_driver.c:46-59` 已配置加速度计 **`±24 g`（OSR4 ~40 Hz 抗混叠）**、陀螺 **`±2000 °/s ≈ 34.9 rad/s`（116 Hz 带宽）**。
- 饱和与静止保护：`ins_task.c:115` 已丢弃 `accel_sample.saturated` 样本；`vqf.c:589` 撞击瞬间自动清除 `restDetected`，防止静止零偏学习被污染。
- 航向防本地 IMU 绑架：`world_heading` 自动导航世界系已彻底脱离底盘本地 IMU 融合，仅由雷达 `0x1004` 与云台 `0x320`（带 `0~4 ms` 有界外推）直接合成；碰撞导致本地 IMU 丢角或失效时不影响自动导航世界航向。

**碰撞工况下的 3 个真实漏洞：**
1. **未饱和的强冲击直接灌入 `updateAcc()`（最大隐患）**：碰撞常产生 `3~15 g`、持续 `20~100 ms` 的剧烈横向冲击，远未达到 `±24 g` 饱和，会完整进入 VQF 惯性系低通并拉偏 `roll/pitch` 与水平零偏。
2. **陀螺削顶与高频冲击整流造成 `yaw` 永久阶跃**：6D VQF 无磁力计，硬撞触发 `gyro_sample.saturated` 或 MEMS 冲击整流时，本地航向 `ψ_IB` 会残留永久误差；目前 `ins_task.c:89-94` 尚未记录或上报 `gyro_sample.saturated`。
3. **支架共振振铃与瞬态通信中断**：悬臂/低阻尼共振会在撞后继续颤数十毫秒，排线微松可能导致 SPI 瞬态读错。

### 7.2 数学原理（E1 + 推导）

1. **为什么 VQF 的 `tauAcc = 3 s` 挡不住碰撞冲量**
   - `vqf.c:322-331` 采用二阶巴特沃斯低通（阻尼比 $\zeta = \tfrac{\sqrt{2}}{2}$，$\omega_n = \tfrac{\sqrt{2}}{\tau_{\text{acc}}}$），其连续时间冲激响应为：
     $$h(t) = \frac{2}{\tau_{\text{acc}}}\,e^{-t/\tau_{\text{acc}}}\sin\!\left(\frac{t}{\tau_{\text{acc}}}\right), \qquad t \ge 0$$
   - 撞击时长 $T_s \approx 20\sim 100\text{ ms} \ll \tau_{\text{acc}} = 3\text{ s}$，低通滤波器看到的近似是强度等于速度突变 $\Delta\mathbf{v}^I = \int_0^{T_s} \mathbf{a}_{\text{shock}}^I(t)\,dt$ 的狄拉克冲激，产生倾角观测误差：
     $$\Delta\theta(t) \approx \frac{\Delta v}{g}\cdot \frac{2}{\tau_{\text{acc}}}\,e^{-t/\tau_{\text{acc}}}\sin\!\left(\frac{t}{\tau_{\text{acc}}}\right)$$
   - 峰值出现在撞后 **$t_{\text{peak}} = \tfrac{\pi}{4}\tau_{\text{acc}} \approx 2.36\text{ s}$**，最大倾角偏差 $\Delta\theta_{\max} \approx \tfrac{0.645\,\Delta v}{g\,\tau_{\text{acc}}}$（$\Delta v = 2\text{ m/s}$ 约 `2.5°`，$\Delta v = 4\text{ m/s}$ 约 `5.0°`，按 $e^{-t/3}$ 拖尾约 `9 s`）。与匀速小陀螺的零均值交流向心项不同，碰撞存在**非零净冲量**，任何线性低通都无法消除。
2. **对 `motionBiasEst` 的连带污染**
   - `vqf.c:674-679` 的水平零偏观测残差直接包含倾角修正角速度 $\pm\text{acc\_earth}_{x/y}/T_s \approx \dot{\theta}_{\text{corr}}$。撞后 `0~2.36 s` 单向爬坡阶段会被卡尔曼更新误吸进水平轴零偏 `state.bias[0..1]`，随后回落阶段再反向拉回，引起数秒水平零偏扰动（竖直轴因 `biasVerticalForgettingFactor = 1e-4` 几乎不受影响）。
3. **模长门控（Shock Gating）的有效性与误差上界**
   - 任意姿态下 $\|\mathbf{f}_{\text{imu}}\| = \|\mathbf{a}_{\text{inertial}} - \mathbf{g}\|$，满足 $\bigl|\|\mathbf{f}_{\text{imu}}\| - g\bigr| \le \|\mathbf{a}_{\text{inertial}}\|$（水平碰撞时 $\|\mathbf{f}_{\text{imu}}\| = \sqrt{g^2 + a_{\text{shock}}^2}$）。
   - 冲击窗口内跳过 `updateAcc()` 等价于置观测方差 $R_{\text{acc}} \to \infty$，将灌入二阶低通的有效冲量硬截断为 $\Delta\mathbf{v}_{\text{eff}} = \mathbf{0}$。
   - 门控期间纯靠 1 kHz `updateGyrDt()` 积分维持姿态，水平误差仅取决于残余零偏：取 $|\delta b| \le 0.2\text{ °/s}$、静默尾窗 $T_{\text{gate}} = 0.15\text{ s}$，窗口内纯陀螺误差 $|\delta\theta_{\text{gyr}}| \le |\delta b|\cdot T_{\text{gate}} \approx 0.03^\circ$，相比 `2.5~5°` 冲量拉偏改善近两个数量级。
4. **陀螺饱和与 `yaw` 不可观测性**
   - 超量程 $[t_1, t_2]$ 内继续积分饱和值的丢角 $\Delta\psi_{\text{sat}} = \int_{t_1}^{t_2}(\omega_z - \operatorname{sgn}(\omega_z)\omega_{\max})\,dt$ 远小于丢弃样本（按 0 处理）的丢角 $\int_{t_1}^{t_2}\omega_z\,dt$，故**饱和时必须继续积分**。
   - 重力对绕 $z$ 轴旋转不变（$\mathbf{R}_z(\Delta\psi)\mathbf{g} = \mathbf{g}$），6D 本地航向 `ψ_IB` 无法自愈丢角；自动导航下 `world_heading` 已完全不依赖底盘本地 IMU，直接由雷达 `0x1004` 与 `0x320` 合成世界航向（前提是上位机在碰撞点云畸变时可靠置 `valid = 0`）。
5. **高频硬冲击非线性整流（VRE）**
   - MEMS 陀螺在强冲击下存在 $\delta\omega_{\text{rect}} \approx \mathbf{k}_g^T\mathbf{a}_{\text{shock}} + \mathbf{a}_{\text{shock}}^T\mathbf{K}_{g^2}\mathbf{a}_{\text{shock}}$；即使高频振铃零均值，平方项 $\overline{a^2} > 0$ 也会整流成直流假角速度脉冲，ADC 前畸变无法由数字滤波复原，只能靠机械结构衰减高频冲击能量。

### 7.3 详细防护方法（保留设计，默认不实现）

1. **加速度计冲击门控（在 `ins_task.c:115-118` 调用 `updateAcc()` 前，不动 `vqf.c`）**
   - **触发条件**：`accel_sample.saturated` 或 $\bigl|\|\mathbf{f}_{\text{imu}}\| - g\bigr| > a_{\text{th}}$（如 $\|\mathbf{f}_{\text{imu}}\| \notin [0.4g, 2.2g]$，**E0，须按实车剧烈机动日志定限**）；若需补齐等模长盲区，可叠加相邻样本跃变率 $\|\mathbf{f}[k] - \mathbf{f}[k-1]\| > \Delta f_{\text{th}}$。
   - **静默尾窗（Holdoff）**：触发后跳过 `updateAcc()`，并保持 `holdoff = 50~150 ms`（待结构主振铃衰减后恢复）。
   - **防死锁兜底**：设置最大连续屏蔽时长 `T_max = 500~1000 ms`；超限后强制恢复 `updateAcc()`，防止持续异常加速/传感器漂移导致水平姿态长期失去重力锚定。
2. **陀螺饱和与航向观测策略**
   - `gyro_sample.saturated == true` 时**保持送入 `updateGyrDt()`**（绝不丢弃积分）；
   - 新增只读诊断统计 `gyro_sat_count`、`acc_shock_count`、`last_shock_tick`（必要时可派生 `collision_detected` 供上层脱困使用）；
   - `world_heading` 已彻底解除本地 IMU 残差锁死风险；碰撞保护重心在上位机侧（点云畸变或重定位期间必须严格置 `0x1004.valid = 0`，避免坏帧被直接采信）。
3. **硬件与结构防线（优先级高于软件门控）**
   - 避免悬臂薄板或低阻尼软胶造成 20~100 Hz 持续共振；优先高刚度贴近底盘主梁安装，或采用高阻尼低 Q 值专用减振柱并保证线束留松弛弧度；
   - 排线加锁扣防撞击瞬断，撞击测试时同步核查 `WATCH_IMU`、SPI 读错与 `heater_status.invalid_streak`。

### 7.4 方案弊端与失效边界（决策前必须逐项评估）

| # | 弊端 / 风险 | 机理与典型失效场景 | 缓解与决策建议 |
|---|---|---|---|
| 1 | **误触发导致加速度长期断续屏蔽** | 门限过紧时，大偏心高速小陀螺（如 $r=0.08\text{ m}, 15\text{ rad/s}$ → 合模长 $2.06 g$）、急加减速或过减速带持续触发 `holdoff`，进入“屏蔽 → 撞 `T_max` 强放行 → 再屏蔽”抖动 | 门限必须高于实车最剧烈机动峰值并留裕量；偏心大时先机械居中或做杆臂补偿 |
| 2 | **破坏 VQF 内部 IIR 的固定时间假设（E1 副作用）** | `vqf.c:606,652` 的 `accLpState` 与 `motionBiasEstRLpState` 按固定 `accTs = 2.5 ms` 递推；跳过 `updateAcc()` 100 ms 等价于冻结内部滤波时间，若撞击伴随剧烈甩尾旋转，恢复瞬间旋转矩阵低通失步会引入水平零偏短暂扰动 | 将 `holdoff` 压到最小够用值（30~100 ms）；彻底无副作用需改 `vqf.c` 内部软降权（违背当前不改 VQF 边界） |
| 3 | **等模长大角度盲区** | $\|\mathbf{a} - \mathbf{g}\| = g$ 为球面解集；如挑起失重叠加侧向冲击（$a_z \approx -g, a_x \approx g$）时模长仍约 $1g$ 但方向偏转 90°，纯模长门控漏检 | 需叠加样本跃变率 $\|\Delta\mathbf{f}\|$ 检测，但会增加额外调参维度 |
| 4 | **对持续顶牛 / 推搡无解** | 2~3 s 持续 `0.5~1.5 g` 推搡时，未超门限仍被 `tauAcc` 拉歪，超门限撞 `T_max` 后被迫放行；6D 纯 IMU 受等效原理限制无法区分持续加速与倾斜 | 不应指望单靠 IMU 模长门控解决持续顶牛倾角问题 |
| 5 | **对 `yaw` 本身无直接防护，且误调雷达增益会反噬** | 门控只保护 `roll/pitch` 与水平零偏，无法阻止陀螺饱和丢角和 VRE 造成的永久 `yaw` 阶跃；撞击瞬间强行放大雷达融合增益又容易把抖动畸变的雷达帧灌进航向 | 航向抗冲击以机械减振/防共振为主，雷达融合维持稳健增益 |
| 6 | **调参耦合与过工程化风险** | `a_th`、`holdoff`、`T_max` 强耦合于底盘偏心、抓地力、转速和支架刚度；且底盘主控主要消费 `yaw` 与 `gyro_z`（`ins_task.c:147-149`），通常对 `2~3°` 瞬态 `roll/pitch` 并不敏感 | **核心原则**：若实测（E4）碰撞 `roll/pitch` 瞬态拉偏不影响底盘与云台控制，**保持现状不启用本模块** |

### 7.5 启用门槛与验证流程（E4 → E2 → E3）

1. **实车基线采数（E4）**：用现有固件分别记录“最剧烈正常机动（小陀螺/急起急停/过坎）”与“撞墙/被撞 5~10 次”，按单调 `tick_ms` 输出 `|f_imu|`、`accel_sample.saturated`、`gyro_sample.saturated`、`roll/pitch/yaw`。
2. **离线仿真评估（E2）**：将实采日志喂入主机 VQF 仿真，定量对比“原样输入”与“模长门控 + holdoff”的 `roll/pitch` 峰值偏移、恢复时长及是否出现正常机动误触发。
3. **启动条件**：仅当同时满足（a）实车碰撞 `roll/pitch` 偏移明确影响控制需求、（b）正常机动与碰撞 `|f_imu|` 存在清晰分离区间、（c）主机仿真证明有净收益且无副作用时，再另立阶段合入 `../user/task/ins_task/ins_task.c`。

---

## 8. 快速定位实验、分阶段实施与验收

### 8.1 上板前 3 个 5 分钟定位实验（E4，区分剩余动态误差主因）
在模块一～三代码上板后，用极低成本定位剩余航向误差的 80% 主因，避免盲调：
1. **正反转 + 高低速定圈对照（正交分离比例因子 vs g 敏感度/VRE，见 6.5 节）**：
   - 低速慢转（`2~3 rad/s`，几乎无振动）与高速小陀螺（`10+ rad/s`）分别原地顺时针、逆时针精确转 10 圈（`3600°`）停回机械/激光标记，记同向误差 $e_{\text{cw}}, e_{\text{ccw}}$。
   - **反对称部分** $\tfrac{e_{\text{cw}} - e_{\text{ccw}}}{2}$ 占主导（低速即差 15°~50° 且正反转异号）→ 主因是 **Z 轴 Scale Factor 偏差**（或残余 `dt` 偏差）；
   - **对称部分** $\tfrac{e_{\text{cw}} + e_{\text{ccw}}}{2}$ 随 $\omega_z^2$ 快速增长（低速 `< 3°`，仅高速大漂）→ 主因是 **VRE 高频振动整流 / 偏心 g 敏感度**。
2. **核查模块一实时 `gyr_dt` 与 DRDY 健康度**：
   - 连续高速小陀螺期间统计 DWT 实测 `dt_us` 均值/峰值/超窗次数、INT3 超时次数、`accel_sample.saturated` 与 `gyro_sample.saturated` 计数，确认丢拍与周期漂移已彻底消除。
3. **核查旋转前后 VQF 内部状态与碰撞表现**：
   - 对比小陀螺前 vs 旋转 40 s 停下瞬间的 `getBiasEstimate()`（尤其 `bias[2]`）与 `roll/pitch` 振荡幅值；同步抽测 5~10 次碰撞（见 7.5 节）评估是否需要模块六。

### 8.2 需求追踪
| 需求 | 修改文件 | 接口/行为变化 | 回归测试 |
|---|---|---|---|
| 模块一：BMI088 与实时采样基线（L4，已落地） | `../Core/Src/spi.c`、`Core/Src/freertos.c`、`bmi088_driver.h/.c`、`ins_drdy.h/.c`、`vqf.h/.c`、`ins_task.c`、`calib_task.c` | SPI1 提至 5.25 MHz + 突发读；OSR4 / ±24 g / ±2000 °/s + 饱和检测 + 自检；INT3/INT1 EXTI DRDY + DWT 实测 `gyr_dt`；`ins_task` 提至 `osPriorityHigh`；VQF IIR 保留 `double` | `imu_regression.py`、`imu_sim_regression.py`、`calib_regression.py` |
| 模块二：温控容错（L4，已落地） | `heater.h`、`heater.c`、`../user/control/imu/bias_config.h`、`../../task/ins_task/ins_task.c`、`calib_task.c`、`calibration_session.c`、`calibration.c` | 新增 `heater_report_read_error()`、`heater_get_status()`、`heater_fault_t`；单拍无效不锁存、按周期计数 12 次锁存；超温锁存 `heater_init()` 不清除；读温失败关断 PWM；陈旧温度以 NaN 送入校准会话 | heater 单测 + `calib_regression.py` |
| 模块三：零偏口径（L1/L2，已落地） | `../user/control/imu/bias_config.h`、`calibration.c`、`../../task/ins_task/ins_task.c`、`tests/host/calib_regression.py` | `GYR_BIAS_SIGMA` 拆为 `CAL_GYR_SIGMA_MAX` + `GYR_BIAS_PRIOR_SIGMA`；`GYRO_SIGMA_MIN` 降为 0.0010；`result->sigma = GYRO_SIGMA_MIN` | `calib_regression.py` + `calibration.c` 单测 |
| 文档同步 | `user/task/ins_task/local_imu_solution.md`、`imu_fusion_heading_plan.md`、`docs/engineering/control-architecture.md`、`known-issues.md`、`verification-status.md` | BMI088 实时基线、温控故障策略、零偏口径、模块四～六设计与核对日期/证据等级 | 人工审查 + `git diff --check` |

### 8.3 验收矩阵
**已落地模块（模块一～三）回归执行（E2 + E3）**：
```sh
python3 -I tests/host/calib_regression.py
python3 -I tests/host/imu_regression.py
python3 -I tests/host/imu_sim_regression.py
python3 -I tests/host/run_regression.py
cmake --build --target sentry_chassis --preset Debug --parallel 4
git diff --check
```
并核对 `-Werror -fstack-usage`、`.su` 与 `.map` 增量（无堆分配，不改 DMA/ISR/任务栈基线）。

**上板验证（E4，逐项隔离）**：
1. **模块一实时性与动态航向摸底**：连续运行统计 `dt_us` 均值/峰值/超窗次数、INT3 超时次数与 `accel_sample.saturated`；执行 8.1 节高低速正反转定圈实验，确认修复丢拍/DRDY Bug 后剩余航向误差来源。
2. **开机读温无效窗口**：常规启动与 `CAL_ON_STARTUP = 1U`（含自检软复位）各上电 ≥ 10 次，记录 `heater_status.invalid_streak` 峰值，确认远小于 12。
3. **温控故障注入**：运行中模拟读温失败（如断点改写返回值或临时注入），确认当拍 PWM 归零、恢复后闭环继续、持续 3 s 后锁存且 PWM 保持 0；模拟超温后确认 `heater_init()` 不能重新使能加热。
4. **目标温度与 PID**：按第 4 节以 `TEMP_TARGET_C = 40.0f` 复核预热、稳态波动与 40 °C 零偏重标。
5. **零偏口径**：恒温静止 10 min 漂移不劣于修改前基线；冷机静止上电后 `restBiasEst` 收敛时间无明显变长。
6. **冷机立即运动评估**（决定是否启动模块四第二/三层）：冷机上电不预热立即小陀螺/平移，同步按单调 `tick_ms` 记录前 60 s 航向漂移、`imu_temperature_c` 与 `heater_status.last_output`（并补采一次冷机静止自然升温全程日志用于 5.4 B 节对照）。
7. **偏心量化**（决定是否启动模块五软件补偿）：按 6.2 第 2 项及 6.4/6.5 节执行（多转速正反转聚窗估算 `r` + 定圈正反转分离 g 敏感度）。
8. **碰撞观测摸底**（决定是否启动模块六）：按 7.5 节记录最剧烈正常机动与 5~10 次碰撞的 `|f_imu|`、饱和标志与 `roll/pitch/yaw` 恢复过程，离线仿真确认是否确有必要引入冲击门控。

> 所有未完成上述 E4 项的结论，报告中须标注“未上板验证（最高 E2/E3）”。
