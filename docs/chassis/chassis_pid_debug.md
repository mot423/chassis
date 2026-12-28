# 底盘 PID 调试、变量观测与积分安全指南

> **编制日期**：2026-12-17  
> **证据等级**：**E1**（基于当前源码 `chassis.c`、`chassis_config.h`、`chassis_power.c`、`pid.h/.c` 及 `build/Debug/sentry_chassis.elf` 符号核对）；实车调参曲线与积分/功率联调均为 **E4 待上板验证**。  
> **关联文档**：[`chassis.md`](../../user/control/chassis/chassis.md)、[`supercap_power.md`](supercap_power.md)、[`chassis_config.h`](../../user/control/chassis/chassis_config.h)。

---

## 1. 当前底盘 PID 环路结构总览

`Chassis_Task` 运行在固定周期 **`CHASSIS_TASK_PERIOD_MS = 2 ms`（500 Hz）**，所有 `pid_calculator_t` 均属于**周期绑定型 PID**（[pid.c](../../algorithm/pid/pid.c#L101-L124)：积分按每拍累加 `integral += error`，微分取相邻两拍之差 `error - last_error`，不含 `dt`）。因此修改控制周期后必须重新换算 `ki` / `kd`。

当前底盘存在 3 类控制环路（[chassis.c](chassis.c#L36-L40)、[L162-L278](chassis.c#L162-L278)）：

| 场景 | 外环 | 内环 | 最终执行路径 |
|---|---|---|---|
| **正常运动**（`FREE` / `AUTO` / `SPIN` 等） | 整车速度环：`vx_pid`、`vy_pid`、`wz_pid`（输出整车加速度 → 换算力矩进 QCP） | 单轮轮速纠偏环：`wheel_pid[0..3]`（修正单轮相对实测整车运动学参考轮速的偏差，输出 Nm） | `QCP(平移/自转力矩) + wheel_torque[i]` → 电流指令 |
| **四轮驻车**（`CHASSIS_BEHAVIOR_HOLD`，遥控失联触发） | 四轮位置环：**纯比例 P**（`CHASSIS_HOLD_KP`，无 D 项，输出限幅 `±CHASSIS_HOLD_SPEED_RAD_S`） | 单轮轮速环：`wheel_pid[0..3]`（输出限幅 `±friction_torque`） | 温度保护 → 功率统一缩放 → 电流指令 |
| **角度跟随**（`GIMBAL_FOLLOW` / `LAUNCH_RAMP`，当前遥控档位默认未映射） | 角度环：`follow_pid`（支持 P/D，输出限幅 `±CHASSIS_MAX_ANGULAR_RAD_S`） | 整车自转环 `wz_pid` + 轮速纠偏环 `wheel_pid[0..3]` | 同正常运动路径 |

> **逻辑轮序约定**（[chassis.c](chassis.c#L88)）：`0: 左前 (LF)`、`1: 左后 (LB)`、`2: 右后 (RB)`、`3: 右前 (RF)`。

---

## 2. 速度环 I 控制安全性审计（关键结论：当前直接开 `ki > 0` 不安全）

### 2.1 `pid_calculator_t` 底层能力 vs `chassis.c` 实际配置

| 保护机制 | `pid_calculator_t` 底层实现（[pid.c](../../algorithm/pid/pid.c#L86-L124)） | `chassis.c` 速度环现状（[chassis.c](chassis.c#L70-L79)） | 安全结论 |
|---|---|---|---|
| **积分限幅** | 支持 `integral_min` / `integral_max`（限幅的是**误差累加和 `integral`**，不是 `ki * integral`） | `vx/vy/wz_pid`、`wheel_pid[0..3]` 均为默认 **`±FLT_MAX`** | **未启用，不安全** |
| **积分分离（隔离）** | 支持 `integral_split_min` / `integral_split_max`；误差超出开区间时**不输出 I 项且直接将 `integral = 0.0f` 硬清零** | 全部为默认 **`±FLT_MAX`** | **未启用** |
| **输出限幅** | 支持 `output_min` / `output_max` | `vx/vy/wz_pid`、`wheel_pid[0..3]` 均为 **`±FLT_MAX`**；仅 `follow_pid` 设了 `±CHASSIS_MAX_ANGULAR_RAD_S` | **速度环未启用，不安全** |
| **抗饱和（Anti-Windup）** | 无外部执行器饱和回传接口 | `qcp_solve()` 截断整车力矩或电调限流后，**不会停止/回退 `vx/vy/wz_pid` 与 `wheel_pid` 积分** | **存在 Windup 风险** |

### 2.2 直接开启速度环 `ki > 0` 的 4 个具体风险

1. **顶墙 / 功率受限 / 轮胎打滑导致严重积分饱和（Windup）**：
   - `vx_pid` / `vy_pid` / `wz_pid` 的输出会经过 `qcp_solve()` 的摩擦菱形与功率二次约束裁剪（[chassis.c](chassis.c#L267-L269)）。当功率预算不足、轮胎打滑或车体顶障时，车速长期低于目标，PID 积分以 500 Hz 持续累积且无上限；一旦阻力消失或松摇杆，残余积分会导致猛冲或反向过冲。
2. **轮速纠偏环 `wheel_pid[0..3]` 不经 QCP 裁剪，且会挤占功率预算**：
   - 正常运动下 `wheel_torque[i]` 直接加在 QCP 解算后的四轮力矩上（[chassis.c](chassis.c#L272-L277)），并提前计入 `power_coeffs[3..5]`。若轮速环开 `ki` 且无积分/输出限幅，单轮悬空或偏磨时 `wheel_torque[i]` 不断积大，既会吃光整车功率预算，也可能直接将单轮电流顶到电调上限。
3. **`HOLD` 驻车模式下虽有输出限幅但无积分限幅**：
   - [chassis.c](chassis.c#L182-L183) 仅在 `pid_calculator_update()` 返回后把单轮力矩限幅在 `±friction_torque`，内部 `wheel_pid[i].integral` 仍无上限；被人长时间推车时会持续积分饱和。
4. **积分分离的“硬清零”特性需注意平滑度**：
   - [pid.c](../../algorithm/pid/pid.c#L109-L117) 在 `!(error < integral_split_max && error > integral_split_min)` 时直接执行 `pid->integral = 0.0f`。若分离阈值设得过窄，速度误差在阈值附近抖动会导致积分反复归零，引起车身顿挫；因此分离阈值应留足裕量（只在大阶跃/严重堵转区生效），或按需改为“冻结不累加”策略（需改 `pid.c` 并单独回归验证）。

### 2.3 安全开启速度环 P + I 的前置条件（改代码后再上车）

按 [chassis_config.h](chassis_config.h#L32-L33) 约定，启用任意速度环 `ki != 0` 前，**必须在 `chassis_init()` 中同步补齐三项保护**：

1. **积分限幅**：因为 `integral` 存的是误差累加和，若希望积分项最大贡献为 $U_{I,\max}$，则：
   $$\text{integral\_max} = -\text{integral\_min} = \frac{U_{I,\max}}{k_i}$$
   （若 `ki == 0`，可先设为 `0.0f` 防止空积分累积）。
2. **输出限幅**：
   - `vx_pid` / `vy_pid`：输出单位为整车期望加速度 $\text{m/s}^2$，建议按最大摩擦加速度 $a_{\max} \approx \mu g$ 留适度裕量限幅（如 `±(1.2 ~ 1.5) * μg`）。
   - `wz_pid`：输出单位为整车期望角加速度 $\text{rad/s}^2$，按最大摩擦角加速度留裕量限幅。
   - `wheel_pid[0..3]`：输出单位为轮侧纠偏力矩 $\text{Nm}$，建议不超过单轮最大摩擦静力矩 `friction_torque`（或其一定比例，如 `0.3 ~ 0.5 * friction_torque`），防止纠偏环挤占过多 QCP 功率。
3. **积分分离阈值**：
   - `vx_pid` / `vy_pid`：例如 `|error| < 0.8 ~ 1.5 m/s` 时才投入积分（大阶跃起步段只靠 P 快速拉升，进入近稳态再由 I 消静差）。
   - `wz_pid`：例如 `|error| < 2.0 ~ 3.0 rad/s`。
   - `wheel_pid[0..3]`：例如 `|error| < 3.0 ~ 5.0 rad/s`（严重打滑时不积分）。
4. **注意 `ki` 数值量级（500 Hz 周期绑定）**：
   - 因为 `pid_calculator_t` 不乘 `dt = 0.002 s`，离散 `ki` 等于连续积分增益 $K_{i,\text{cont}} \times 0.002$。例如连续域 $K_{i,\text{cont}} = 5.0$ 对应这里的 `ki = 0.01f`；调参务必从极小值（如 `0.001 ~ 0.01`）起步！

---

## 3. 位置环 P/D 与速度环 P/I 现状对照

| 目标控制律 | 对应环路 | 当前代码现状（E1） | 补齐建议 |
|---|---|---|---|
| **位置/角度环 P + D** | 角度跟随 `follow_pid` | 已使用 `pid_calculator_t`，支持 `CHASSIS_FOLLOW_KP` / `CHASSIS_FOLLOW_KD`（当前 `KD = 0`） | 调参时注意当前 D 项为误差微分，目标角阶跃有单拍冲击；且当前遥控档位未映射到 `GIMBAL_FOLLOW` |
| **位置/角度环 P + D** | 驻车位置环 `HOLD` | [chassis.c](chassis.c#L179-L181) 为**纯 P**（`CHASSIS_HOLD_KP * position_error`），**无 D 项** | 加 D 项时优先用现成轮速做微分先行 `-kd_hold * feedback.motors[i].speed_rad_s`（抗编码器量化噪声，远优于位置差分） |
| **速度环 P + I** | 整车 `vx/vy/wz_pid` + 轮速 `wheel_pid[0..3]` | 已使用 `pid_calculator_t`，当前全为纯 P（`KI = 0`），**缺积分限幅/隔离/输出限幅** | 必须先补齐第 2.3 节限幅与隔离再调 `KI` |

---

## 4. 当前可直接观测的 PID 调试变量表（含 ELF 符号名）

通过 EmberProbe / Ozone / J-Scope / CubeMonitor 采样画曲线时，以下变量位于主 SRAM 静态区，**无需改代码即可直接读取**：

> **重要说明**：`target`、`feedback`、`wheel_torque` 定义在 `chassis_update()` 函数内部为 `static` 变量（[chassis.c](chassis.c#L93-L97)），在当前 `build/Debug/sentry_chassis.elf` 中带有编译器编号后缀（重新编译后数字后缀可能变化）。其余文件级变量直接按原名访问。

### 4.1 速度环 & 功率排错变量

| 调试对象 | 源码变量路径 | 当前 Debug ELF 符号 | 类型 / 单位 | 含义与看图用途 |
|---|---|---|---|---|
| **模式确认** | `actChassis` | `actChassis` | `chassis_mode_t` | 确认是否在 `*_UNLIMITED` 不限功率测试档 |
| **平移 X 期望** | `target.vx` | `target.5` → `.vx` | `float` / `m/s` | 底盘系 X 期望速度 |
| **平移 X 误差/积分** | `vx_pid.last_error` / `.integral` | `vx_pid` | `float` / `m/s` | `target.vx - measured_vx`；直接看收敛速度、超调、静差 |
| **平移 Y 期望** | `target.vy` | `target.5` → `.vy` | `float` / `m/s` | 底盘系 Y 期望速度 |
| **平移 Y 误差/积分** | `vy_pid.last_error` / `.integral` | `vy_pid` | `float` / `m/s` | `target.vy - measured_vy` |
| **自转 WZ 期望** | `target.wz` | `target.5` → `.wz` | `float` / `rad/s` | 底盘期望自转角速度 |
| **自转 WZ 误差/积分** | `wz_pid.last_error` / `.integral` | `wz_pid` | `float` / `rad/s` | `target.wz - measured_wz`（基于轮速正运动学） |
| **自转 IMU 反馈** | `feedback.yaw_rate` | `feedback.7` → `.yaw_rate` | `float` / `rad/s` | IMU 实测真实角速度；与 `target.wz` 对照判断是否**打滑** |
| **单轮轮速反馈** | `feedback.motors[0..3].speed_rad_s` | `feedback.7` | `float` / `rad/s` | 四轮实测角速度 |
| **单轮轮速误差** | `wheel_pid[0..3].last_error` | `wheel_pid` | `float` / `rad/s` | 单轮相对整车理想轮速的偏差（看四轮同步与震荡） |
| **单轮纠偏输出** | `wheel_torque[0..3]` | `wheel_torque.1` | `float` / `Nm` | `wheel_pid[i]` 输出的纠偏力矩 |
| **单轮实际电流** | `feedback.motors[0..3].torque_current` | `feedback.7` | `int16_t` / 原始值 | 电调反馈转矩电流（看是否高频抖动、削顶） |
| **功率限幅监测** | `virtual_buffer_j` | `virtual_buffer_j` | `float` / `J` | 虚拟缓冲能量（[chassis_power.c](chassis_power.c#L13)），跌低说明 QCP 正在压制力矩 |
| **实测功率/上限** | `feedback.chassis_power_w` / `.power_limit_w` | `feedback.7` | `float` / `W` | 判断响应慢是不是撞功率墙 |

### 4.2 位置 / 角度外环变量

| 调试对象 | 源码变量路径 | 当前 Debug ELF 符号 | 类型 / 单位 | 含义与看图用途 |
|---|---|---|---|---|
| **驻车位置期望** | `hold_position[0..3]` | `hold_position` | `int32_t` / 编码器计数 | 进入 `HOLD` 时锁定的四轮目标位置（每转 8192×减速比） |
| **驻车位置反馈** | `feedback.motors[0..3].position` | `feedback.7` | `int32_t` / 编码器计数 | 四轮实时累计位置（**可直接与 `hold_position` 同屏画期望/反馈双曲线**） |
| **跟随角度误差** | `follow_pid.last_error` | `follow_pid` | `float` / `rad` | 云台相对底盘（或目标航向）的角度误差 |
| **跟随角度反馈** | `feedback.gimbal_yaw_angle` | `feedback.7` | `float` / `rad` | 云台相对底盘角度 `[0, 2π)` |
| **跟随外环输出** | `target.wz` | `target.5` → `.wz` | `float` / `rad/s` | `follow_pid` 输出给自转内环的目标角速度 |

### 4.3 当前“看期望 vs 反馈双曲线”的可见性缺口（E1）

以下中间量目前为 `chassis_update()` 内的**栈上局部变量**，SWD 无法直接连续采样画图：
- 整车正运动学实测反馈：`measured_vx`、`measured_vy`、`measured_wz`（[chassis.c](chassis.c#L218-L224)）
- 每轮速度环期望值：`speed_reference`（正常纠偏环 [L242](chassis.c#L242) 及驻车模式 [L179](chassis.c#L179)）
- 整车力矩与 QCP 解算结果：`torque_x`、`torque_y`、`spin_torque`、`solved.x`、`solved.y`
- 最终发送电流指令：`wheel_output[0..3]`

**现状替代法**：不改代码时，用 `target.vx` 与 `vx_pid.last_error`（因为 `measured_vx = target.vx - vx_pid.last_error`）即可判断收敛和超调；若希望上位机直接同屏画出 `ref` 与 `fdb` 两条直观曲线，建议按第 6 节增加统一只读调试结构体。

---

## 5. 分环调参流程与看图判据（先内环，后外环）

### 调前安全准备
1. **悬空验证方向**：先架空四轮确认摇杆、轮序、正负方向正确，再落地调参。
2. **先闭环于不限功率模式（`s2=1`）**：防止 QCP 功率裁剪掩盖真实 PID 特性；调顺后再切回限功率模式（`s2=3`）复核功率与缓冲能量表现。
3. **支持在线微调增益**：`vx_pid.kp/ki/kd`、`vy_pid.kp/ki/kd`、`wz_pid.kp/ki/kd`、`wheel_pid[0..3].kp/ki/kd`、`follow_pid.kp/ki/kd` 均在 RAM 中，可在确认保护到位的前提下小步长在线调整，**调完务必回填 [chassis_config.h](chassis_config.h)**。

### 第一步：调轮速纠偏环（`wheel_pid[0..3]`，速度环 P + I）
- **看图组合**：`wheel_pid[0..3].last_error`、`wheel_torque[0..3]`、`feedback.motors[0..3].speed_rad_s`、`feedback.motors[0..3].torque_current`。
- **方法**：
  1. 先置 `ki = 0, kd = 0`，缓慢增大 `kp`（当前 `0.6f`），直到四轮在加减速和旋转时 `wheel_pid[i].last_error` 迅速收敛、四轮速度对称且 `torque_current` 无高频锯齿抖动；出现高频啸叫/电流毛刺时退回 20%~30%。
  2. （仅在补齐第 2.3 节积分限幅/隔离/输出限幅后）按需加入极小 `ki`，消除单轮摩擦不一致带来的微弱静差；注意观察 `wheel_torque[i]` 不得长期漂大。

### 第二步：调整车速度环（`vx_pid` / `vy_pid` / `wz_pid`，速度环 P + I）
- **看图组合**：
  - 平移：`target.vx`、`vx_pid.last_error`（+ 理想反馈 `measured_vx`）、`vx_pid.integral`、`virtual_buffer_j`。
  - 自转：`target.wz`、`wz_pid.last_error`、`feedback.yaw_rate`、`wz_pid.integral`。
- **方法**：
  1. 阶跃测试（快推摇杆至固定档位并保持 1~2 s，再回中）：先调 `kp`（当前平移/自转均为 `5.0f`），使 `last_error` 快速过零/趋零、无明显超调和回中抖动。
  2. （补齐积分保护后）逐步加小 `ki`（从 `0.002 ~ 0.01` 起），观察匀速阶段 `last_error` 稳态静差收敛至接近 0，且松摇杆回中无明显倒冲。
  3. **打滑判据**：若 `wz_pid.last_error` 很小但 `feedback.yaw_rate` 明显跟不上 `target.wz`，属于轮胎抓地力极限（摩擦系数 `CHASSIS_FRICTION_COEFFICIENT` 偏大），应适当调低摩擦上限而非继续加大 `wz_pid`。

### 第三步：调位置 / 角度外环（`HOLD` 或 `follow_pid`，位置环 P + D）
- **看图组合**：
  - 驻车：`hold_position[i]`、`feedback.motors[i].position`、`feedback.motors[i].speed_rad_s`。
  - 跟随：`follow_pid.last_error`、`target.wz`、`feedback.gimbal_yaw_angle`、`feedback.yaw_rate`。
- **方法**：
  1. 外环不加 `ki`（防回中过冲和静摩擦极限环振荡），先调 `kp` 让位置/角度快速拉回，允许轻微阻尼不足。
  2. 加入 `kd`（抑制超调和来回摆动），观察速度/角速度反馈曲线平滑归零、无高频抖动；若发现高频抖动说明 `kd` 过大，回退 30%。

---

## 6. 建议的调试观测结构体（需确认后改动 `chassis.c`）

若需要**每一环都直接同屏画“期望 + 反馈 + 输出”三条完整曲线**，同时摆脱函数内局部 `static` 的 `.5 / .7` 符号后缀问题，可在 `chassis.c` 增加如下单一写入者的文件级静态观测结构体（约 120 B 主 SRAM，无堆分配、不改控制链路）：

```c
typedef struct
{
    float vx_ref, vx_fdb, vx_out;
    float vy_ref, vy_fdb, vy_out;
    float wz_ref, wz_fdb, wz_imu, wz_out;
    float wheel_ref[4], wheel_fdb[4], wheel_out[4];
    int32_t hold_ref[4], hold_fdb[4];
    float follow_ref, follow_fdb, follow_out;
    float qcp_trans_torque, qcp_spin_torque;
    float power_limit_w;
} chassis_pid_debug_t;

static chassis_pid_debug_t chassis_pid_debug; /* 唯一写入者：Chassis_Task */
```

后续配合第 2.3 节的**速度环积分限幅/隔离/输出限幅**以及 **`HOLD` 位置环 D 项**一并评审后分阶段落地并做 E2/E3 回归验证。
