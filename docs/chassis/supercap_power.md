# 超电使能与功率控制说明

> 2026-12-13 不限功率发送更新：`s2=1`（`power_unlimited`）下无论裁判在线与否，发给电容的 `refereePowerLimit` 一律发 `CHASSIS_SUPPLY_POWER_LIMIT_W`（`480 W`），保持 `0x81` 允许充电；功率控制模式（`s2=3`）不变。接裁判电源管理模块供电时切 `s2=1` 会超裁判上限断电 5 s，且板端是否对 `480 W` 钳位未上板验证。
> 2026-12-13 协议对齐更新：按板端 `statusCode` 仅把低 2 位 `errorLevel` 判为错误、bit7 判为 AB 输出已开启；DCDC 开启请求（`supercap_allow`）与 boost 助力条件（`supercap_enabled`）分离；满电 boost 阈值统一为板端额定满电 `250`；新增 `0x051` 有界新版协商（仅触发 `0x80` 切回 `0x052`，不更新测量数据）。以下历史说明按时间保留。
> 2026-12-13 重启策略更新：每次底盘上电只允许成功发送一次带 `systemRestart` 的 `0x83`，离线和重连不再重新触发；常规DCDC使能仍由 `0x81` 保持。本文下方的2 s重使能及旧标志为历史说明。新版协议、信息链及验证见 [超电模块说明](../../user/module/supercapacitor/SUPER_CAPACITOR.md)。
> 2026-12-13 缓冲转发更新：裁判在线优先发送真实缓冲能量，离线发送协议上限60 J的50%即30 J，替代历史说明中的0 J。

> 2026-12-12 功率更新：已删除固定15 W余量，保留按电量放开的0～50 W boost；预算改为 `(基础上限 + boost) × 虚拟缓冲 / 30 J`。裁判在线使用实时0x0201上限，离线100 W仅为台架回退；以下2026-12-03部分保留为历史记录，其中旧余量、85 W及历史测试结果不代表当前实现。

> 状态（2026-12-03）：已实现，`cmake --build build/Debug` 通过，**未上板验证**。
> 改动范围：`chassis.c`、`chassis_port.c`、`chassis_port.h`、`chassis_config.h`。

## 1. 背景

旧实现存在两个问题：

- 超电 DCDC 使能条件是 `referee_online && power_management_chassis_output`，裁判链路一断，电容板就被命令关闭，“无裁判 + 有超电”不等于电容助力。
- 裁判离线时 `update_power_limit()` 直接返回固定 85 W，boost 根本不执行，即使电容在线也用不上。

本次改动把“电容能不能放电”和“裁判在不在”分开：

- 裁判只提供功率上限和缓冲能量；
- DCDC 只由电容自身状态（在线且无错误）决定；
- 无裁判时保留 boost、15 W 缓冲余量和虚拟缓冲积分；
- 电容离线时用电机反馈估算功率，继续做功率闭环。

## 2. 决策矩阵

| 裁判 | 电容 | DCDC | 基础上限 | 功率反馈 | 虚拟缓冲上限 |
|---|---|---|---|---|---|
| 在线 | 在线且无错误 | 使能 | 裁判上限 + boost | 电容实测功率 | `min(裁判缓冲能量, 30 J)` |
| 在线 | 离线或报错 | 不使能 | 裁判上限 | 电机反馈估算 | `min(裁判缓冲能量, 30 J)` |
| 离线 | 在线且无错误 | 使能 | 85 W + boost | 电容实测功率 | 30 J |
| 离线 | 离线或报错 | 不使能 | 85 W | 电机反馈估算 | 30 J |

受功率约束模式的可用功率：

```text
可用功率 = (基础上限 + CHASSIS_POWER_EXCESS_W) × 虚拟缓冲 / 30 J
```

不限功率模式（遥控器 s2=1）仍返回 `CHASSIS_SUPPLY_POWER_LIMIT_W`（480 W），虚拟缓冲照常积分，切回受约束模式时预算连续。

无裁判时最大可用约 `85 + 50 + 15 = 150 W`。

## 3. 电容使能状态机

实现在 `chassis_port_supercap()`，由 `Chassis_Task` 每 30 ms 调用一次。

### 3.1 等待在线

- `supercap_online == false` 时开始计时。
- 前 500 ms 仍按正常周期发常规帧（`enableDCDC=0`），之后停发，等待电容主动上报 `0x52` 状态帧后恢复。
- 若之前已经使能，且连续离线超过 2 s，清除 `supercap_enable_sent`，视为电容掉电重启；重新上线时重发使能帧。
- 短暂丢帧（小于 2 s）只停发/等待，不重启电容板。

### 3.2 在线未使能

- 在线且无错误：发送一次 `0x03` 使能加重启帧。
- 在线但报错：发常规帧 `enableDCDC=0`，等错误清除后再发使能帧。

### 3.3 已使能

- 按 30 ms 周期发常规帧，字节 0 bit0 = `enableDCDC`。
- 电容板对 `enableDCDC=0` 的解释是“仅表示不主动使能”，不是关闭输出；因此离线/报错时发 0 不会强行关闭电容。

### 3.4 裁判恢复

- 使能不再依赖裁判，所以上电时电容在线就会使能。
- 运行中裁判恢复不会触发额外重启；只有电容自身离线超过 2 s 才会重发使能帧。

## 4. 无裁判时的功率策略

`update_power_limit()` 不再在 `!referee_online` 时提前返回，统一计算：

```text
基础 = 裁判在线 ? 裁判上限 : CHASSIS_POWER_OFFLINE_LIMIT_W
基础 += boost（电容在线且无错误时，按 cap_energy 在起始/全开阈值间线性放开，最高 50 W）
虚拟缓冲 += dt × (基础 - 实测功率或估算功率)
虚拟缓冲 = clamp(虚拟缓冲, 0, 缓冲上限)
可用功率 = (基础 + CHASSIS_POWER_EXCESS_W) × 虚拟缓冲 / 30 J
```

要点：

- 无裁判时 boost 和 15 W 余量都生效。
- 无裁判时缓冲上限固定 30 J，不再参考裁判缓冲能量。
- 不再把虚拟缓冲强制设为满值；按实测/估算功率正常积分。
- 裁判离线时转发给电容板的上限为 `CHASSIS_POWER_OFFLINE_LIMIT_W`（85 W），缓冲能量为 0。

## 5. 电容离线时的电机功率估算

### 5.1 数据来源

C620 反馈帧中的实际转矩电流：

- `RM3508_Receive()` 已解出 `TorqueCurrent`；
- `chassis_port.c` 的 CAN 接收回调按安装方向归一化后写入 `chassis_motor_t.torque_current`；
- 与 `speed_rad_s` 同一次反馈更新，均为 `volatile` 标量。

### 5.2 估算公式

```text
τ_i = torque_current_i / CHASSIS_MOTOR_RAW_PER_NM        // 轮侧 Nm
ω_i = chassis_motors[i].speed_rad_s                      // 轮侧 rad/s

P_est = CHASSIS_POWER_K1 × Στ_i²
      + Σ(τ_i × ω_i)
      + CHASSIS_POWER_K2 × Σω_i²
      + CHASSIS_POWER_NO_LOAD_W
```

- 结果 `fmaxf(P_est, 0)`，制动回馈按 0 处理，保守。
- 估算值乘 `CHASSIS_POWER_ESTIMATE_MARGIN`（1.1）后进入虚拟缓冲积分。
- 只在电容离线时计算；四轮在线由 `chassis_update()` 前面的检查保证。
- 估算只用于缓冲积分，不直接作为输出限幅。

### 5.3 精度限制

- `k1`、`k2`、空载功率仍是 RMCS 的辨识值，未本车辨识，误差可能较大。
- 未测电池电压，模型把电压、电调损耗、减速箱效率都折进系数。
- 转矩电流符号与方向、系数偏差需要和电容实测功率对比后再调 `CHASSIS_POWER_ESTIMATE_MARGIN`。
- 未标定前，估算只用于“比开环好”的闭环，不用于放宽功率上限。

## 6. 代码改动

| 文件 | 改动 |
|---|---|
| `chassis_port.h` | `chassis_motor_t` 增加 `torque_current`；`chassis_port_supercap()` 增加 `supercap_online` 参数；删除 `supercap_output_enabled` |
| `chassis_port.c` | CAN 中断写入 `torque_current`；实现电容使能/探测/重使能状态机；删除 `supercap_output_enabled` 赋值 |
| `chassis.c` | 超电指令改传电容在线/使能状态；电容离线时计算 `motor_power_w`；重写 `update_power_limit()` |
| `chassis_config.h` | 新增 `CHASSIS_POWER_ESTIMATE_MARGIN`；更新功率、boost、离线限值的注释 |

## 7. 参数

| 宏 | 值 | 含义 | 状态 |
|---|---|---|---|
| `CHASSIS_POWER_OFFLINE_LIMIT_W` | 85 W | 裁判离线时的基础上限 | 沿用旧工程假设，待规则核对 |
| `CHASSIS_POWER_BOOST_EXCESS_W` | 50 W | boost 额外功率上限 | 沿用旧工程 +50 W |
| `CHASSIS_POWER_EXCESS_W` | 15 W | 缓冲满时允许超出基础上限的功率 | 裁判在线/离线都使用 |
| `CHASSIS_POWER_BUFFER_LIMIT_J` | 30 J | 虚拟缓冲能量上限 | 沿用原值 |
| `CHASSIS_POWER_ESTIMATE_MARGIN` | 1.1 | 电机反馈估算的保守裕量 | 新增，待与电容实测对比 |
| `CHASSIS_SUPERCAP_BOOST_START_ENERGY` | 9 | boost 关闭电量阈值，原始 0～255 | 量程待电容板手册核对 |
| `CHASSIS_SUPERCAP_BOOST_FULL_ENERGY` | 255 | boost 全开电量阈值 | 量程待核对 |
| `SUPERCAP_PROBE_MS` | 500 ms | 电容离线时的探测窗口 | 新增，待台架确认 |
| `SUPERCAP_REENABLE_MS` | 2000 ms | 离线超过该时间视为掉电重启 | 新增，待台架确认 |

## 8. 验证结果

- 构建：`cmake --build build/Debug` 通过。
  - RAM 54688 B / 128 KiB（41.72%）
  - FLASH 99056 B / 1 MiB（9.45%）
  - 新增常驻约 8 B（四轮 `torque_current`）+ 6 B 状态变量；`chassis_port_supercap()` 栈上 8 字节帧。
- `git diff --check -- user/control/chassis/` 通过。
- 全仓 `git diff --check` 仍因既有未提交的 `cmake/stm32cubemx/CMakeLists.txt:88` 行尾空格报错，与本次修改无关。
- **未上板**。

### 硬件审查要点

1. 内存：新增状态在 `.bss`，无 DMA 缓冲区；发送帧是任务栈局部数组，`user_can_send()` 返回前已复制。
2. DMA：未涉及。
3. 生命周期：没有保存指针，没有异步缓冲复用。
4. 指针/边界：无新增指针；`TorqueCurrent` 协议范围 ±16384，乘 ±1 方向不会溢出 `int16_t`。
5. 共享数据：`torque_current` 与 `speed_rad_s` 一样由 CAN 中断写、控制任务读，标量 `volatile`；功率估算允许单周期样本不一致。
6. ISR：仅新增一次赋值，没有新增 API 调用。
7. 所有权：CAN2 仍由通信任务和底盘任务共同发送，`user_can_send()` 内调度锁串行化邮箱提交。
8. 阻塞/死锁：未新增等待或锁。
9. 栈：未调整任务栈；新增栈占用可忽略。
10. 外设：未改 CubeMX 配置，IWDG/NVIC/DMA/时钟均未动。

## 9. 上板确认清单

| 项目 | 方法 | 期望 |
|---|---|---|
| 无裁判使能 | 拔掉裁判线，保留电容 | 电容在线后 DCDC 使能，无需裁判 |
| 无裁判 boost | s2=3 受约束模式，观察电容电量与功率 | `cap_energy` 高时允许额外功率，低时回落 |
| 电容掉电重启 | 电容断电 >2 s 再上电 | 重新上线后只重发一次使能帧，恢复助力 |
| 短暂丢帧 | 制造 100～500 ms 状态帧中断 | 不重启电容板，恢复后继续 |
| 无电容台架 | 不接电容 | 500 ms 后停止发送 `0x61`；注意 CAN2 仍可能因云台帧 bus-off |
| 有裁判无电容 | 接裁判、不接电容，跑动 | `P_est` 与功率计/后期电容实测偏差可接受，不持续超裁判上限 |
| 有裁判有电容 | 正常比赛链路 | 裁判上限、boost、缓冲积分与改动前一致 |
| 裁判恢复 | 运行中拔插裁判线 | 不重启电容；功率上限平滑切换 |
| 不限功率切回 | s2=1 跑一段时间后切 s2=3 | 虚拟缓冲可能从 0 开始，预算逐渐恢复，属预期 |
| 电容错误 | 让电容板上报非零错误码 | boost 关闭，DCDC 不主动使能；错误清除后恢复 |

## 10. 已知风险与后续

1. `cap_energy` 量程和功率模型 `k1/k2` 未本车核对，boost 和估算精度都依赖它们。
2. 电容板是否把转发的“功率上限”当作放电限幅未确认；若是，无裁判时转发的 85 W 可能限制助力，需要改为转发 `基础 + boost` 或最终可用功率。
3. 无任何 CAN2 节点时，`CanCom_Task` 仍每 4 ms 发云台帧，CAN2 仍可能 bus-off；本次只减少了超电探测帧，未改云台发送策略。
4. 电容报错但仍在线时，虚拟缓冲积分仍使用电容实测功率，只是关闭 boost 和使能请求；如果错误码意味着功率值不可信，需要改为使用电机估算。
5. 裁判链路离线/恢复不再影响 DCDC，这是本次的有意行为；如果希望裁判关闭 chassis 输出时同时停止电机指令，需要另外在控制层处理 `power_management_chassis_output`。
6. `power_unlimited` 模式下无裁判时虚拟缓冲会按 85 W 期望积分，实际大功率运行会把缓冲打到 0；切回受约束模式会先经历一段低预算爬升，属预期，若手感不可接受再单独调整。
