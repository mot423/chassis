# 哨兵底盘离线标定使用手册

> 统一总控入口：[`user/calib/calib_config.h`](../user/calib/calib_config.h)。  
> **安全约定**：所有标定均在 `user/calib/` 以独立线程运行，只读复用正式链路；**正式比赛全部开关必须置 `0U`**（`CCMRAM = 0 B`，零常驻标定线程）。`CHASSIS_POWER_ID_ENABLE` 与 `IMU_THERMAL_ID_ENABLE` 共用 64 KiB CCMRAM（`0x10000000`，绝不交由 DMA），编译期强制互斥。

| 标定项 | 开关宏（`calib_config.h`） | 目标产物 / 回填位置 | 推荐工具（VS Code 任务） |
|---|---|---|---|
| **底盘功率模型** | `CHASSIS_POWER_ID_ENABLE` | `k1`、`k2`、`P_no_load` → [`chassis_power_config.h`](../user/control/chassis/chassis_power_config.h) | `Power ID: 在 VS Code 内打开可视化工作台`（`:8765`） |
| **IMU 恒温静止零偏** | `CAL_ON_STARTUP` | `GYR_BIAS_X/Y/Z` → [`bias_config.h`](../user/control/imu/bias_config.h) | `Thermal ID: 在 VS Code 内打开温漂标定工作台`（`:8766`「静止零偏校准」窗口） |
| **IMU 宽温区温漂** | `IMU_THERMAL_ID_ENABLE` | 三轴温度斜率 $k_T$ 评估 → `thermal_id_logs/DASHBOARD.md` | `Thermal ID: 在 VS Code 内打开温漂标定工作台`（`:8766`） |

### 蜂鸣器音频提示速查（独立音频模块 `buzzer`，主响度对齐 4000 Hz 谐振峰）

| 曲调（`buzzer_melody_id_t`） | 声学特征 | 底盘功率标定（`PowerId_Task`） | IMU 静止零偏（`Calib_Task`） | IMU 宽温区温漂（`ThermalId_Task`） |
|---|---|---|---|---|
| `BEEP_SINGLE` | 单声最响短鸣（`4000 Hz`） | 进入 `RECORDING` 开录 | 自检通过，开始预热 | 开录 / `START` 重录 / 设升温目标 |
| `DOUBLE_PULSE` | 同音紧凑双滴（`4000 Hz × 2`） | 进入 `ARMED` 就绪（可跑下一组） | — | 进度达 **90%** 录满预警（剩 ~2 min） |
| `CHIRP_UP_2` | 双音明快上行（A7→`4000 Hz`） | — | 预热达标 → 进入 10 s 采样 | 升温达目标稳态（连续 ~6 s） |
| `CHIRP_DOWN_2` | 双音清晰下行（`4000 Hz`→A7） | — | — | 切自然降温（目标 `0°C`）确认 |
| `ARPEGGIO_UP_3` | 三音清脆上行（G7→A7→`4000 Hz`） | 录满或 `STOP` 有效冻结 | 校准通过并交接进入正式工况 | 高温保温满 **1 min** 可降温 / 自然降温回落满 **15 °C** 可拉包 |
| `FANFARE_UP_4` | 四音欢快琶音（E7→G7→A7→`4000 Hz`） | — | — | 录满或 `STOP` 有效冻结 |
| `ALARM_LONG` / `ALARM_DOWN_2` | 最响长鸣（`4000 Hz`）/ 下行双警报（`4000 Hz`→G7） | 录制期掉线、0 有效样本或自动空转安全熔断 | 晃动 / 振动 / 超时 / 自检失败 | 加热故障或碰车振动超限 |

---

## 一、底盘功率模型离线标定

### 1. 模型口径（轮侧）

$$P_{\text{cap}}(t + \Delta t) = k_1 \sum_{i=0}^{3}\tau_i^2 + \sum_{i=0}^{3}\tau_i\omega_i + k_2 \sum_{i=0}^{3}\omega_i^2 + P_{\text{no\_load}}$$

- `k1`（`CHASSIS_POWER_K1`，W/Nm²，$>0$）：铜损 / 导通损耗；
- `k2`（`CHASSIS_POWER_K2`，W/(rad/s)²，$\ge 0$）：铁损 / 风阻 / 传动粘滞；
- `P_no_load`（`CHASSIS_POWER_NO_LOAD_W`，W，$\ge 0$）：整车空载静态功耗；
- $\Delta t$：超电 `0x052` 实测功率相对电机侧的滞后（ms）。

### 2. 标准流程（可视化工作台，全程仅烧录一次、无感自动拉包）

> **设计原则**：上电默认停在 `IDLE`（绝不开机盲录），遥控器**全程可保持 `s2=1, s1=1`（不限功率直控）**，无需反复拨 `s2=2`（注意 `s2=2 → s2=1` 会触发 MCU 软件复位）。空载两步（静止 P0 + 架空空转 K2）由板端全自动激励与录制，大扭矩/动态/验证由人手遥控并由**首次推杆/起速瞬间自动触发开录**；工作台默认开启**轮询 + 录满自动无线拉包 + 重复 `run_id` 防呆**。

1. **开启并烧录**：在 [`calib_config.h`](../user/calib/calib_config.h) 置 `#define CHASSIS_POWER_ID_ENABLE 1U`（其余标定开关保持 `0U`），执行 `cmake --build build/Debug --parallel 4` 并烧录。
2. **打开工作台**：VS Code `Ctrl+Shift+P` → `Tasks: Run Task` → **`Power ID: 在 VS Code 内打开可视化工作台`**（`:8765`，默认自动开启轮询与「自动拉取」）。点击 **「挂载曲线」** 确认链路灯变绿；首次写 RAM 弹窗点 **「允许并记住 24h」**。
3. **按顶部 5 步一键流补齐正交工况**（每步录满自动蜂鸣 3 声并由工作台自动无线拉取 + 重拟合，无需手点拉取）：

| 组别 | 按钮 / 采样率 | 工况操作 | 标签 | 解耦目标 / 检查点 |
|---|---|---|---|---|
| **① 自动录 P0** | **`① 自动P0`** (`500 Hz · 1.5s`) | 车放平不动，直接点按钮；自动录 `750` 帧并冻结入库 | `idle` | 钉死 $P_{\text{no\_load}}$，象限①变绿 |
| **② 自动空转 K2** | **`② 自动空转`** (`250 Hz · 6.4s`) | **四轮完全架空离地**，遥控保持 `s2=1, s1=1` 且摇杆回中，弹窗确认后自动平滑正/反转扫速并归零停转 | `air` | 钉死 $k_2$，象限②变绿（见下方五重硬熔断） |
| **③ 遥控大扭矩** | **`③ 大扭`** (`500 Hz · 3.2s`) | 点按钮进入 `ARMED`，从容拿起遥控器落地顶稳障碍物推杆，**出力瞬间自动开录** | `torque` | 钉死 $k_1$，象限③变绿 |
| **④ 遥控强动态** | **`④ 动态`** (`500 Hz · 3.2s`) | 点按钮进入 `ARMED`，空旷地面急加速 + 急停 + 小陀螺，**起速瞬间自动开录** | `dyn_train` | 标定 $\Delta t$，象限④变绿且延迟谷底清晰 |
| **⑤ 留出验证** | **`⑤ 验证`** (`250 Hz · 6.4s`) | 点按钮进入 `ARMED`，切 `s2=1, s1=2` 变速小陀螺 + 平移加减速（热态佳） | `dyn_val` | 自动标为留出集，评估泛化误差与裕量 |

> **自动空转（步骤②）五重硬安全熔断**（任一触发当拍归零停转、长鸣并在网页红字提示原因）：
> 1. 拨 `s2=2` 急停或离开 `s2=1, s1=1`（`CHASSIS_FREE_UNLIMITED`）；
> 2. 遥控失联 `remote_lost`；
> 3. 人工轻拨任意摇杆（`|stick| > 0.03`）——立即让权交由人工接管；
> 4. 任一电机/超电离线、超电报错或电机温度 `≥ 75 °C`，或连续 `100 ms` 检测到高力矩堵转（`Στ² > 4.0 Nm²`，防未架空落地跑飞）；
> 5. 硬超时保护（`> 7.5 s`）。

4. **看图核验 + 免重烧实时预览**：
   - 检查：四象限覆盖 `>= 85%`、`cond(X) < 30`、延迟扫描有清晰谷底、留出集 `Val` 贴合且无明显低估；
   - 点击 **「写入车端实时预览」**（仅写 `preview_*`，**绝不改 QCP 控车参数**），落地实跑肉眼核对 `p_cap_w` 与 `p_model_w` 重合、`p_err_w ≈ 0`。
5. **回填、关开关与 E4 闭环验收**：
   - 点 **「复制 C 宏」** 回填 [`chassis_power_config.h`](../user/control/chassis/chassis_power_config.h)（`CHASSIS_POWER_K1`、`K2`、`NO_LOAD_W`，按留出集核对 `ESTIMATE_MARGIN`）；
   - 将 `CHASSIS_POWER_ID_ENABLE` 改回 `0U` 重编译烧录，确认链接输出 **`CCMRAM: 0 B`**；
   - 切 **`s2=3` 限功率模式**做 E4 实测：**① 有裁判+有超电**、**② 有裁判+拔超电**，连续急加速与小陀螺确认 `buffer_energy` 不持续掉底、不触发 5 s 断电（若拔超电缓慢掉底则适度上调 `CHASSIS_POWER_ESTIMATE_MARGIN`）。

### 3. CLI / AI 协同与离线导出速查

```bash
# 与 VS Code Studio 同步控制（适合终端/AI 协同）
python3 tools/power_id_cmd.py status
python3 tools/power_id_cmd.py start-idle               # ① 一键自动录静止 P0（1.5s）
python3 tools/power_id_cmd.py auto-air                 # ② 架空自动空转扫速 K2（6.4s，须四轮离地且 s2=1,s1=1）
python3 tools/power_id_cmd.py arm --decimation 1       # ③~⑤ ARM 就绪（1=500Hz, 2=250Hz, 5=100Hz，推杆自动开录）
python3 tools/power_id_cmd.py pull --tag air           # 无线拉取并自动重拟合（带重复 run_id 防呆，--force 可强制）
python3 tools/power_id_cmd.py preview                  # 写入车端实时预览

# 纯离线 CLI 体检与拟合（也可手动 dump 0x10000000 长度 64064 字节）
python3 tools/chassis_power_id.py inspect power_id_logs/*.bin
python3 tools/chassis_power_id.py fit power_id_logs/idle*.bin power_id_logs/air*.bin \
    power_id_logs/torque*.bin power_id_logs/dyn_train*.bin --val power_id_logs/dyn_val*.bin
```

---

## 二、IMU 离线标定（静止零偏 + 宽温区温漂）

### 1. 默认恒温点静止零偏校准（`CAL_ON_STARTUP`）

用于获取恒温目标（[`bias_config.h`](../user/control/imu/bias_config.h) 中 `TEMP_TARGET_C = 40.0 °C`、`TEMP_TOL_C = 0.5 °C`）下的固定陀螺零偏，默认判定阈值见 [`imu_calib_config.h`](../user/calib/imu_calib/imu_calib_config.h)。

1. **开启并烧录**：在 [`calib_config.h`](../user/calib/calib_config.h) 置 `#define CAL_ON_STARTUP 1U`（默认保持 `CAL_ACCEL_SELFTEST_ENABLE = 1U` 同步执行静态加计自检），编译烧录。
2. **静置自动完成（可在工作台实时看进度）**：
   - 打开 VS Code 任务 **`Thermal ID: 在 VS Code 内打开温漂标定工作台`**（`:8766`，快捷键 `5` 聚焦「静止零偏校准」窗口）并勾选轮询；
   - 整车静置无振动硬质桌面、电机不使能，上电后自动执行：短鸣 1 声（开始）→ 预热至 `40.0 ± 0.5 °C` 连续稳定（最长 180 s）→ 短鸣 2 声 → 1 kHz 静态采集 10 s（要求 `gyr_std <= 0.0175 rad/s`、`acc_std <= 0.15 m/s²`、窗内温漂 `<= 0.5 °C`）→ 短鸣 3 声完成并直接交接 `INS_Task` 进入正式工况（失败则长鸣并自动回退固定零偏）。
3. **一键复制回填并关开关**：
   - 在工作台「静止零偏校准」窗口直接点 **「复制宏」**（或读取主 SRAM 变量 `imu_calib_live.bias_x/y/z`），填入 [`bias_config.h`](../user/control/imu/bias_config.h) 的 `GYR_BIAS_X/Y/Z`；
   - 将 `CAL_ON_STARTUP` 改回 `0U` 重编译烧录（正式版直接加载固定零偏，跳过开机预热等待）。

### 2. 宽温区温漂全自动离线标定（`IMU_THERMAL_ID_ENABLE`）

用于辨识 BMI088 三轴陀螺温度斜率 $k_T$（`rad/(s·°C)`），验证是否存在显著线性温漂与升/降温回滞。200 Hz 独立线程按默认 1 s 窗口聚合写入 CCMRAM（1400 窗 ≈ **23.3 min**），**上电即全自动执行往返扫温**，配合工作台全程免人工值守：

1. **开启并烧录**：在 [`calib_config.h`](../user/calib/calib_config.h) 置 `#define IMU_THERMAL_ID_ENABLE 1U`，确认 `CHASSIS_POWER_ID_ENABLE = 0U` 且 `CAL_ON_STARTUP = 0U`（避免开机预热漏录冷机段），编译烧录。
2. **打开可视化工作台并静置（全程免操作，约 8~10 min）**：
   - 运行 VS Code 任务 **`Thermal ID: 在 VS Code 内打开温漂标定工作台`**（端口 `8766`，默认自动开启 **轮询** 与 **自动拟合**）；
   - 整车静置硬质桌面、电机不使能，上电后板端自动完成整轮**平滑 PID 斜坡往返扫温**：
     - **1. 冷机平滑升温（`+0.12 °C/s` ≈ `+7.2 °C/min`）**：从实际冷机温度平滑斜坡爬升至 `52 °C`（期望最多领先实测 `+2.0 °C`，防止 PID 满功率过冲与大热梯度；`BEEP_SINGLE` 开录，达 52 °C 稳态播 `CHIRP_UP_2`，7 min 兜底；55 °C 钳位与 60 °C 硬保护不变）→
     - **2. 顶部热平衡保温（`30 s`）**：在 `52 °C` 稳态维持 30 秒消除芯片热滞后 →
     - **3. PID 主动控速慢降温（`-0.08 °C/s` ≈ `-4.8 °C/min`）**：播 `CHIRP_DOWN_2`，经 PID 微加热平稳刹车慢降（期望最多落后实测 `-1.5 °C`），回落满 18 °C（或高室温下回落 ≥12 °C 且贴近冷机初温 +2 °C 内，12 min / 98% 容量兜底）→
     - **4. 自动冻结 `DONE` 并恢复默认 40 °C 恒温**（播四音琶音 `FANFARE_UP_4`）；
   - 工作台顶部与时序窗口实时高亮当前自动阶段（`平滑升温 ↗` → `顶部保温` → `PID 慢降温 ↘` → `自动冻结 & 拟合`），监测到 `DONE` 后**全自动无线切片拉取、拟合温漂曲线并刷新全部 4 张交互图与 `thermal_id_logs/DASHBOARD.md`**。
   - *(如需人工干预，随时可在工具栏右侧「手动覆盖」区操作，板端自动斜坡会立即礼让交还手动控制。)*

```bash
# 等价 CLI 操作（不启工作台时使用）
python3 tools/imu_thermal_id.py set-target 52          # 升温至 52°C（-1=恢复默认恒温）
python3 tools/imu_thermal_id.py set-target 0           # 关加热自然降温
python3 tools/imu_thermal_id.py pull --out thermal_id_logs/sweep_01.bin
python3 tools/imu_thermal_id.py fit thermal_id_logs/sweep_01.bin --align shift --dashboard-dir thermal_id_logs
```

4. **统计门控与回退**：
   - 在工作台或 `thermal_id_logs/DASHBOARD.md`（`Ctrl+Shift+V`）核对三项硬门控（可交叉对比 `--align shift` 与 `--align edge`）：
     1. 自相关修正有效样本数 $N_{\text{eff}}$ 下的 95% 置信区间不含 0；
     2. 升温段与降温段独立斜率回滞合格（`hysteresis_ok == True`）；
     3. $|k_T| \le 10^{-3}\ \text{rad/(s\cdot °C)}$；任一不通过时维持 `0` 补偿，不强行回填。
   - 完成后将 `IMU_THERMAL_ID_ENABLE` 改回 `0U` 重编译烧录，确认 **`CCMRAM: 0 B`**。若需将辨识结果接入运行期补偿，须按 [`local_imu_solution.md`](local_imu_solution.md) 完成冷机 E4 实测验收，禁止预埋零参数死代码。
