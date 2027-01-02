# 当前工程已知缺口与待修复清单

> **基线日期**：2027-01-02（继承并复核自 2026-12 审查基线）
> **使用原则**：本清单仅记录当前工程实态，不作为通用嵌入式规则；每项均标注证据等级与复核条件，修复并通过对应验证后应及时更新或移出。

## P0（系统安全与看门狗缺口）

| 编号 | 现状描述 | 证据等级 | 复核/关闭条件 |
|---|---|---|---|
| **KI-01** | `Core/Inc/stm32f4xx_hal_conf.h` 未启用 `HAL_IWDG_MODULE_ENABLED` / `HAL_WWDG_MODULE_ENABLED`，系统缺少硬件看门狗最终兜底 | E1 | CubeMX 启用 IWDG + `Watchdog_Task` 处理 init/refresh 返回值 + 上板（E4）验证超时复位 |
| **KI-02** | `Watchdog_Task` 当前优先级为 `osPriorityLow` 且在条件编译块中无条件调用 `watchdog_iwdg_refresh()` 并忽略返回值，仅证明自身存活 | E1 | 改为校验关键任务集合心跳新鲜且安全输出提交后才喂狗，提升优先级并完成 E2/E4 验证 |
| **KI-03** | `Remote_Task`、`Judge_Task`、`Chassis_Task` 各自本地判定本链路超时，任务本身卡死时缺少监督层接管 | E1 | 建立监督层心跳监控与跨链路安全状态发布（`07-fault-recovery.md`） |
| **KI-04** | `actChassis` 上电初值为 `CHASSIS_FREE`（依赖摇杆中位为零目标），首帧有效遥控前未显式进入独立停止态 | E1 | 确认是否改为显式启动停止态并通过 `chassis_regression.py` 与实车验证 |

## P1（容错体系、协议与标定缺口）

| 编号 | 现状描述 | 证据等级 | 复核/关闭条件 |
|---|---|---|---|
| **KI-05** | 尚无统一的故障锁存/恢复/启动宽限期/L0–L5 升级阶梯实现；健康视图缺少裁判、导航、电机、云台、电容的统一聚合 | E1 | 完成健康聚合设计并补齐 `health_regression.py` 覆盖 |
| **KI-06** | 发送失败后的 `reset_control()` 仅清控制器内部状态，不代表执行器实际收到零输出 | E1 | 按电机协议与实车（E4）确认断发/bus-off 下的电机停机行为 |
| **KI-07** | 尚无备份 SRAM / `noinit` RAM 复位原因记录与连续复位循环保护 | E1 | 实现受控复位前落盘与复位计数保护，并在硬件（E4）验证 |
| **KI-08** | 主机探针 `tests/host/run_regression.py --probes` 包含已知未修复风险复现（`can_devices_regression.py --case enable-loss`、`uart_regression.py --case judge-loss`） | E2 | 修复对应缺陷后将探针转入常驻回归并全部通过 |
| **KI-09** | 部分控制器标定参数（加热目标 `TEMP_TARGET_C`、加热 PID `HEATER_KP`/`HEATER_KI`、固定零偏等）沿用试验值；开机读温无效窗口、宽温区温补、偏心安装与碰撞观测影响尚未上板量化 | E0 | 按 `../../user/control/imu/local_imu_solution.md` 完成实板测温/整定/标定（E4）并更新对应配置头文件注释 |

## 已确认解决 / 演进记录（避免沿用过期缺陷）

- **姿态过期判定**：旧版 `chassis_imu_valid` 永久为真问题已由 `world_heading` 样本年龄/过期拒绝机制替代（详见 `../../user/control/heading/imu_fusion_heading_plan.md` 与 `tests/host/imu_regression.py`，目前达 E2/E3，仍待 E4 上板复核）。
- **SPI1 分频与 `ins_task` 优先级**：`Core/Src/spi.c` 已切至 16 分频（5.25 MHz），`Core/Src/freertos.c` 中 `ins_task` 已为 `osPriorityHigh`（E1，待 E4 实测波形与抖动）。
- **VQF 直通保护与小角精度**：已在当前工程 `vqf.c` 与 `tests/host/imu_sim_regression.py` 场景 5b 验证通过（E2/E3）。
- **温控容错与零偏不确定度口径拆分**：`heater` 已实现读温失败关断 PWM 与 12 周期（≈3.0 s）连续无效计数锁存、超温粘滞锁存（`heater_init()` 不可清除），`Calib_Task` 已改为周期门控读温并以 `NAN` 隔离陈旧温度；零偏标准差已拆分为 `CAL_GYR_SIGMA_MAX` / `GYR_BIAS_PRIOR_SIGMA` / `GYRO_SIGMA_MIN`（E1/E2/E3 已通过 `heater_regression.py`、`calib_regression.py` 及 ARM 构建，开机无效窗口与故障注入待 E4 上板验证）。
- **IST8310 非阻塞 I2C3 中断读取与轴向初值**：200 Hz 磁力计运行期已改用 `HAL_I2C_Mem_Read_IT`（`I2C3_EV/ER` 优先级 5，`3 ms` 在途超时非阻塞中止复位，连续 10 次错误脱机退回 6D），消除 EMI 阻塞 1 kHz 陀螺 DRDY 风险；针对 IST8310 左手性与 C 板背面贴装先置 `MAG_ALIGN_SOFT = diag(1, 1, -1)`（E1/E2/E3 通过，水平 90° 对齐与整车硬/软铁标定待 E4）。
- **小陀螺模式解耦与无云台航向锁定**：普通小陀螺统一由 `CHASSIS_SPIN_SPEED_RAD_S` 配置，变速小陀螺改用独立 `rad/s` 中心/幅度且用于限功率 `CHASSIS_SPIN` 与 `CHASSIS_AUTO`；无云台遥控小陀螺切入瞬间锁定 `spin_origin_yaw`（屏蔽 9D ENU 地磁零点偏移，E2/E3 通过，待 E4 实跑复核）。
- **功率标定独立自动化与防呆**：`PowerId_Task` 改为开机默认 `IDLE`、遥控 `ARM` 运动/力矩触发、支持自动录静止 P0 与架空自动扫速 K2（五重安全熔断），标定构建屏蔽自动驻车避免静止偏差，Studio 默认自动拉包与重复 `run_id` 防呆（E2/E3 通过，空载 P0/K2 已首次 E4 采数，闭环限功率与熔断全项待 E4）。

> 治理原则：上述缺口按阶段独立修复，一次修改只改变一类硬件/安全行为，正常路径与故障恢复路径分别验证。
