# 控制架构与采样周期基线

> **核对日期**：2027-01-02
> **证据等级**：E1（源码核对）、E2（主机仿真回归）、E3（目标交叉编译）；实车标定、温控故障注入与功率/温升为 E4 待验证

## 1. 姿态解算与世界航向链路

- **传感器采集**：`INS_Task` 由 BMI088 硬件 DRDY 中断驱动（PC5/INT3 1 kHz 陀螺、PC4/INT1 400 Hz 加速度，`INS_DRDY_TIMEOUT_MS = 5 ms` 兜底），读陀螺仪（`rad/s`）与加速度计（`m/s²`，饱和样本丢弃）；每 `250 ms`（`HEATER_CONTROL_PERIOD_S`）读片上温度驱动 `heater` 恒温闭环，读温失败时调用 `heater_report_read_error()`。
- **DRDY 同步**：PC5/PC4/PG3 EXTI 回调与线程标志交接归属控制层 `user/control/imu/ins_drdy.*`；`INS_Task`/`Calib_Task` 只调用绑定、等待与取标志接口，不在任务层持有 ISR（`INS_MAG_ENABLE == 0U` 时不消费 PG3 EXTI3，保持纯 6D 零开销）。
- **温控故障容错（`heater`）**：
  - 超温（`60 °C <= T <= 125 °C`）单次立即锁存 `HEATER_FAULT_OVERTEMP`，PWM 归零并清积分，本次上电周期内 `heater_init()` 不可清除；
  - 瞬态读温失败、非有限/超界温度（`< -40 °C` 或 `> 125 °C`）或非法 `dt` 当拍关断 PWM、保留积分并按控制周期计数，连续 `HEATER_INVALID_FAULT_LIMIT = 12` 次（约 `3.0 s`）锁存 `HEATER_FAULT_SENSOR_STREAK`（期间任一有效读数清零计数恢复闭环）；`HEATER_FAULT_INIT` / `HEATER_FAULT_SENSOR_STREAK` 可由 `heater_init()` 重试清除；
  - `Calib_Task` 读温按 `250 ms` 周期门控，读温失败调用 `heater_report_read_error()` 并以 `NAN` 送入校准会话（预热清零 `stable_n`，采样跳过温度统计）。
- **零偏不确定度口径（`bias_config.h` / `imu_calib_config.h` / `calibration.c`）**：拆分为 `CAL_GYR_SIGMA_MAX = 0.0175 rad/s`（静止校准单样本三轴标准差验收上限，位于 `user/calib/imu_calib/imu_calib_config.h`）、`GYR_BIAS_PRIOR_SIGMA = 0.0026 rad/s`（离线固定零偏传给 VQF 的先验标准差）与 `GYRO_SIGMA_MIN = 0.0010 rad/s`（传给 VQF 的下限及启动校准输出 `result->sigma`）。
- **姿态融合（VQF 6D / 9D 宏切换，`bias_config.h`）**：
  - 默认 `INS_VQF_USE_9D = 0U`（`INS_MAG_ENABLE` 默认跟随为 `0U`）：`initVqf(VQF_GYR_DT, VQF_ACC_DT, 0.0f)`，默认混合精度（姿态 `float` + 二阶 Butterworth 滤波 `double`）；`INS_Task` 通过 DWT 实测步长（合法窗口 `200 us ~ 20000 us`，越界回退名义 `0.001 s`）调用 `updateGyrDt()`，在 DRDY 时调用 `updateAcc()`，调用 `getQuat6D()`，完全不触碰 I2C3/IST8310；
  - 置 `INS_VQF_USE_9D = 1U`：启用板载 IST8310（I2C3 400 kHz、200 Hz 连续输出、`VQF_MAG_DT = 0.005 s`、PG3 `EXTI3` DRDY），运行期通过 `HAL_I2C_Mem_Read_IT` 非阻塞中断突发读 6 字节（`3 ms` 在途超时自动非阻塞中止复位 `I2C3`，已启用 `I2C3_EV_IRQn` / `I2C3_ER_IRQn` 优先级 5），经 `MAG_HARD_IRON_*` 与 `MAG_ALIGN_SOFT_*` 预处理后写入 `ins_raw_snapshot` 并调用 `updateMag()`/`getQuat9D()`；IST8310 启动失败或运行期连续总线错/超时达 `10` 次自动脱机，保持 `delta` 冻结等价退化为 6D，零阻塞 1 kHz 陀螺主环（亦可在 `INS_VQF_USE_9D = 0U` 下单独设 `INS_MAG_ENABLE = 1U` 仅采集磁力计原始快照供离线标定；轴向对齐当前按 IST8310 左手性 + C 板背面贴装先置 `diag(1, 1, -1)`（`det = -1`），水平 90° 对齐与整车硬/软铁参数属 E0 待上板标定）。
- **世界航向发布**：`INS_Task` 为唯一写入者，通过 `world_heading_update()` 分别发布底盘本地 IMU 快照 `imu_data`（遥控世界系、`0x312` 前馈与小陀螺防卡死，`IMU_SAMPLE_TIMEOUT_MS = 100 ms`）与自动导航世界航向 `world_heading_data`（不参与底盘 IMU 融合，仅由 `0x1004` 雷达航向与 `0x320` 云台相对角带 `0~4 ms` 有界外推直接合成，`WORLD_HEADING_RADAR_TIMEOUT_MS = 100 ms`）；消费者在 `osKernelLock()` 内只读快照，样本年龄超限后拒绝用于依赖姿态的底盘与通信行为。
- **专项设计文档**：本地单板 IMU 解决方案见 `../../user/control/imu/local_imu_solution.md`；底盘/云台/导航融合系统航向方案见 `../../user/control/heading/imu_fusion_heading_plan.md`。

## 2. 底盘控制与功率闭环

- **固定周期基线**：`Chassis_Task` 按 `CHASSIS_TASK_PERIOD_MS = 2 ms`（`osDelayUntil`）运行。
- **PID 与功率积分语义**：`user/algorithm/pid/` 全部 PID 结构体均采用 SI 物理时间 `dt_s` 语义与 `i_out` 直接积分输出状态；底盘在 `chassis_init(period_s)` 时注入固定名义周期 `period_s = 0.002 s`（与功率预算积分共用同一周期常量），**不得将固定周期底盘机械改为每拍实测变步长 `dt`**（见 `.agents/rules/06-realtime-control.md`）。
- **功率分配与约束**：结合裁判功率上限、缓冲能量环、超电状态、RLS 模型辨识与 QCP 求解（`user/algorithm/rls/`、`user/algorithm/qcp/`、`user/control/chassis/chassis_power.*`）。
- **模式与输入映射**：底盘模式 `actChassis` 由 `Remote_Task` 唯一写入（见 `user/control/chassis/chassis.md` 与 `user/task/remote_task/remote_mode.md`）；无云台遥控小陀螺切入瞬间锁定当前 `chassis_yaw` 作为前进参考角（6D/9D 统一，屏蔽 9D ENU 地磁零点偏移，云台在线与 `CHASSIS_AUTO` 保持不变）。

## 3. 当前可接受基线说明

- 固定周期任务（`INS_Task`、`Chassis_Task`）采用 `osDelayUntil()`，导航新鲜度由本地接收侧 watchdog 判定；不因“显式每拍传 `dt`”、硬件定时触发或默认挂抖动统计而要求立即改造。
- 当前未内置实时抖动/deadline miss 统计（E0 未测量）；若后续作为验收指标，再按 `06-realtime-control.md` 与 `09-testing.md` 低开销接入。
