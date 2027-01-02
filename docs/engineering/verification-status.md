# 验证状态与回归基线

> **更新日期**：2027-01-02
> **规则依据**：`.agents/rules/09-testing.md` 与 `AGENTS.md` §6（E0–E4 证据等级）

## 1. 目标交叉编译状态（E3）

- **命令**：`cmake --build build/Debug --target sentry_chassis --parallel 4`
- **状态**：最近构建通过（2027-01-02，`sentry_chassis.elf`，`CHASSIS_POWER_ID_ENABLE=0U`）；`chassis_power_id.c`、`power_id_task.c`、`chassis_task.c`、`chassis.c` 在 `-DCHASSIS_POWER_ID_ENABLE=1U -Werror -fstack-usage` 下亦零警告通过（`Chassis_Task 72 B + PowerId_ApplyCommand 40 B + air_sweep_stick_wz 32 B`，`PowerId_Task 328 B + record 104 B + live 72 B`）
- **资源占用（正式默认 `0U`）**：`RAM 56,232 B (42.90%)` | `CCMRAM 0 B (0.00%)` | `FLASH 136,488 B (13.02%)`

## 2. Host 回归测试套件（E2）

统一入口：`python3 -I tests/host/run_regression.py`（默认启用 GCC ASan/UBSan）。各套件覆盖范围详见 `tests/host/README.md`：

| 套件 | 验证范围 | 证据上限 |
|---|---|---|
| `heater_regression.py` | 真实 `heater.c` INIT 重试、瞬态无效关断 PWM 并保留积分、12 次交替计数锁存、超温粘滞不可由 `heater_init()` 清除 | E2 |
| `calib_regression.py` | 启动校准开关、赛前加速度计机械自检及失败恢复、DRDY 绑定/解绑/失联、周期门控读温容错与 `NAN` 隔离、零偏不确定度口径拆分（`CAL_GYR_SIGMA_MAX` / `GYR_BIAS_PRIOR_SIGMA` / `GYRO_SIGMA_MIN`） | E2 |
| `imu_sim_regression.py` | BMI088 Rev 1.9 硅片状态机（OSR4/`rate_ok` 双点校验）、IST8310 非阻塞 I2C3 中断读取与脱机退回 6D、VQF 混合精度（6D/9D）、闭环 DRDY 与 `user/control/imu/ins_drdy.c` EXTI 桥接 | E2 |
| `imu_regression.py` | 姿态异常拒绝、100 ms 过期、恢复、回绕、纯雷达+`0x320` 有界外推世界航向与 UART/CAN 姿态帧抑制 | E2 |
| `chassis_regression.py` / `chassis_hold_regression.py` | 底盘模式、普通/变速小陀螺解耦、无云台小陀螺切入航向锁定、运动学、功率限制、驻车保持及标定构建屏蔽自动驻车行为 | E2 |
| `chassis_power_id_regression.py` | CCMRAM 500/100 Hz 录制、开机 `IDLE` 防盲录、起速/起力触发、`CMD_AUTO_IDLE`（750 帧）、`CMD_AUTO_AIR` 扫速与五重安全熔断、延迟+一阶低通辨识与 Studio 重复 `run_id` 防呆 | E2 |
| `imu_thermal_id_regression.py` | IMU 宽温区温漂 CCMRAM 录制、自动往返扫温状态机与回滞统计门控 | E2 |
| `can_regression.py` / `can_devices_regression.py` / `supercap_regression.py` | CAN 收发、电机/云台/电容设备逻辑与边界保护 | E2 |
| `uart_regression.py` / `serial_links_regression.py` | UART DMA 环绕、半帧/多帧、TX/RX 错误隔离与链路超时 | E2 |
| `health_regression.py` | 软件健康/看门狗状态（含 `supercap.online` 绿灯）与已知缺口观察 | E2 |
| `chassis_motion_regression.py` / `usb_regression.py` | 历史未同步用例（`chassis_motion_regression.py` 旧速度断言；`usb_regression.py` 依赖已移除旧源文件） | E2 |

- **已知风险探针**：`python3 -I tests/host/run_regression.py --probes`（显式复现未修复缺口，不可将失败忽略）。

## 3. 实板验证进展与未验证项（E4）

- **已获初步 E4 现象**：功率标定 `CMD_AUTO_IDLE`（750/750 帧 @ 500 Hz）与架空 `CMD_AUTO_AIR`（1600/1600 帧 @ 250 Hz，`air_spin = 1425/150`）已完成首次实车采数与回填初步参数。
- **仍待 E4 上板验证项**（以下项目尚无完整实板闭环证据）：
  - 功率模型补齐低速大扭矩与地面强动态/留出验证后的限功率（`s2=3`，含拔超电）闭环缓冲能量与温升验收；自动空转五重熔断（尤其落地高力矩堵转与人工拨杆接管）全项实测。
  - IST8310 非阻塞 `I2C3_EV/ER` 中断强 EMI 容错、9D 水平轴向与整车硬/软铁标定（当前 `diag(1, 1, -1)` 仅修正左手性与背面贴装 Z 轴）、无云台 9D/6D 小陀螺直线行走实测。
  - 真实 SPI1（5.25 MHz）信号完整性、`PC4 (INT1)` / `PC5 (INT3)` / `PG3 (EXTI3)` 物理波形、温控读温失败/超温粘滞故障注入与加热 PID 整定。
  - 真实 UART1/3/6 线路毛刺、RX 溢出与 TX DMA 错误注入下的双向互不连带恢复；真实 CAN1/CAN2 bus-off 恢复与电机断发停机行为。
  - FreeRTOS 任务实测栈高水位、控制周期抖动（DWT）与 IWDG 启用后的真实复位恢复。
