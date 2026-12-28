# 验证状态与回归基线

> **更新日期**：2026-12-16
> **规则依据**：`.agents/rules/09-testing.md` 与 `AGENTS.md` §6（E0–E4 证据等级）

## 1. 目标交叉编译状态（E3）

- **命令**：`cmake --build --target sentry_chassis --preset Debug --parallel 4`
- **状态**：最近构建通过（2026-12-16，`sentry_chassis.elf`）；`heater.c`、`calibration.c`、`calibration_session.c`、`ins_task.c`、`calib_task.c`（含 `CAL_ON_STARTUP=0/1`）均通过目标 ARM `-Werror -fstack-usage` 严格编译
- **资源占用**：`RAM 57,464 B (43.84%)` | `CCMRAM 0 B (0.00%)` | `FLASH 115,924 B (11.06%)`

## 2. Host 回归测试套件（E2）

统一入口：`python3 -I tests/host/run_regression.py`（默认启用 GCC ASan/UBSan）。各套件覆盖范围详见 `tests/host/README.md`：

| 套件 | 验证范围 | 证据上限 |
|---|---|---|
| `heater_regression.py` | 真实 `heater.c` INIT 重试、瞬态无效关断 PWM 并保留积分、12 次交替计数锁存、超温粘滞不可由 `heater_init()` 清除 | E2 |
| `calib_regression.py` | 启动校准开关、赛前加速度计机械自检及失败恢复、DRDY 绑定/解绑/失联、周期门控读温容错与 `NAN` 隔离、零偏不确定度口径拆分（`CAL_GYR_SIGMA_MAX` / `GYR_BIAS_PRIOR_SIGMA` / `GYRO_SIGMA_MIN`） | E2 |
| `imu_sim_regression.py` | BMI088 Rev 1.9 硅片状态机（OSR4/`rate_ok` 双点校验）、VQF 混合精度、闭环 DRDY 与 `user/control/imu/ins_drdy.c` EXTI 桥接 | E2 |
| `imu_regression.py` | 姿态异常拒绝、100 ms 过期、恢复、回绕、纯雷达+`0x320` 有界外推世界航向与 UART/CAN 姿态帧抑制 | E2 |
| `chassis_regression.py` / `chassis_motion_regression.py` / `chassis_hold_regression.py` | 底盘模式、运动学、功率限制与保持行为（注：`chassis_motion_regression.py` 旧速度断言与工作区 5 m/s 调参不匹配，当前失败） | E2 |
| `can_regression.py` / `can_devices_regression.py` / `supercap_regression.py` | CAN 收发、电机/云台/电容设备逻辑与边界保护 | E2 |
| `uart_regression.py` / `serial_links_regression.py` | UART DMA 环绕、半帧/多帧、TX/RX 错误隔离与链路超时 | E2 |
| `health_regression.py` | 软件健康/看门狗状态与已知缺口观察 | E2 |
| `usb_regression.py` | 未接入主目标的旧 USB 模块隔离测试（注：因旧 `user/test/usb_commun.c` 已移除，当前缺源文件失败） | E2 |

- **已知风险探针**：`python3 -I tests/host/run_regression.py --probes`（显式复现未修复缺口，不可将失败忽略）。

## 3. 未上板验证项（E4 Pending）

以下项目尚无实板（E4）证据，任何改动在未实测前均须在报告中标明未验证：
- 真实 SPI1（5.25 MHz）信号完整性、`PC4 (INT1)` / `PC5 (INT3)` 物理 EXTI 极性与触发频率、BMI088 恒温校准精度与长时间高速小陀螺航向漂移。
- 温控开机读温无效窗口（常规启动与 `CAL_ON_STARTUP=1` 自检路径的 `heater_status.invalid_streak` 峰值）、读温失败/超温粘滞故障注入、机箱封闭小陀螺被动稳态峰值 `T_peak` 与本机加热 PID 整定、零偏先验收紧后的恒温静止漂移与冷机立即运动/偏心安装量化。
- 真实 UART1/3/6 线路毛刺、RX 溢出与 TX DMA 错误注入下的双向互不连带恢复。
- 真实 CAN1/CAN2 bus-off 恢复、电机断发零输出与实车功率上限/超电温升。
- FreeRTOS 任务实测栈高水位、控制周期抖动（DWT）与 IWDG 启用后的真实复位恢复。
