# 通信链路与协议总览

> **核对日期**：2026-12-15
> **证据等级**：E1（源码核对）、E2（主机回归）；对端实联超时与故障注入为 E4 待验证

## 1. 串口链路

| 链路 | 外设 | 波特率 | 接收模型 | 发送模型 | 关键超时/保护 | 关联模块与文档 |
|---|---|---|---|---|---|---|
| 遥控器 DBUS | `USART3` | `100000` | 循环 DMA + `IDLE` + `RemoteSem` | 无 | 残帧超时 `6 ms`、链路超时清零不锁存、急停 `s2=2` 锁存 | `user/module/remote/`、`user/task/remote_task/remote_mode.md` |
| 裁判系统 | `USART6` | `115200` | 循环 DMA + `IDLE` + `JudgeSem` | DMA TX（独立状态与错误隔离） | 残帧超时 `50 ms`、发送超时检查 | `user/module/judge/`、`user/task/judge_task/` |
| 上位机导航 | `USART1` | `460800` | 循环 DMA + `IDLE` + `UartComSem` | DMA TX（独立状态与错误隔离） | 残帧超时 `50 ms`、IMU 无效/过期时抑制依赖姿态帧（如 `0x1001`） | `user/control/commun/uart_commun.*`、`user/task/commun_task/` |

## 2. CAN 链路

| 总线 | 对端设备 | 调度/周期 | 保护机制 | 关联模块 |
|---|---|---|---|---|
| `CAN1` | 云台板、超级电容板 | `CanCom_Task` 4 ms 发送 / 100 ms bus-off 恢复 | 姿态无效时抑制 `0x312` 等姿态相关帧；电容离线/功率边界保护 | `user/control/can/`、`user/control/commun/can_commun.*`、`user/module/supercapacitor/` |
| `CAN2` | 底盘四轮电机 | `Chassis_Task` 2 ms 控制周期下发 | 电机反馈超时对应零输出 | `user/module/motor/`、`user/control/chassis/` |

## 3. 历史/测试接口

- `USB`（`user/test/`）：仅保留在测试代码与隔离主机回归 `tests/host/usb_regression.py` 中，不接入正式底盘固件主目标。
- 详细协议帧定义与世界航向三端联调说明另见 `../../user/control/heading/imu_fusion_heading_plan.md`、`../uart_hardfault_notes.md` 及各模块同目录 `.md`。
