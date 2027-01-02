# RTOS 任务表与调度基线

> **核对日期**：2027-01-02
> **证据等级**：E1（`Core/Src/freertos.c`、`Core/Inc/FreeRTOSConfig.h` 与 `user/task/`、`user/calib/` 各源码）；任务实测栈高水位与周期抖动为 E0（未上板测量）

## 1. 内核时钟与同步对象

- **RTOS 抽象层**：CMSIS-RTOS2（底层 FreeRTOS，tick 频率 `configTICK_RATE_HZ = 1000 Hz`，即 `1 ms/tick`）。
- **公共信号量**（CubeMX 生成于 `Core/Src/freertos.c`）：
  - `RemoteSemHandle`（二值信号量 `max=1, init=0`）
  - `JudgeSemHandle`（二值信号量 `max=1, init=0`）
  - `UartComSemHandle`（二值信号量 `max=1, init=0`）

## 2. 常驻与按需标定任务表

| 线程名 | 入口函数 | 优先级 | 栈大小（字节） | 调度/阻塞方式 | 职责概要 |
|---|---|---|---|---|---|
| `ins_task` | `INS_Task` | `osPriorityHigh` | `2048 B`（512×4） | `ins_drdy_wait_gyro(5 ms)`（PC5/PC4/PG3 EXTI 同步 + 超时兜底） | 1 kHz 陀螺 + 400 Hz 加计 + 可选 200 Hz IST8310 非阻塞 I2C3 中断读 → VQF 6D/9D → `world_heading` 与温控 |
| `chassis_task` | `Chassis_Task` | `osPriorityAboveNormal` | `2048 B`（512×4） | `osDelayUntil(2 ms)` | 底盘运动学解算、PID、功率/电容闭环与电机 CAN 输出（标定构建下仅经 `PowerId_ApplyCommand` 桥接自动空转扫速） |
| `calib_task`（按需动态） | `Calib_Task` | `osPriorityAboveNormal` | `2048 B` | `ins_drdy_wait_gyro(5 ms)`（PC5/PC4 EXTI 同步 + 100 ms 失联退出） | 仅 `CAL_ON_STARTUP != 0` 时启动，执行加速度计机械自检（可配）+ 恒温陀螺零偏校准并退出 |
| `power_id_task`（按需动态） | `PowerId_Task` | `osPriorityNormal` | `1536 B` | `osDelayUntil(2 ms)`（按 `send_seq` 去重） | 仅 `CHASSIS_POWER_ID_ENABLE != 0` 时启动，CCMRAM 录制、自动 P0 / 架空自动空转五重熔断与蜂鸣提示，收到 `CMD_EXIT` 自删 |
| `thermal_id_task`（按需动态） | `ThermalId_Task` | `osPriorityNormal` | `1536 B` | `osDelayUntil(5 ms)` | 仅 `IMU_THERMAL_ID_ENABLE != 0` 时启动，200 Hz 自动往返扫温与 CCMRAM 温漂录制，收到 `CMD_EXIT` 自删 |
| `judge_task` | `Judge_Task` | `osPriorityNormal` | `1024 B`（256×4） | `JudgeSem` 阻塞 + 超时 | 裁判系统 USART6 收发解析与状态发布 |
| `cancom_task` | `CanCom_Task` | `osPriorityNormal` | `1024 B`（256×4） | 定时周期（4 ms 发送 / 100 ms bus-off 检查） | 底盘姿态与云台指令 CAN1 通信及总线恢复 |
| `remote_task` | `Remote_Task` | `osPriorityLow` | `512 B`（128×4） | `RemoteSem` 阻塞 + 超时 | DBUS 遥控接收、模式切换与链路超时安全清零 |
| `uartcom_task` | `UartCom_Task` | `osPriorityLow` | `1024 B`（256×4） | `osDelayUntil(2 ms)` + `UartComSem` | 上位机导航 USART1 收发处理 |
| `watchdog_task` | `Watchdog_Task` | `osPriorityLow` | `512 B`（128×4） | `osDelayUntil(2 ms)` | 读取 `WATCH_REMOTE`（蓝灯）、`WATCH_IMU`（红灯）与 `supercap.online`（绿灯）驱动 LED（IWDG 条件编译） |

> 注：CMSIS-RTOS2 中 `osThreadAttr_t.stack_size` 单位为**字节**；CubeMX 界面通常以 32 位字填写（×4 换算）。当前 `Watchdog_Task` 优先级为 `osPriorityLow`，若升级为系统监督任务须按 `07-fault-recovery.md` 评估优先级与周期。
