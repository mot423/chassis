#ifndef VQF_BIAS_CFG_H
#define VQF_BIAS_CFG_H

#ifndef CAL_AXES
#define CAL_AXES 3U
#endif

/* 使用静止校准结果替换这些值，单位为 rad/s。 */
#define GYR_BIAS_X     0.00139f   /* 不执行启动校准时使用的陀螺仪 X 轴零偏，单位 rad/s */
#define GYR_BIAS_Y     -0.00431f  /* 不执行启动校准时使用的陀螺仪 Y 轴零偏，单位 rad/s*/
#define GYR_BIAS_Z     -0.00077f  /* 不执行启动校准时使用的陀螺仪 Z 轴零偏，单位 rad/s*/
#define GYR_BIAS_PRIOR_SIGMA 0.0026f  /* 离线固定零偏传给 VQF 的先验标准差，单位 rad/s（≈0.15 °/s） */
#define GYRO_SIGMA_MIN       0.0010f  /* 传给 VQF 的零偏标准差下限，亦为启动校准结果的标准差，单位 rad/s（≈0.057 °/s），须 > 0 */

/* 启动静止校准与温漂标定等离线开关已统一收口至 user/calib/calib_config.h，
 * 静止校准默认阈值与预热判定配置见 user/calib/imu_calib/imu_calib_config.h。 */

/* VQF 姿态融合模式与板载磁力计（IST8310）切换总控宏：
 * - INS_VQF_USE_9D = 0U（默认）：纯 6D 模式（仅 BMI088 陀螺+加计），默认同时关闭磁力计初始化、I2C3 采样、
 *   PG3 EXTI3 消费与 updateMag()，保证与既有 6D 链路完全等价；
 * - INS_VQF_USE_9D = 1U：9D 模式（启用 IST8310 200 Hz 连续采样 + PG3 EXTI3 DRDY 同步 + 硬/软铁与轴对齐预处理 +
 *   VQF updateMag()/getQuat9D()）；若 IST8310 初始化或运行期总线异常，自动降级维持 6D 连续输出。
 * - INS_MAG_ENABLE 默认跟随 INS_VQF_USE_9D；也可在 6D 模式下单独设为 1U 仅采集磁力计快照供离线标定。 */
#ifndef INS_VQF_USE_9D
#define INS_VQF_USE_9D 1U
#endif

#ifndef INS_MAG_ENABLE
#define INS_MAG_ENABLE INS_VQF_USE_9D
#endif

#if (INS_VQF_USE_9D != 0U) && (INS_MAG_ENABLE == 0U)
#error "INS_VQF_USE_9D requires INS_MAG_ENABLE != 0U"
#endif

/* VQF 采样周期，单位为秒。 */
#define VQF_GYR_DT 0.001f   /* 姿态滤波器的陀螺采样周期，单位 s，当前值对应 1000 Hz。 */
#define VQF_ACC_DT 0.0025f  /* 姿态滤波器的加速度采样周期，单位 s，当前值对应 400 Hz。 */
#define VQF_MAG_DT 0.005f   /* 姿态滤波器的磁力计采样周期，单位 s，当前值对应 IST8310 200 Hz 连续输出。 */

/* 磁力计硬铁偏移（uT，IST8310 原生系）与 3x3 轴对齐/软铁校准矩阵（m_body = S * (m_raw - b)）。
 * [E1 几何/手性初值，E0 待实板标定]：
 * - IST8310 原生寄存器为左手系（PX4/ArduPilot/Betaflight 一致实证 det = -1），且在 C 板上焊于主板背面（ADB，面朝下），
 *   与正面朝上的 BMI088 叠加后：水平 (X, Y) 恢复右手同向旋转（仅差 0/90/180/270° 水平常量偏角），Z 轴反向；
 * - 故先置 diag(1, 1, -1)（det = -1）修正 Z 轴倾角与手性；水平 90° 偏角（影响坡面倾角补偿）与整车硬/软铁偏移仍待实板标定。 */
#define MAG_HARD_IRON_X     0.0f
#define MAG_HARD_IRON_Y     0.0f
#define MAG_HARD_IRON_Z     0.0f
#define MAG_ALIGN_SOFT_00   1.0f
#define MAG_ALIGN_SOFT_01   0.0f
#define MAG_ALIGN_SOFT_02   0.0f
#define MAG_ALIGN_SOFT_10   0.0f
#define MAG_ALIGN_SOFT_11   1.0f
#define MAG_ALIGN_SOFT_12   0.0f
#define MAG_ALIGN_SOFT_20   0.0f
#define MAG_ALIGN_SOFT_21   0.0f
#define MAG_ALIGN_SOFT_22   -1.0f

/* IMU 加热器配置。 */
#define TEMP_TARGET_C               40.0f    /* 加热目标及预热稳定判断的目标温度，单位 °C */
#define TEMP_LIMIT_C                60.0f    /* 加热安全温度上限，单位 °C*/
#define HEATER_CONTROL_PERIOD_S     0.25f    /* 温控闭环的最小更新间隔，单位 s */
#define HEATER_INVALID_FAULT_LIMIT  12U      /* 连续无效温控周期锁存门限，按 0.25 s 周期约 3.0 s（≥ 2 × 1.28 s 温度刷新周期） */
#define TEMP_TOL_C                  0.5f     /* 恒温达标及预热稳定判断的温度允许偏差，单位 °C */
#define HEATER_INTEGRAL_LIMIT_RATIO 0.5f     /* 温控积分项限幅占输出上限的非负比例，无量纲 */
#define HEATER_OUT_MAX              1000.0f  /* 温控器输出的正幅值上限，单位为归一化控制量 */
#define HEATER_KP                   330.0f   /* 温差比例增益，单位为控制量/°C，沿用 vqf 试验值，待本机标定 */
#define HEATER_KI                   24.0f    /* 温差积分增益，单位为控制量/(°C·s)，沿用 vqf 试验值，待本机标定 */
#define HEATER_KD                   0.0f     /* 温差微分增益，单位为控制量·s/°C*/

#endif
