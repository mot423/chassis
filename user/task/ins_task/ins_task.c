/* CubeMX 创建说明：姿态常驻线程，名称 ins_task，入口 INS_Task，优先级 osPriorityHigh，栈 2048 字节（512 字）。
 * 硬件同步：由 BMI088 INT3 (PC5 / EXTI9_5, 1 kHz) 与 INT1 (PC4 / EXTI4, 400 Hz) 驱动采样，
 * SPI1 为 16 分频（5.25 MHz）整帧阻塞突发读；等待超时 5 ms 兜底，不喂 WATCH_IMU 以触发 100 ms 过期保护。
 * 磁力计与 9D 融合：默认 INS_VQF_USE_9D == 0U 时走纯 6D 链路且不访问 I2C3/IST8310；
 * 置 INS_VQF_USE_9D == 1U 时启用 IST8310 (I2C3 400 kHz 非阻塞中断读, PG3 / EXTI3, 200 Hz) 与 VQF 9D（异常自动降级 6D），
 * CubeMX 中需启用 I2C3_EV_IRQn 与 I2C3_ER_IRQn，抢占优先级 5。
 * CAL_ON_STARTUP 非零时，由 Calib_TaskStart 动态创建一次性校准线程，本任务等待交接后再绑定 DRDY 中断。
 */
//
// 创建日期：2026/10/7。
//
#include "ins_task.h"
#include "world_heading.h"

#include <math.h>
#include <stdint.h>

#include "cmsis_os2.h"

#include "bmi088_driver.h"
#include "bias_config.h"
#include "calib_config.h"
#if CAL_ON_STARTUP != 0U
#include "calib_task.h"
#endif
#if IMU_THERMAL_ID_ENABLE != 0U
#include "thermal_id_task.h"
#endif
#if INS_MAG_ENABLE != 0U
#include "ist8310_driver.h"
#endif
#include "heater.h"
#include "ins_drdy.h"
#include "user_dwt.h"
#include "vqf.h"
#include "watchdog_control.h"

#define RAD_TO_DEG            57.295779513f
#define DEG_TO_RAD            0.01745329252f
/* 硬件 GYRO DRDY 等待超时（毫秒）：有限等待确保 INT3 异常时温控不挂死且停止喂狗。 */
#define INS_DRDY_TIMEOUT_MS   5U
/* DWT 实测陀螺积分步长合法窗口（微秒）：超出范围回退名义周期 VQF_GYR_DT，防止首拍或断点造成过大积分。 */
#define INS_DT_MIN_US            200U
#define INS_DT_MAX_US            20000U
#if INS_MAG_ENABLE != 0U
/* IST8310 启动最大重试次数、运行期异步读超时（ms）、连续错脱机门限及最小有效磁场模长（uT）。 */
#define INS_MAG_INIT_RETRIES     2U
#define INS_MAG_ASYNC_TIMEOUT_MS 3U
#define INS_MAG_ERR_LIMIT        10U
#define INS_MAG_MIN_NORM_UT      1e-3f
#endif

_Static_assert(VQF_GYR_DT > 0.0f && VQF_ACC_DT > 0.0f && VQF_MAG_DT > 0.0f,
               "VQF 采样周期须为正（检查 bias_config.h 是否误填零偏）");

static float attitude_quaternion[4];
static vqf_real_t gyro_bias[CAL_AXES];
static vqf_real_t gyro_bias_sigma;
static float imu_temperature_c;
static bool heater_ok;
static ins_raw_t ins_raw_snapshot;
#if INS_MAG_ENABLE != 0U
static bool mag_online;
static uint8_t mag_err_streak;
#endif
#if INS_VQF_USE_9D != 0U
static bool vqf_mag_dist_detected;
#endif

static void quat_to_euler(const float *q, float *euler);
static bool startup_ready(void);
#if INS_MAG_ENABLE != 0U
static bool ist8310_startup_init(void);
static void mag_apply_calibration(const float raw_ut[3], float out_ut[3]);
#endif

void INS_Task(void *argument)
{
    uint32_t last_heater_tick;
    uint32_t last_gyr_cycles = 0U;
    bool have_last_gyr_cycles = false;
    bool first_beat = true;
    (void)argument;

    if (!startup_ready())
    {
        for (;;)
        {
            osDelay(1000U);
        }
    }

#if INS_VQF_USE_9D != 0U
    initVqf(VQF_GYR_DT, VQF_ACC_DT, VQF_MAG_DT);
    vqf_mag_dist_detected = getMagDistDetected();
#else
    initVqf(VQF_GYR_DT, VQF_ACC_DT, 0.0f);
#endif
    setBiasEstimate(gyro_bias, gyro_bias_sigma);
#if INS_MAG_ENABLE != 0U
    /* INS_Task 独占 I2C3/IST8310：初始化失败不阻塞主循环，9D 模式下 delta=0 自动等价退化为 6D。 */
    mag_err_streak = 0U;
    mag_online = ist8310_startup_init();
#endif
#if IMU_THERMAL_ID_ENABLE != 0U
    /* 温漂标定模式：在首个温控拍前立即关断加热，确保先记录加热前的真实冷机初始温度。 */
    heater_set_target_temp(0.0f);
    (void)ThermalId_TaskStart();
#endif
    last_heater_tick = osKernelGetTickCount();
    ins_drdy_bind_current_task();

    for (;;)
    {
        bmi088_sample_t gyro_sample;
        bmi088_sample_t accel_sample;
        uint32_t gyro_cycles = 0U;
        bool gyro_ok = false;
        bool accel_ready = false;

        const bool gyro_drdy = ins_drdy_wait_gyro(INS_DRDY_TIMEOUT_MS, &gyro_cycles);
        const uint32_t now_tick = osKernelGetTickCount();
        const bool poll_fallback = first_beat || !gyro_drdy;
        first_beat = false;

        if (gyro_drdy)
        {
            float gyr_dt = VQF_GYR_DT;
            if (have_last_gyr_cycles)
            {
                const uint32_t dt_us = dwt_to_us(gyro_cycles - last_gyr_cycles);
                if (dt_us >= INS_DT_MIN_US && dt_us <= INS_DT_MAX_US)
                {
                    gyr_dt = (float)dt_us * 1e-6f;
                }
            }
            last_gyr_cycles = gyro_cycles;
            have_last_gyr_cycles = true;

            gyro_ok = (bmi088_read_gyro(&gyro_sample) == BMI088_OK);
            if (gyro_ok)
            {
                watchdog_control_feed(WATCH_IMU);
                const int32_t lock = osKernelLock();
                if (lock >= 0)
                {
                    ins_raw_snapshot.gyro[0] = gyro_sample.data[0];
                    ins_raw_snapshot.gyro[1] = gyro_sample.data[1];
                    ins_raw_snapshot.gyro[2] = gyro_sample.data[2];
                    ins_raw_snapshot.gyro_tick = now_tick;
                    ins_raw_snapshot.gyro_saturated = gyro_sample.saturated;
                    ins_raw_snapshot.gyro_seq++;
                }
                if (lock == 0)
                {
                    (void)osKernelRestoreLock(lock);
                }
                updateGyrDt(gyro_sample.data, gyr_dt);
            }
        }
        else
        {
            /* 硬件 INT3 超时：重置周期锚点，防止恢复首拍将中断空窗算入 dt；不喂 WATCH_IMU 触发过期保护。 */
            have_last_gyr_cycles = false;
        }

        /* 优先消费 PC4 硬件 EXTI 标志直接读加速度计；仅在初始化首拍或超时兜底时经 SPI 查 ACC_STATUS。 */
        accel_ready = ins_drdy_take_accel();
        if (!accel_ready && poll_fallback)
        {
            if (bmi088_accel_drdy(&accel_ready) != BMI088_OK)
            {
                accel_ready = false;
            }
        }

        if (accel_ready)
        {
            if (bmi088_read_accel(&accel_sample) == BMI088_OK && !accel_sample.saturated)
            {
                const int32_t lock = osKernelLock();
                if (lock >= 0)
                {
                    ins_raw_snapshot.accel[0] = accel_sample.data[0];
                    ins_raw_snapshot.accel[1] = accel_sample.data[1];
                    ins_raw_snapshot.accel[2] = accel_sample.data[2];
                    ins_raw_snapshot.acc_seq++;
                }
                if (lock == 0)
                {
                    (void)osKernelRestoreLock(lock);
                }
                updateAcc(accel_sample.data);
            }
        }

#if INS_MAG_ENABLE != 0U
        /* 磁力计 200 Hz 非阻塞中断采样：先消费上一拍已完成的 I2C3 中断读取（超时自动非阻塞中止复位），
         * 再在总线空闲且收到 PG3 EXTI3（或首拍/陀螺超时兜底）时发起下一次 6 字节异步突发读，零阻塞 1 kHz 陀螺主环。 */
        if (mag_online)
        {
            ist8310_sample_t mag_sample;
            const ist8310_async_status_t mag_status = ist8310_poll_mag(&mag_sample, now_tick, INS_MAG_ASYNC_TIMEOUT_MS);
            if (mag_status == IST8310_ASYNC_DONE)
            {
                float mag_cal[3];
                mag_err_streak = 0U;
                mag_apply_calibration(mag_sample.data, mag_cal);

                const float mag_norm_sq = mag_cal[0] * mag_cal[0]
                                        + mag_cal[1] * mag_cal[1]
                                        + mag_cal[2] * mag_cal[2];
                const bool mag_valid = !mag_sample.saturated
                                    && isfinite(mag_cal[0])
                                    && isfinite(mag_cal[1])
                                    && isfinite(mag_cal[2])
                                    && (mag_norm_sq >= (INS_MAG_MIN_NORM_UT * INS_MAG_MIN_NORM_UT));

                const int32_t lock = osKernelLock();
                if (lock >= 0)
                {
                    ins_raw_snapshot.mag[0] = mag_cal[0];
                    ins_raw_snapshot.mag[1] = mag_cal[1];
                    ins_raw_snapshot.mag[2] = mag_cal[2];
                    ins_raw_snapshot.mag_tick = now_tick;
                    ins_raw_snapshot.mag_saturated = mag_sample.saturated;
                    ins_raw_snapshot.mag_valid = mag_valid;
                    ins_raw_snapshot.mag_seq++;
                }
                if (lock == 0)
                {
                    (void)osKernelRestoreLock(lock);
                }

#if INS_VQF_USE_9D != 0U
                if (mag_valid)
                {
                    updateMag(mag_cal);
                    vqf_mag_dist_detected = getMagDistDetected();
                }
#endif
            }
            else if (mag_status == IST8310_ASYNC_ERROR || mag_status == IST8310_ASYNC_TIMEOUT)
            {
                if (++mag_err_streak >= INS_MAG_ERR_LIMIT)
                {
                    mag_online = false;
                }
            }

            if (mag_online && !ist8310_is_busy())
            {
                const bool mag_ready = ins_drdy_take_mag() || poll_fallback;
                if (mag_ready && ist8310_start_read_mag(now_tick) != IST8310_OK)
                {
                    if (++mag_err_streak >= INS_MAG_ERR_LIMIT)
                    {
                        mag_online = false;
                    }
                }
            }
        }
#endif

        /* 仅在温控周期到达时读取片上温度，避免 1 kHz 重复轮询 0.78 Hz 更新的温度寄存器。 */
        const uint32_t heater_elapsed_ticks = now_tick - last_heater_tick;
        if ((float)heater_elapsed_ticks * 0.001f >= HEATER_CONTROL_PERIOD_S)
        {
            float temp_c = 0.0f;
            const bool temp_ok = (bmi088_read_temp(&temp_c) == BMI088_OK);
            if (temp_ok)
            {
                imu_temperature_c = temp_c;
                heater_ok = heater_update(imu_temperature_c, (float)heater_elapsed_ticks * 0.001f);
            }
            else
            {
                heater_ok = heater_report_read_error();
            }
            const int32_t lock = osKernelLock();
            if (lock >= 0)
            {
                ins_raw_snapshot.temp_c = temp_c;
                ins_raw_snapshot.temp_tick = now_tick;
                ins_raw_snapshot.temp_valid = temp_ok;
                ins_raw_snapshot.temp_seq++;
            }
            if (lock == 0)
            {
                (void)osKernelRestoreLock(lock);
            }
            last_heater_tick = now_tick;
        }

        if (gyro_ok)
        {
            float euler_degrees[3];
            float current_gyro_bias[CAL_AXES];

#if INS_VQF_USE_9D != 0U
            getQuat9D(attitude_quaternion);
#else
            getQuat6D(attitude_quaternion);
#endif
            quat_to_euler(attitude_quaternion, euler_degrees);
            (void)getBiasEstimate(current_gyro_bias);

            const float gyro_z = gyro_sample.data[2] - current_gyro_bias[2];
            const float raw_yaw_rad = euler_degrees[2] * DEG_TO_RAD;
            world_heading_update(raw_yaw_rad, gyro_z, now_tick);
        }
        else
        {
            /* 本地陀螺超时或读失败时仍推进世界航向，使其可在自动导航下无缝降级为纯雷达+0x320 维持。 */
            world_heading_update(NAN, NAN, now_tick);
        }
    }
}

void ins_get_raw(ins_raw_t *out)
{
    if (out == NULL)
    {
        return;
    }
    const int32_t lock = osKernelLock();
    if (lock >= 0)
    {
        *out = ins_raw_snapshot;
    }
    if (lock == 0)
    {
        (void)osKernelRestoreLock(lock);
    }
}

static bool startup_ready(void)
{
#if CAL_ON_STARTUP != 0U
    if (Calib_TaskStart())
    {
        while (!Calib_IsReady() && !Calib_IsFailed()) osDelay(10U);
        if (Calib_IsReady())
        {
            Calib_GetBias(gyro_bias, &gyro_bias_sigma);
            return true;
        }
    }
    /* 校准未成功时回退固定零偏，继续姿态解算。 */
#endif
    gyro_bias[0] = GYR_BIAS_X;
    gyro_bias[1] = GYR_BIAS_Y;
    gyro_bias[2] = GYR_BIAS_Z;
    gyro_bias_sigma = fmaxf(GYR_BIAS_PRIOR_SIGMA, GYRO_SIGMA_MIN);
#if CAL_ON_STARTUP != 0U
    /* 加热启动失败时保持零输出，不阻止固定零偏下的姿态解算。 */
    (void)heater_init();
    return true;
#else
    return heater_init();
#endif
}

static void quat_to_euler(const float *q, float *euler)
{
    float sin_pitch;

    euler[0] = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                      1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * RAD_TO_DEG;

    sin_pitch = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    else if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }
    euler[1] = asinf(sin_pitch) * RAD_TO_DEG;

    euler[2] = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                      1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * RAD_TO_DEG;
}

#if INS_MAG_ENABLE != 0U
static bool ist8310_startup_init(void)
{
    for (uint32_t attempt = 0U; attempt < INS_MAG_INIT_RETRIES; ++attempt)
    {
        if (ist8310_init() == IST8310_OK)
        {
            return true;
        }
    }
    return false;
}

static void mag_apply_calibration(const float raw_ut[3], float out_ut[3])
{
    const float dx = raw_ut[0] - MAG_HARD_IRON_X;
    const float dy = raw_ut[1] - MAG_HARD_IRON_Y;
    const float dz = raw_ut[2] - MAG_HARD_IRON_Z;

    out_ut[0] = MAG_ALIGN_SOFT_00 * dx + MAG_ALIGN_SOFT_01 * dy + MAG_ALIGN_SOFT_02 * dz;
    out_ut[1] = MAG_ALIGN_SOFT_10 * dx + MAG_ALIGN_SOFT_11 * dy + MAG_ALIGN_SOFT_12 * dz;
    out_ut[2] = MAG_ALIGN_SOFT_20 * dx + MAG_ALIGN_SOFT_21 * dy + MAG_ALIGN_SOFT_22 * dz;
}
#endif
