/* 按用户授权参考例程：INS 启动时由 Calib_TaskStart 创建一次性线程，无需 CubeMX 校准对象。
 * 名称 calib_task，入口 Calib_Task，优先级 osPriorityAboveNormal，栈 2048 字节。
 * 栈取自参考配置，完整调用链峰值和实测水位待验证；无需信号量或公开线程句柄。
 * CAL_ON_STARTUP 为零时不创建；结果发布后退出，INS 等待结果期间不读传感器。
 */
#include "calib_task.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "bmi088_driver.h"
#include "bias_config.h"
#include "calib_config.h"
#include "calibration_session.h"
#include "cmsis_os2.h"
#include "buzzer.h"
#include "heater.h"
#include "imu_calib_config.h"
#include "ins_drdy.h"

/* DRDY 硬件中断单拍等待超时、持续失联判定阈值与遥测节流间隔（毫秒）。 */
#define CALIB_DRDY_TIMEOUT_MS     5U
#define CALIB_GYRO_STALL_MS       100U
#define CALIB_LIVE_SYNC_PERIOD_MS 50U

static bool calibration_ready;
static bool calibration_failed;
static float calibrated_bias[CAL_AXES];
static float calibrated_sigma;
static float sensor_temp_c;
static cal_session_cfg_t calibration_config;
static cal_session_t calibration_session;

#if CAL_ON_STARTUP != 0U
_Static_assert(sizeof(imu_calib_live_t) == 68U, "静止零偏遥测块须为 68 字节");
imu_calib_live_t imu_calib_live;

static const osThreadAttr_t calib_attributes = {
    .name = "calib_task",
    .stack_size = 2048U,
    .priority = osPriorityAboveNormal,
};

static float calib_live_max_sigma(uint32_t count, const float m2[CAL_AXES])
{
    if (count < 2U)
    {
        return 0.0f;
    }
    const float denom = (float)(count - 1U);
    float max_std = 0.0f;
    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis)
    {
        const float var = m2[axis] / denom;
        max_std = fmaxf(max_std, sqrtf(fmaxf(var, 0.0f)));
    }
    return max_std;
}

static void calib_live_reset(void)
{
    memset(&imu_calib_live, 0, sizeof(imu_calib_live));
    imu_calib_live.target_temp_c = TEMP_TARGET_C;
    imu_calib_live.sample_target = CAL_SAMPLES;
    imu_calib_live.stable_target = 2U * TEMP_STABLE_N;
    imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_IDLE;
    imu_calib_live.last_status = (uint8_t)CAL_BUSY;
}

static void calib_live_sync_session(uint32_t now_tick, bool have_temp, cal_status_t status)
{
    const cal_session_state_t st = cal_session_state(&calibration_session);
    const gyro_cal_t *gc = &calibration_session.gyro_cal;
    const uint32_t stable_target = (calibration_config.stable_n > 0U)
        ? (2U * calibration_config.stable_n) : 1U;
    uint32_t stable_eff = calibration_session.stable_n;
    if (calibration_session.has_ref_temp)
    {
        stable_eff += calibration_config.stable_n;
    }
    if (stable_eff > stable_target)
    {
        stable_eff = stable_target;
    }

    imu_calib_live.tick_ms = now_tick;
    if (have_temp && isfinite(sensor_temp_c))
    {
        imu_calib_live.temp_c = sensor_temp_c;
    }
    imu_calib_live.target_temp_c = calibration_config.target_c;
    imu_calib_live.stable_n = stable_eff;
    imu_calib_live.stable_target = stable_target;
    imu_calib_live.sample_count = gc->gyr_n;
    imu_calib_live.sample_target = calibration_config.stationary.samples;
    imu_calib_live.last_status = (uint8_t)status;

    if (st == CAL_SESSION_WARMUP)
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_WARMUP;
        imu_calib_live.progress_pct = 5U + (stable_eff * 35U) / stable_target;
    }
    else if (st == CAL_SESSION_SAMPLE)
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_SAMPLE;
        const uint32_t target = (calibration_config.stationary.samples > 0U)
            ? calibration_config.stationary.samples : 1U;
        uint32_t sample_pct = (gc->gyr_n * 60U) / target;
        if (sample_pct > 60U)
        {
            sample_pct = 60U;
        }
        imu_calib_live.progress_pct = 40U + sample_pct;
        imu_calib_live.bias_x = gc->gyr_mean[0];
        imu_calib_live.bias_y = gc->gyr_mean[1];
        imu_calib_live.bias_z = gc->gyr_mean[2];
        imu_calib_live.gyr_std_max = calib_live_max_sigma(gc->gyr_n, gc->gyr_m2);
        imu_calib_live.acc_std_max = calib_live_max_sigma(gc->acc_n, gc->acc_m2);
        if (gc->temp_count > 0U)
        {
            imu_calib_live.ref_temp_c = gc->temp_mean;
        }
    }
    else if (st == CAL_SESSION_DONE)
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_DONE;
        imu_calib_live.progress_pct = 100U;
        imu_calib_live.gyr_std_max = calib_live_max_sigma(gc->gyr_n, gc->gyr_m2);
        imu_calib_live.acc_std_max = calib_live_max_sigma(gc->acc_n, gc->acc_m2);
    }
    else if (st == CAL_SESSION_FAIL)
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
        imu_calib_live.gyr_std_max = calib_live_max_sigma(gc->gyr_n, gc->gyr_m2);
        imu_calib_live.acc_std_max = calib_live_max_sigma(gc->acc_n, gc->acc_m2);
    }
}
#endif

static bool run_gyro_cal(void);

void Calib_Task(void *argument)
{
    (void)argument;
    bool success = false;

    if (heater_init() && buzzer_init())
    {
        success = run_gyro_cal();
        buzzer_play(success ? BUZZER_MELODY_ARPEGGIO_UP_3 : BUZZER_MELODY_ALARM_DOWN_2);
        if (!success)
        {
            heater_stop();
        }
    }
#if CAL_ON_STARTUP != 0U
    else
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
        imu_calib_live.last_status = (uint8_t)CAL_INVALID;
    }

    if (success)
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_DONE;
        imu_calib_live.progress_pct = 100U;
        imu_calib_live.last_status = (uint8_t)CAL_OK;
        imu_calib_live.ready = 1U;
        imu_calib_live.failed = 0U;
    }
    else
    {
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
        if (imu_calib_live.last_status == (uint8_t)CAL_BUSY || imu_calib_live.last_status == (uint8_t)CAL_OK)
        {
            imu_calib_live.last_status = (uint8_t)CAL_INVALID;
        }
        imu_calib_live.ready = 0U;
        imu_calib_live.failed = 1U;
    }
#endif

    /* 外设操作全部结束后再交接结果；仅任务参与，入口保证内核运行且未锁调度。 */
    (void)osKernelLock();
    calibration_ready = success;
    calibration_failed = !success;
    (void)osKernelUnlock();
    osThreadExit();
}

/* 仅在 INS 启动阶段调用一次；状态先于线程创建初始化，不保留退出后的无效句柄。 */
bool Calib_TaskStart(void)
{
#if CAL_ON_STARTUP != 0U
    calibration_ready = false;
    calibration_failed = false;
    calib_live_reset();
    if (osThreadNew(Calib_Task, NULL, &calib_attributes) == NULL)
    {
        calibration_failed = true;
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
        imu_calib_live.last_status = (uint8_t)CAL_INVALID;
        imu_calib_live.failed = 1U;
        return false;
    }
    return true;
#else
    return false;
#endif
}

bool Calib_IsReady(void)
{
    (void)osKernelLock();
    const bool ready = calibration_ready;
    (void)osKernelUnlock();
    return ready;
}

bool Calib_IsFailed(void)
{
    (void)osKernelLock();
    const bool failed = calibration_failed;
    (void)osKernelUnlock();
    return failed;
}

/* 仅在 Calib_IsReady 为真后调用 */
void Calib_GetBias(float *bias, float *sigma)
{
    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) bias[axis] = calibrated_bias[axis];
    *sigma = calibrated_sigma;
}

static bool run_gyro_cal(void)
{
    bmi088_sample_t gyro_sample = {{0.0f, 0.0f, 0.0f}, false};
    bmi088_sample_t accel_sample = {{0.0f, 0.0f, 0.0f}, false};
    uint32_t last_heater_tick;
    uint32_t last_gyro_drdy_tick;
#if CAL_ON_STARTUP != 0U
    uint32_t last_live_tick = 0U;
    bool has_live_tick = false;
#endif
    bool heater_update_due = true;
    bool have_temp = false;
    bool temp_fresh = false;
    bool first_beat = true;
    bool success = false;

    cal_session_default(&calibration_config);
    cal_session_init(&calibration_session, &calibration_config);
    cal_session_start(&calibration_session);

#if CAL_ACCEL_SELFTEST_ENABLE != 0U
#if CAL_ON_STARTUP != 0U
    imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_SELFTEST;
    imu_calib_live.progress_pct = 5U;
    imu_calib_live.selftest_ok = 0U;
#endif
    /* 赛前静止/温漂校准模式满足静态前提，先执行完整加速度计机械自检（含陀螺 BIST 与 rate_ok）；
     * 此时尚未绑定 DRDY 消费者，软复位期间的 EXTI 脉冲由 ISR 安全忽略。
     * 若自检失败，必须恢复常规初始化以保证 INS_Task 回退固定零偏后传感器仍可用。 */
    if (bmi088_init(true) != BMI088_OK)
    {
#if CAL_ON_STARTUP != 0U
        imu_calib_live.last_status = (uint8_t)CAL_INVALID;
        imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
#endif
        (void)bmi088_init(false);
        return false;
    }
#endif
    /* 放在机械自检忙等之后再鸣响，避免高优先级忙等阻塞低优先级定时器任务拉长首声。 */
    buzzer_play(BUZZER_MELODY_BEEP_SINGLE);
#if CAL_ON_STARTUP != 0U
    imu_calib_live.selftest_ok = 1U;
    calib_live_sync_session(osKernelGetTickCount(), false, CAL_BUSY);
#endif

    last_heater_tick = osKernelGetTickCount();
    last_gyro_drdy_tick = last_heater_tick;
    ins_drdy_bind_current_task();

    for (;;)
    {
        const bool gyro_drdy = ins_drdy_wait_gyro(CALIB_DRDY_TIMEOUT_MS, NULL);
        const uint32_t now_tick = osKernelGetTickCount();
        const cal_session_state_t previous_state = cal_session_state(&calibration_session);
        const bool heater_due = heater_update_due
                             || ((float)(now_tick - last_heater_tick) * 0.001f >= HEATER_CONTROL_PERIOD_S);
        bool accel_ready = false;

        if (heater_due)
        {
            float temp_c = 0.0f;
            bool heater_ok;

            if (bmi088_read_temp(&temp_c) == BMI088_OK)
            {
                /* 首次更新间隔为 0，至少按 1ms 计算避免 PID 微分除零。 */
                const uint32_t elapsed_ticks = now_tick - last_heater_tick;
                sensor_temp_c = temp_c;
                have_temp = true;
                temp_fresh = true;
                heater_ok = heater_update(sensor_temp_c, (float)(elapsed_ticks ? elapsed_ticks : 1U) * 0.001f);
            }
            else
            {
                temp_fresh = false;
                heater_ok = heater_report_read_error();
            }
            last_heater_tick = now_tick;
            heater_update_due = false;
            if (!heater_ok)
            {
#if CAL_ON_STARTUP != 0U
                calib_live_sync_session(now_tick, have_temp, CAL_TEMP);
                imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
#endif
                break;
            }
        }

        /* 优先使用 PC4 硬件 EXTI 置位的 DRDY 标志；仅在首拍或超时兜底时经 SPI 查 ACC_STATUS。 */
        accel_ready = ins_drdy_take_accel();
        if (!accel_ready && (first_beat || !gyro_drdy))
        {
            if (bmi088_accel_drdy(&accel_ready) != BMI088_OK)
            {
                accel_ready = false;
            }
        }
        first_beat = false;

        if (accel_ready)
        {
            if (bmi088_read_accel(&accel_sample) != BMI088_OK || accel_sample.saturated)
            {
                accel_ready = false;
            }
        }

        if (gyro_drdy)
        {
            last_gyro_drdy_tick = now_tick;
            if (have_temp && bmi088_read_gyro(&gyro_sample) == BMI088_OK && !gyro_sample.saturated)
            {
                const cal_status_t status = cal_session_push(&calibration_session, now_tick,
                                                             gyro_sample.data, accel_sample.data,
                                                             accel_ready, temp_fresh ? sensor_temp_c : NAN);
                const cal_session_state_t current_state = cal_session_state(&calibration_session);
                if (previous_state == CAL_SESSION_WARMUP
                    && current_state == CAL_SESSION_SAMPLE)
                {
                    buzzer_play(BUZZER_MELODY_CHIRP_UP_2);
                }
                if (status == CAL_OK)
                {
                    const gyro_bias_t *result = cal_session_result(&calibration_session);
                    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) calibrated_bias[axis] = result->bias[axis];
                    calibrated_sigma = fmaxf(result->sigma, GYRO_SIGMA_MIN);
#if CAL_ON_STARTUP != 0U
                    calib_live_sync_session(now_tick, have_temp, CAL_OK);
                    imu_calib_live.bias_x = calibrated_bias[0];
                    imu_calib_live.bias_y = calibrated_bias[1];
                    imu_calib_live.bias_z = calibrated_bias[2];
                    imu_calib_live.sigma = calibrated_sigma;
                    imu_calib_live.ref_temp_c = result->ref_temp_c;
#endif
                    success = true;
                    break;
                }
                if (status >= CAL_GYR_MOTION)
                {
#if CAL_ON_STARTUP != 0U
                    calib_live_sync_session(now_tick, have_temp, status);
#endif
                    break;
                }
#if CAL_ON_STARTUP != 0U
                if (current_state != previous_state
                    || !has_live_tick
                    || (uint32_t)(now_tick - last_live_tick) >= CALIB_LIVE_SYNC_PERIOD_MS)
                {
                    calib_live_sync_session(now_tick, have_temp, status);
                    last_live_tick = now_tick;
                    has_live_tick = true;
                }
#endif
            }
        }
        else if ((now_tick - last_gyro_drdy_tick) >= CALIB_GYRO_STALL_MS)
        {
#if CAL_ON_STARTUP != 0U
            calib_live_sync_session(now_tick, have_temp, CAL_GAP);
            imu_calib_live.stage = (uint8_t)IMU_CALIB_STAGE_FAIL;
#endif
            break;
        }
    }

    ins_drdy_unbind_current_task();
    return success;
}
