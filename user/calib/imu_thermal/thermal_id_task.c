/* 独立离线 IMU 温漂标定线程（仿照 calib_task.c 动态创建/自删模式，不占用 CubeMX 正式线程配置）：
 * - IMU_THERMAL_ID_ENABLE 为 0 时不创建、0 CCMRAM；
 * - 优先级 osPriorityBelowNormal，200 Hz（5 ms）读取 INS_Task 的只读原始快照 ins_get_raw() 与
 *   heater_get_status()，零重复 SPI/DRDY/温控实现；收到 CMD_EXIT 后恢复默认温控目标并 osThreadExit() 自删。
 */
#include "thermal_id_task.h"

#include "calib_config.h"

#if IMU_THERMAL_ID_ENABLE != 0U

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#include "buzzer.h"
#include "heater.h"
#include "imu_calib_config.h"
#include "imu_thermal_id.h"
#include "ins_task.h"

#define THERMAL_ID_TASK_PERIOD_MS       5U    /* 200 Hz 采样：1 s 窗 200 点，充分覆盖静止均值/振动 std 与 1.28 s 温度跳变沿 */
#define THERMAL_ID_SETTLE_STREAK        24U   /* 约 6 s（24 × 0.25 s 温控拍）连续处于 ±TEMP_TOL_C 内即蜂鸣提示已稳态 */
#define THERMAL_ID_FAULT_BEEP_COOLDOWN  5000U /* 振动/加热故障长鸣冷却间隔，ms */

static bool thermal_id_started;

static const osThreadAttr_t thermal_id_attributes = {
    .name = "thermal_id_task",
    .stack_size = 1536U,
    .priority = osPriorityBelowNormal,
};

bool ThermalId_TaskStart(void)
{
    if (thermal_id_started)
    {
        return true;
    }
    if (osThreadNew(ThermalId_Task, NULL, &thermal_id_attributes) == NULL)
    {
        return false;
    }
    thermal_id_started = true;
    return true;
}

void ThermalId_Task(void *argument)
{
    (void)argument;

    const uint32_t tick_freq = osKernelGetTickFreq();
    uint32_t period_ticks = (tick_freq * THERMAL_ID_TASK_PERIOD_MS + 999U) / 1000U;
    if (period_ticks < 1U)
    {
        period_ticks = 1U;
    }
    const float poll_hz = (float)tick_freq / (float)period_ticks;

    imu_thermal_id_init(poll_hz);
    const bool buzzer_ready = buzzer_init();
    uint32_t prev_state = imu_thermal_id_ctrl.state;
    uint32_t prev_run_id = imu_thermal_id_ctrl.run_id;
    float prev_target_c = imu_thermal_id_live.target_temp_c;
    uint32_t temp_in_tol_streak = 0U;
    bool target_settled_announced = false;
    uint32_t last_fault_beep_tick = 0U;
    bool has_fault_beep = false;
    if (buzzer_ready && prev_state == (uint32_t)IMU_THERMAL_ID_RECORDING)
    {
        buzzer_play(BUZZER_TONE_START);
    }

    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_gyro_seq = 0U;
    uint32_t last_acc_seq = 0U;
    uint32_t last_temp_seq = 0U;

    for (;;)
    {
        ins_raw_t raw;
        heater_status_t hs;
        bool temp_updated = false;

        ins_get_raw(&raw);
        heater_get_status(&hs);

        if (raw.gyro_seq != last_gyro_seq)
        {
            last_gyro_seq = raw.gyro_seq;
            imu_thermal_id_push_gyro(raw.gyro_tick, raw.gyro, raw.gyro_saturated);
        }
        if (raw.acc_seq != last_acc_seq)
        {
            last_acc_seq = raw.acc_seq;
            imu_thermal_id_push_accel(raw.accel);
        }
        if (raw.temp_seq != last_temp_seq)
        {
            last_temp_seq = raw.temp_seq;
            temp_updated = true;
            imu_thermal_id_push_temp(raw.temp_tick, raw.temp_c, raw.temp_valid,
                                     hs.last_output, hs.fault != HEATER_FAULT_NONE, hs.temp_in_tol);
        }

        if (buzzer_ready)
        {
            const uint32_t cur_state = imu_thermal_id_ctrl.state;
            const uint32_t cur_run_id = imu_thermal_id_ctrl.run_id;
            const float cur_target_c = imu_thermal_id_live.target_temp_c;
            const uint32_t now_tick = osKernelGetTickCount();
            bool tone_played = false;

            if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING
                && (prev_state != (uint32_t)IMU_THERMAL_ID_RECORDING || cur_run_id != prev_run_id))
            {
                buzzer_play(BUZZER_TONE_START);
                temp_in_tol_streak = 0U;
                target_settled_announced = false;
                has_fault_beep = false;
                tone_played = true;
            }
            else if (cur_state == (uint32_t)IMU_THERMAL_ID_DONE
                     && prev_state != (uint32_t)IMU_THERMAL_ID_DONE)
            {
                buzzer_play((imu_thermal_id_ctrl.count > 0U) ? BUZZER_TONE_SUCCESS : BUZZER_TONE_ERROR);
                tone_played = true;
            }
            else if (fabsf(cur_target_c - prev_target_c) >= 0.1f)
            {
                temp_in_tol_streak = 0U;
                target_settled_announced = false;
                if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING)
                {
                    buzzer_play(BUZZER_TONE_START);
                    tone_played = true;
                }
            }

            if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING && temp_updated)
            {
                if (cur_target_c > 0.0f && raw.temp_valid && hs.fault == HEATER_FAULT_NONE && hs.temp_in_tol)
                {
                    if (temp_in_tol_streak < THERMAL_ID_SETTLE_STREAK)
                    {
                        temp_in_tol_streak++;
                    }
                    if (!target_settled_announced && temp_in_tol_streak >= THERMAL_ID_SETTLE_STREAK)
                    {
                        target_settled_announced = true;
                        if (!tone_played)
                        {
                            buzzer_play(BUZZER_TONE_STEP_DONE);
                            tone_played = true;
                        }
                    }
                }
                else
                {
                    temp_in_tol_streak = 0U;
                }
            }

            if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING && !tone_played)
            {
                const bool heater_fault = (hs.fault != HEATER_FAULT_NONE);
                const bool motion_fault = ((imu_thermal_id_live.flags & IMU_THERMAL_ID_FLAG_ACC_MOTION) != 0U)
                    || (imu_thermal_id_live.gyr_std_max > CAL_GYR_SIGMA_MAX);
                if ((heater_fault || motion_fault)
                    && (!has_fault_beep
                        || (uint32_t)(now_tick - last_fault_beep_tick) >= THERMAL_ID_FAULT_BEEP_COOLDOWN))
                {
                    buzzer_play(BUZZER_TONE_ERROR);
                    last_fault_beep_tick = now_tick;
                    has_fault_beep = true;
                }
            }

            prev_state = cur_state;
            prev_run_id = cur_run_id;
            prev_target_c = cur_target_c;
        }

        if (imu_thermal_id_exit_requested())
        {
            thermal_id_started = false;
            osThreadExit();
        }

        next_tick += period_ticks;
        osDelayUntil(next_tick);
    }
}

#else

bool ThermalId_TaskStart(void)
{
    return false;
}

void ThermalId_Task(void *argument)
{
    (void)argument;
}

#endif
