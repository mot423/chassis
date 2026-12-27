/* 独立离线功率标定线程（仿照 calib_task.c 动态创建/自删模式，不占用 CubeMX 正式线程配置）：
 * - CHASSIS_POWER_ID_ENABLE 为 0 时不创建、0 CCMRAM；
 * - 运行时复用 chassis_port_get_snapshot()、supercap_get_data() 与 chassis_get_diag()，零重复 CAN 解码；
 * - 优先级 osPriorityNormal（低于 Chassis_Task 的 osPriorityAboveNormal），每 2 ms 紧随底盘控制拍采集，
 *   以 send_seq 保证不重录、可观测漏拍；收到 CMD_EXIT 后自动 osThreadExit() 释放任务栈。
 */
#include "power_id_task.h"

#include "calib_config.h"

#if CHASSIS_POWER_ID_ENABLE != 0U

#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#include "buzzer.h"
#include "chassis.h"
#include "chassis_port.h"
#include "chassis_power_id.h"
#include "super_capacitor.h"

/* 录制期链路掉线蜂鸣告警防抖参数（ms）：避免短鸣被立即覆盖或持续刷屏。 */
#define POWER_ID_FAULT_BEEP_GRACE_MS    200U
#define POWER_ID_FAULT_BEEP_COOLDOWN_MS 3000U

static float power_id_period_s = 0.002f;
static bool power_id_started;

static const osThreadAttr_t power_id_attributes = {
    .name = "power_id_task",
    .stack_size = 1536U,
    .priority = osPriorityNormal,
};

bool PowerId_TaskStart(float period_s)
{
    if (power_id_started)
    {
        return true;
    }
    power_id_period_s = (period_s > 0.0f) ? period_s : 0.002f;
    if (osThreadNew(PowerId_Task, NULL, &power_id_attributes) == NULL)
    {
        return false;
    }
    power_id_started = true;
    return true;
}

void PowerId_Task(void *argument)
{
    (void)argument;

    const uint32_t tick_freq = osKernelGetTickFreq();
    uint32_t period_ticks = (uint32_t)(power_id_period_s * (float)tick_freq + 0.5f);
    if (period_ticks < 1U)
    {
        period_ticks = 1U;
    }

    chassis_power_id_init(power_id_period_s);
    const bool buzzer_ready = buzzer_init();
    uint32_t prev_state = chassis_power_id_ctrl.state;
    uint32_t prev_run_id = chassis_power_id_ctrl.run_id;
    uint32_t rec_start_tick = 0U;
    uint32_t last_fault_beep_tick = 0U;
    bool has_fault_beep = false;
    if (buzzer_ready && prev_state == (uint32_t)CHASSIS_POWER_ID_ARMED)
    {
        buzzer_play(BUZZER_MELODY_DOUBLE_PULSE);
    }

    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_send_seq = 0U;
    bool has_seq = false;

    for (;;)
    {
        chassis_port_snapshot_t port_snap;
        chassis_diag_t diag;
        supercap_data_t supercap;

        chassis_port_get_snapshot(&port_snap);
        chassis_get_diag(&diag);
        supercap_get_data(&supercap);

        if (port_snap.send_seq != 0U && (!has_seq || port_snap.send_seq != last_send_seq))
        {
            if (has_seq)
            {
                const uint32_t delta = port_snap.send_seq - last_send_seq;
                if (delta > 1U)
                {
                    chassis_power_id_note_missed(delta - 1U);
                }
            }
            last_send_seq = port_snap.send_seq;
            has_seq = true;

            chassis_power_id_input_t input;
            for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
            {
                input.motors[i] = port_snap.motors[i];
            }
            input.chassis_power_w = supercap.chassis_power_w;
            input.referee_power_w = supercap.referee_power_w;
            input.supercap_rx_tick = supercap.rx_tick;
            input.supercap_rx_seq = supercap.rx_seq;
            input.cap_energy = supercap.cap_energy;
            input.motor_age_max_ms = port_snap.motor_age_max_ms;
            input.supercap_online = supercap.online;
            input.supercap_allow = supercap.online && !supercap.error;
            input.supercap_enabled = input.supercap_allow && supercap.output_on;

            chassis_power_id_record(port_snap.send_tick, diag.mode, diag.behavior,
                                    diag.power_unlimited, diag.zero_cmd_path,
                                    &input, port_snap.wheel_output);

            if (buzzer_ready)
            {
                const uint32_t cur_state = chassis_power_id_ctrl.state;
                const uint32_t cur_run_id = chassis_power_id_ctrl.run_id;
                if (cur_state == (uint32_t)CHASSIS_POWER_ID_RECORDING
                    && (prev_state != (uint32_t)CHASSIS_POWER_ID_RECORDING || cur_run_id != prev_run_id))
                {
                    buzzer_play(BUZZER_MELODY_BEEP_SINGLE);
                    rec_start_tick = port_snap.send_tick;
                    has_fault_beep = false;
                }
                else if (cur_state == (uint32_t)CHASSIS_POWER_ID_ARMED
                         && prev_state != (uint32_t)CHASSIS_POWER_ID_ARMED)
                {
                    buzzer_play(BUZZER_MELODY_DOUBLE_PULSE);
                }
                else if (cur_state == (uint32_t)CHASSIS_POWER_ID_DONE
                         && prev_state != (uint32_t)CHASSIS_POWER_ID_DONE)
                {
                    const bool has_valid = (chassis_power_id_log.header.count > 0U)
                        && (chassis_power_id_log.header.dropped_cycles < chassis_power_id_log.header.total_cycles);
                    buzzer_play(has_valid ? BUZZER_MELODY_ARPEGGIO_UP_3 : BUZZER_MELODY_ALARM_LONG);
                }
                else if (cur_state == (uint32_t)CHASSIS_POWER_ID_RECORDING)
                {
                    const uint8_t req_mask = CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE
                        | CHASSIS_POWER_ID_FLAG_CAP_ONLINE
                        | CHASSIS_POWER_ID_FLAG_CAP_NO_ERROR;
                    const bool link_fault = ((chassis_power_id_live.flags & req_mask) != req_mask);
                    if (link_fault
                        && (uint32_t)(port_snap.send_tick - rec_start_tick) >= POWER_ID_FAULT_BEEP_GRACE_MS
                        && (!has_fault_beep
                            || (uint32_t)(port_snap.send_tick - last_fault_beep_tick) >= POWER_ID_FAULT_BEEP_COOLDOWN_MS))
                    {
                        buzzer_play(BUZZER_MELODY_ALARM_LONG);
                        last_fault_beep_tick = port_snap.send_tick;
                        has_fault_beep = true;
                    }
                }
                prev_state = cur_state;
                prev_run_id = cur_run_id;
            }

            if (chassis_power_id_exit_requested())
            {
                power_id_started = false;
                osThreadExit();
            }
        }

        next_tick += period_ticks;
        osDelayUntil(next_tick);
    }
}

#else

bool PowerId_TaskStart(float period_s)
{
    (void)period_s;
    return false;
}

void PowerId_Task(void *argument)
{
    (void)argument;
}

#endif
