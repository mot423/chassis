/* 独立离线功率标定线程（仿照 calib_task.c 动态创建/自删模式，不占用 CubeMX 正式线程配置）：
 * - CHASSIS_POWER_ID_ENABLE 为 0 时不创建、0 CCMRAM；
 * - 运行时复用 chassis_port_get_snapshot()、supercap_get_data() 与 chassis_get_diag()，零重复 CAN 解码；
 * - 优先级 osPriorityNormal（低于 Chassis_Task 的 osPriorityAboveNormal），每 2 ms 紧随底盘控制拍采集，
 *   以 send_seq 保证不重录、可观测漏拍；收到 CMD_EXIT 后自动 osThreadExit() 释放任务栈。
 */
#include "power_id_task.h"

#include "calib_config.h"

#if CHASSIS_POWER_ID_ENABLE != 0U

#include <math.h>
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
/* 自动空转摇杆接管死区（归一化 -1..1，约 ±20 计数）与硬超时上限（ms）。 */
#define POWER_ID_STICK_DEADZONE         0.03f
#define POWER_ID_AUTO_AIR_HARD_MS       7500U

typedef struct
{
    bool sweep_active;
    uint32_t sweep_start_tick;
    bool op_remote_lost;
    bool op_stick_active;
    uint32_t pending_abort_reason;
    uint32_t pending_abort_tick;
} power_id_bridge_t;

static float power_id_period_s = 0.002f;
static bool power_id_started;
static power_id_bridge_t power_id_bridge = {
    .op_remote_lost = true,
};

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

void PowerId_ApplyCommand(uint32_t tick, chassis_command_t *command)
{
    if (command == NULL)
    {
        return;
    }

    const bool stick_active = !isfinite(command->stick_x) || !isfinite(command->stick_y)
        || !isfinite(command->stick_wz)
        || (fabsf(command->stick_x) > POWER_ID_STICK_DEADZONE)
        || (fabsf(command->stick_y) > POWER_ID_STICK_DEADZONE)
        || (fabsf(command->stick_wz) > POWER_ID_STICK_DEADZONE);

    bool inject_sweep = false;
    bool zero_sticks = false;
    uint32_t elapsed_ms = 0U;

    const int32_t lock_state = osKernelLock();
    if (lock_state < 0)
    {
        return;
    }

    power_id_bridge.op_remote_lost = command->remote_lost;
    power_id_bridge.op_stick_active = stick_active;

    if (power_id_bridge.sweep_active)
    {
        const int32_t dt_signed = (int32_t)(tick - power_id_bridge.sweep_start_tick);
        elapsed_ms = (dt_signed > 0) ? (uint32_t)dt_signed : 0U;

        if (actChassis != CHASSIS_FREE_UNLIMITED)
        {
            power_id_bridge.sweep_active = false;
            power_id_bridge.pending_abort_reason = (uint32_t)CHASSIS_POWER_ID_AUTO_ABORT_MODE;
            power_id_bridge.pending_abort_tick = tick;
        }
        else if (command->remote_lost || stick_active)
        {
            power_id_bridge.sweep_active = false;
            power_id_bridge.pending_abort_reason = (uint32_t)CHASSIS_POWER_ID_AUTO_ABORT_STICK;
            power_id_bridge.pending_abort_tick = tick;
        }
        else if (elapsed_ms > POWER_ID_AUTO_AIR_HARD_MS)
        {
            power_id_bridge.sweep_active = false;
            power_id_bridge.pending_abort_reason = (uint32_t)CHASSIS_POWER_ID_AUTO_ABORT_TIMEOUT;
            power_id_bridge.pending_abort_tick = tick;
            zero_sticks = true;
        }
        else
        {
            inject_sweep = true;
        }
    }

    if (lock_state == 0)
    {
        (void)osKernelRestoreLock(lock_state);
    }

    if (inject_sweep)
    {
        command->stick_x = 0.0f;
        command->stick_y = 0.0f;
        command->stick_wz = chassis_power_id_air_sweep_stick_wz(elapsed_ms);
    }
    else if (zero_sticks)
    {
        command->stick_x = 0.0f;
        command->stick_y = 0.0f;
        command->stick_wz = 0.0f;
    }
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
    uint32_t prev_auto_status = chassis_power_id_ctrl.auto_status;
    uint32_t rec_start_tick = 0U;
    uint32_t last_fault_beep_tick = 0U;
    bool has_fault_beep = false;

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

            uint32_t abort_reason = 0U;
            uint32_t abort_tick = port_snap.send_tick;
            bool op_remote_lost = true;
            bool op_stick_active = true;
            const int32_t pre_lock = osKernelLock();
            if (pre_lock >= 0)
            {
                abort_reason = power_id_bridge.pending_abort_reason;
                abort_tick = power_id_bridge.pending_abort_tick;
                power_id_bridge.pending_abort_reason = 0U;
                op_remote_lost = power_id_bridge.op_remote_lost;
                op_stick_active = power_id_bridge.op_stick_active;
                if (pre_lock == 0)
                {
                    (void)osKernelRestoreLock(pre_lock);
                }
            }
            if (abort_reason != 0U)
            {
                chassis_power_id_abort_auto(abort_tick, (chassis_power_id_auto_status_t)abort_reason);
            }

            /* 自动空转启动前强制校验遥控在线且摇杆回中，不满足直接拒收并告警。 */
            if (chassis_power_id_ctrl.cmd == (uint32_t)CHASSIS_POWER_ID_CMD_AUTO_AIR
                && (op_remote_lost || op_stick_active))
            {
                chassis_power_id_ctrl.cmd = (uint32_t)CHASSIS_POWER_ID_CMD_NONE;
                chassis_power_id_ctrl.auto_status = (uint32_t)CHASSIS_POWER_ID_AUTO_ABORT_STICK;
            }

            chassis_power_id_record(port_snap.send_tick, diag.mode, diag.behavior,
                                    diag.power_unlimited, diag.zero_cmd_path,
                                    &input, port_snap.wheel_output);

            const bool want_sweep = chassis_power_id_air_sweep_active();
            const uint32_t sweep_start = chassis_power_id_air_sweep_start_tick();
            uint32_t late_abort = 0U;
            uint32_t late_abort_tick = port_snap.send_tick;
            const int32_t post_lock = osKernelLock();
            if (post_lock >= 0)
            {
                if (power_id_bridge.pending_abort_reason != 0U)
                {
                    late_abort = power_id_bridge.pending_abort_reason;
                    late_abort_tick = power_id_bridge.pending_abort_tick;
                    power_id_bridge.pending_abort_reason = 0U;
                    power_id_bridge.sweep_active = false;
                }
                else
                {
                    power_id_bridge.sweep_active = want_sweep;
                    power_id_bridge.sweep_start_tick = sweep_start;
                }
                if (post_lock == 0)
                {
                    (void)osKernelRestoreLock(post_lock);
                }
            }
            if (late_abort != 0U)
            {
                chassis_power_id_abort_auto(late_abort_tick, (chassis_power_id_auto_status_t)late_abort);
            }

            if (buzzer_ready)
            {
                const uint32_t cur_state = chassis_power_id_ctrl.state;
                const uint32_t cur_run_id = chassis_power_id_ctrl.run_id;
                const uint32_t cur_auto = chassis_power_id_ctrl.auto_status;
                const bool auto_aborted = (cur_auto >= (uint32_t)CHASSIS_POWER_ID_AUTO_ABORT_MODE);
                if (auto_aborted && cur_auto != prev_auto_status)
                {
                    buzzer_play(BUZZER_MELODY_ALARM_LONG);
                }
                else if (cur_state == (uint32_t)CHASSIS_POWER_ID_RECORDING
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
                    const bool has_valid = !auto_aborted
                        && (chassis_power_id_log.header.count > 0U)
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
                prev_auto_status = cur_auto;
            }

            if (chassis_power_id_exit_requested())
            {
                const int32_t exit_lock = osKernelLock();
                if (exit_lock >= 0)
                {
                    power_id_bridge.sweep_active = false;
                    if (exit_lock == 0)
                    {
                        (void)osKernelRestoreLock(exit_lock);
                    }
                }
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

void PowerId_ApplyCommand(uint32_t tick, chassis_command_t *command)
{
    (void)tick;
    (void)command;
}

#endif
