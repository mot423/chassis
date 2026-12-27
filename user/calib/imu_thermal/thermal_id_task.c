/* 独立离线 IMU 温漂标定线程（仿照 calib_task.c 动态创建/自删模式，不占用 CubeMX 正式线程配置）：
 * - IMU_THERMAL_ID_ENABLE 为 0 时不创建、0 CCMRAM；
 * - 优先级 osPriorityBelowNormal，200 Hz（5 ms）读取 INS_Task 的只读原始快照 ins_get_raw() 与
 *   heater_get_status()，零重复 SPI/DRDY/温控实现；
 * - 上电自动执行“加热前冷机静置 20 s (0% PWM，记录起点温度) → 低温工作区加密平滑升温 (<=42°C +0.08°C/s，
 *   42..52°C +0.14°C/s) → 52°C 保温 30 s → PID 慢降温回落至冷机初温 +3°C（完整覆盖低温区回滞对照）
 *   → 自动冻结并恢复默认 40°C”；上位机手动写目标或 STOP 时立即礼让。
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

#define THERMAL_ID_TASK_PERIOD_MS        5U      /* 200 Hz 采样：1 s 窗 200 点，覆盖静止均值/std 与 1.28 s 温度跳变沿 */
#define THERMAL_ID_SETTLE_STREAK         24U     /* 约 6 s（24 × 0.25 s 温控拍）连续处于 ±TEMP_TOL_C 内即判定已达稳态 */
#define THERMAL_ID_COLD_HOLD_MS          20000U  /* 加热前冷机基线静置 20 s（0% PWM，记录未加热真实起点温度与零偏） */
#define THERMAL_ID_AUTO_MIN_TARGET_C     15.0f   /* 加热器安全目标下限，°C */
#define THERMAL_ID_LOW_BAND_MAX_C        42.0f   /* 正式工况核心低温工作区上限（40 °C 恒温点 + 2 °C 超调裕量） */
#define THERMAL_ID_AUTO_HEAT_TARGET_C    52.0f   /* 自动往返扫温高温上限（受 55 °C 安全钳位与 60 °C 硬保护约束） */
#define THERMAL_ID_RAMP_UP_LOW_C_PER_S   0.08f   /* 低温工作区 (<=42°C) 加密平滑升温斜率（+4.8 °C/min，降热梯度） */
#define THERMAL_ID_RAMP_UP_HIGH_C_PER_S  0.14f   /* 高温扩展区 (42..52°C) 平滑升温斜率（+8.4 °C/min，控制总时长） */
#define THERMAL_ID_RAMP_UP_LEAD_LOW_C    1.5f    /* 低温工作区升温期望最大超前量，°C */
#define THERMAL_ID_RAMP_UP_LEAD_HIGH_C   2.0f    /* 高温扩展区升温期望最大超前量，°C */
#define THERMAL_ID_AUTO_HEAT_MAX_MS      480000U /* 自动升温最长等待 8 min（防极冷环境满载平衡卡死） */
#define THERMAL_ID_HIGH_SOAK_MS          30000U  /* 52 °C 顶部稳态保温 30 s 让芯片/PCB 热平衡 */
#define THERMAL_ID_RAMP_DOWN_HIGH_C_PER_S 0.12f  /* 高温扩展区 (52..42°C) PID 慢降温斜率（-7.2 °C/min） */
#define THERMAL_ID_RAMP_DOWN_LOW_C_PER_S  0.08f  /* 低温工作区 (<=42°C) PID 慢降温斜率（-4.8 °C/min，加密回滞对照） */
#define THERMAL_ID_RAMP_DOWN_LAG_MAX_C   1.5f    /* 降温期望最多落后实测温度 1.5 °C，近室温平滑趋零无突变 */
#define THERMAL_ID_AUTO_COOL_FALLBACK_DROP_C 22.0f /* 无冷机初温记录时的兜底回落温跨，°C */
#define THERMAL_ID_AUTO_COOL_MIN_DROP_C  10.0f   /* 降温段最小有效回落温跨，°C */
#define THERMAL_ID_AUTO_COOL_MARGIN_C    3.0f    /* 相对加热前冷机初温的回落目标裕量（回落至 T_cold + 3 °C） */
#define THERMAL_ID_AUTO_COOL_MAX_MS      600000U /* 自动慢降温最长等待 10 min（保证总时长在 CCMRAM 容量内） */
#define THERMAL_ID_AUTO_FINISH_PCT       98U     /* CCMRAM 达 98% 自动冻结并恢复默认 40 °C 恒温 */
#define THERMAL_ID_COOL_DROP_DONE_C      15.0f   /* 手动降温模式下回落满 15 °C 提示温跨达标 */
#define THERMAL_ID_NEAR_FULL_PCT         90U     /* CCMRAM 录满前 90% 进度预警 */
#define THERMAL_ID_FAULT_BEEP_COOLDOWN   5000U   /* 振动/加热故障告警冷却间隔，ms */

static bool thermal_id_started;

static const osThreadAttr_t thermal_id_attributes = {
    .name = "thermal_id_task",
    .stack_size = 1536U,
    .priority = osPriorityBelowNormal,
};

static float clamp_safe_target(float target_c)
{
    return fminf(fmaxf(target_c, THERMAL_ID_AUTO_MIN_TARGET_C), THERMAL_ID_AUTO_HEAT_TARGET_C);
}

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
    /* 上电首阶段强制 0% PWM 静置 20 s，记录加热前的真实冷机初始温度与零偏基线。 */
    imu_thermal_id_set_cooling_hint(false);
    imu_thermal_id_set_auto_stage(IMU_THERMAL_AUTO_COLD_HOLD);
    imu_thermal_id_ctrl.target_temp_c = 0.0f;

    const bool buzzer_ready = buzzer_init();
    uint32_t prev_state = imu_thermal_id_ctrl.state;
    uint32_t prev_run_id = imu_thermal_id_ctrl.run_id;
    float prev_target_c = 0.0f;
    imu_thermal_auto_stage_t auto_stage = IMU_THERMAL_AUTO_COLD_HOLD;
    float auto_written_target_c = 0.0f;
    float ramp_target_c = THERMAL_ID_AUTO_MIN_TARGET_C;
    bool ramp_seeded = false;
    uint32_t last_ramp_tick = osKernelGetTickCount();
    uint32_t auto_stage_start_tick = last_ramp_tick;
    bool cold_hold_clock_started = false;
    double cold_temp_sum = 0.0;
    uint32_t cold_temp_cnt = 0U;
    bool has_cold_start_temp = false;
    float cold_start_temp_c = 0.0f;
    float cool_floor_c = THERMAL_ID_AUTO_MIN_TARGET_C;
    uint32_t temp_in_tol_streak = 0U;
    bool target_settled_announced = false;
    uint32_t settled_tick = 0U;
    bool high_soak_announced = false;
    bool cooling_active = false;
    bool has_cool_start_temp = false;
    float cool_start_temp_c = 0.0f;
    bool cool_drop_announced = false;
    bool near_full_announced = false;
    uint32_t last_fault_beep_tick = 0U;
    bool has_fault_beep = false;
    if (buzzer_ready && prev_state == (uint32_t)IMU_THERMAL_ID_RECORDING)
    {
        buzzer_play(BUZZER_MELODY_BEEP_SINGLE);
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
        const uint32_t now_tick = osKernelGetTickCount();

        /* 若上位机/调试器手动修改了目标温度或发送 STOP，则立即礼让切换为手动模式。 */
        if (auto_stage != IMU_THERMAL_AUTO_MANUAL && auto_stage != IMU_THERMAL_AUTO_DONE)
        {
            const float ctrl_req = imu_thermal_id_ctrl.target_temp_c;
            if (!isfinite(ctrl_req) || fabsf(ctrl_req - auto_written_target_c) >= 0.25f
                || imu_thermal_id_ctrl.cmd == (uint32_t)IMU_THERMAL_ID_CMD_STOP)
            {
                auto_stage = IMU_THERMAL_AUTO_MANUAL;
                imu_thermal_id_set_cooling_hint(false);
                imu_thermal_id_set_auto_stage(auto_stage);
            }
        }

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

        const uint32_t cur_state = imu_thermal_id_ctrl.state;
        const uint32_t cur_run_id = imu_thermal_id_ctrl.run_id;
        const float cur_target_c = imu_thermal_id_live.target_temp_c;
        bool tone_played = false;

        if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING
            && (prev_state != (uint32_t)IMU_THERMAL_ID_RECORDING || cur_run_id != prev_run_id))
        {
            /* 新一轮 START 重录：先 0% PWM 静置 20 s 记录当前起点温度，再平滑往返扫温。 */
            auto_stage = IMU_THERMAL_AUTO_COLD_HOLD;
            imu_thermal_id_set_cooling_hint(false);
            imu_thermal_id_set_auto_stage(auto_stage);
            cold_hold_clock_started = raw.temp_valid && isfinite(raw.temp_c);
            cold_temp_sum = cold_hold_clock_started ? (double)raw.temp_c : 0.0;
            cold_temp_cnt = cold_hold_clock_started ? 1U : 0U;
            has_cold_start_temp = cold_hold_clock_started;
            cold_start_temp_c = cold_hold_clock_started ? raw.temp_c : 0.0f;
            ramp_seeded = false;
            ramp_target_c = THERMAL_ID_AUTO_MIN_TARGET_C;
            auto_written_target_c = 0.0f;
            imu_thermal_id_ctrl.target_temp_c = 0.0f;
            last_ramp_tick = now_tick;
            auto_stage_start_tick = now_tick;
            temp_in_tol_streak = 0U;
            target_settled_announced = false;
            high_soak_announced = false;
            cooling_active = false;
            has_cool_start_temp = false;
            cool_start_temp_c = 0.0f;
            cool_drop_announced = false;
            near_full_announced = false;
            has_fault_beep = false;
            if (buzzer_ready)
            {
                buzzer_play(BUZZER_MELODY_BEEP_SINGLE);
                tone_played = true;
            }
        }
        else if (cur_state == (uint32_t)IMU_THERMAL_ID_DONE
                 && prev_state != (uint32_t)IMU_THERMAL_ID_DONE)
        {
            imu_thermal_id_set_cooling_hint(false);
            if (auto_stage != IMU_THERMAL_AUTO_MANUAL && auto_stage != IMU_THERMAL_AUTO_DONE)
            {
                imu_thermal_id_ctrl.target_temp_c = -1.0f;
                auto_written_target_c = -1.0f;
                auto_stage = IMU_THERMAL_AUTO_DONE;
                imu_thermal_id_set_auto_stage(auto_stage);
            }
            if (buzzer_ready)
            {
                buzzer_play((imu_thermal_id_ctrl.count > 0U)
                    ? BUZZER_MELODY_FANFARE_UP_4 : BUZZER_MELODY_ALARM_DOWN_2);
                tone_played = true;
            }
        }
        else if (auto_stage == IMU_THERMAL_AUTO_MANUAL
                 && (last_gyro_seq != 0U || last_temp_seq != 0U)
                 && fabsf(cur_target_c - prev_target_c) >= 0.1f)
        {
            temp_in_tol_streak = 0U;
            target_settled_announced = false;
            high_soak_announced = false;
            cooling_active = (cur_target_c == 0.0f);
            has_cool_start_temp = cooling_active && raw.temp_valid && isfinite(raw.temp_c);
            cool_start_temp_c = has_cool_start_temp ? raw.temp_c : 0.0f;
            cool_drop_announced = false;
            if (buzzer_ready && cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING)
            {
                buzzer_play(cooling_active ? BUZZER_MELODY_CHIRP_DOWN_2 : BUZZER_MELODY_BEEP_SINGLE);
                tone_played = true;
            }
        }

        if (cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING && temp_updated)
        {
            const float raw_dt_s = (float)(now_tick - last_ramp_tick) * 0.001f;
            const float dt_s = fminf(fmaxf(raw_dt_s, 0.01f), 2.0f);
            last_ramp_tick = now_tick;

            if (!has_cold_start_temp && raw.temp_valid && isfinite(raw.temp_c))
            {
                cold_start_temp_c = raw.temp_c;
                has_cold_start_temp = true;
            }

            /* 稳态判定：自动模式下仅在斜坡到达顶温后判定顶温稳态，手动模式下按当前目标判定。 */
            const bool check_top_settle = (auto_stage == IMU_THERMAL_AUTO_MANUAL)
                || (auto_stage == IMU_THERMAL_AUTO_RAMP_UP
                    && ramp_target_c >= (THERMAL_ID_AUTO_HEAT_TARGET_C - 0.05f));
            if (check_top_settle && cur_target_c > 0.0f && raw.temp_valid
                && hs.fault == HEATER_FAULT_NONE && hs.temp_in_tol)
            {
                if (temp_in_tol_streak < THERMAL_ID_SETTLE_STREAK)
                {
                    temp_in_tol_streak++;
                }
                if (!target_settled_announced && temp_in_tol_streak >= THERMAL_ID_SETTLE_STREAK)
                {
                    target_settled_announced = true;
                    settled_tick = now_tick;
                    if (buzzer_ready && !tone_played)
                    {
                        buzzer_play(BUZZER_MELODY_CHIRP_UP_2);
                        tone_played = true;
                    }
                }
            }
            else if (check_top_settle)
            {
                temp_in_tol_streak = 0U;
            }

            /* 全自动平滑往返扫温状态机（加热故障时立刻退出自动模式并恢复默认保护）。 */
            if (auto_stage != IMU_THERMAL_AUTO_MANUAL && auto_stage != IMU_THERMAL_AUTO_DONE)
            {
                if (hs.fault != HEATER_FAULT_NONE)
                {
                    imu_thermal_id_set_cooling_hint(false);
                    imu_thermal_id_ctrl.target_temp_c = -1.0f;
                    auto_written_target_c = -1.0f;
                    auto_stage = IMU_THERMAL_AUTO_MANUAL;
                    imu_thermal_id_set_auto_stage(auto_stage);
                }
                else if (auto_stage == IMU_THERMAL_AUTO_COLD_HOLD)
                {
                    /* 保持 0% PWM 静置 20 s，记录加热前真实冷机起点温度与无热梯度基线。 */
                    auto_written_target_c = 0.0f;
                    imu_thermal_id_ctrl.target_temp_c = 0.0f;
                    if (raw.temp_valid && isfinite(raw.temp_c))
                    {
                        if (!cold_hold_clock_started)
                        {
                            cold_hold_clock_started = true;
                            auto_stage_start_tick = now_tick;
                        }
                        cold_temp_sum += (double)raw.temp_c;
                        cold_temp_cnt++;
                        cold_start_temp_c = (float)(cold_temp_sum / (double)cold_temp_cnt);
                        has_cold_start_temp = true;
                    }
                    if (cold_hold_clock_started
                        && (uint32_t)(now_tick - auto_stage_start_tick) >= THERMAL_ID_COLD_HOLD_MS)
                    {
                        auto_stage = IMU_THERMAL_AUTO_RAMP_UP;
                        imu_thermal_id_set_auto_stage(auto_stage);
                        auto_stage_start_tick = now_tick;
                        const float start_c = (raw.temp_valid && isfinite(raw.temp_c))
                            ? raw.temp_c : cold_start_temp_c;
                        ramp_target_c = clamp_safe_target(start_c);
                        ramp_seeded = true;
                        auto_written_target_c = ramp_target_c;
                        imu_thermal_id_ctrl.target_temp_c = ramp_target_c;
                    }
                }
                else if (auto_stage == IMU_THERMAL_AUTO_RAMP_UP)
                {
                    if (raw.temp_valid && isfinite(raw.temp_c))
                    {
                        if (!ramp_seeded)
                        {
                            ramp_target_c = clamp_safe_target(raw.temp_c);
                            ramp_seeded = true;
                        }
                        else
                        {
                            /* 低温工作区 (<=42°C) 放缓斜率加密采样，42..52°C 适度提速。 */
                            const bool in_low_band = (raw.temp_c <= THERMAL_ID_LOW_BAND_MAX_C);
                            const float rate_up = in_low_band
                                ? THERMAL_ID_RAMP_UP_LOW_C_PER_S : THERMAL_ID_RAMP_UP_HIGH_C_PER_S;
                            const float lead_max = in_low_band
                                ? THERMAL_ID_RAMP_UP_LEAD_LOW_C : THERMAL_ID_RAMP_UP_LEAD_HIGH_C;
                            ramp_target_c = fminf(ramp_target_c + rate_up * dt_s,
                                                  THERMAL_ID_AUTO_HEAT_TARGET_C);
                            ramp_target_c = fminf(ramp_target_c, raw.temp_c + lead_max);
                            ramp_target_c = clamp_safe_target(ramp_target_c);
                        }
                        auto_written_target_c = ramp_target_c;
                        imu_thermal_id_ctrl.target_temp_c = ramp_target_c;
                    }

                    const bool heat_timeout = (uint32_t)(now_tick - auto_stage_start_tick) >= THERMAL_ID_AUTO_HEAT_MAX_MS;
                    if (target_settled_announced || heat_timeout)
                    {
                        auto_stage = IMU_THERMAL_AUTO_SOAK;
                        imu_thermal_id_set_auto_stage(auto_stage);
                        auto_stage_start_tick = now_tick;
                        if (heat_timeout && raw.temp_valid && isfinite(raw.temp_c))
                        {
                            /* 极冷环境触及满载上限时，在当前可达最高温保温 60 s 后转入慢降温。 */
                            ramp_target_c = clamp_safe_target(raw.temp_c);
                            auto_written_target_c = ramp_target_c;
                            imu_thermal_id_ctrl.target_temp_c = ramp_target_c;
                        }
                    }
                }
                else if (auto_stage == IMU_THERMAL_AUTO_SOAK)
                {
                    if ((uint32_t)(now_tick - auto_stage_start_tick) >= THERMAL_ID_HIGH_SOAK_MS)
                    {
                        auto_stage = IMU_THERMAL_AUTO_RAMP_DOWN;
                        imu_thermal_id_set_cooling_hint(true);
                        imu_thermal_id_set_auto_stage(auto_stage);
                        auto_stage_start_tick = now_tick;
                        cooling_active = true;
                        has_cool_start_temp = raw.temp_valid && isfinite(raw.temp_c);
                        cool_start_temp_c = has_cool_start_temp ? raw.temp_c : ramp_target_c;
                        ramp_target_c = clamp_safe_target(cool_start_temp_c);
                        if (has_cold_start_temp)
                        {
                            /* 降温一直回落至加热前冷机初温 +3 °C，保证低温工作区同样有降温回滞对照。 */
                            cool_floor_c = clamp_safe_target(cold_start_temp_c + THERMAL_ID_AUTO_COOL_MARGIN_C);
                            const float min_span_floor = clamp_safe_target(
                                cool_start_temp_c - THERMAL_ID_AUTO_COOL_MIN_DROP_C);
                            if (cool_floor_c > min_span_floor)
                            {
                                cool_floor_c = min_span_floor;
                            }
                        }
                        else
                        {
                            cool_floor_c = fmaxf(THERMAL_ID_AUTO_MIN_TARGET_C,
                                                 cool_start_temp_c - THERMAL_ID_AUTO_COOL_FALLBACK_DROP_C);
                        }
                        auto_written_target_c = ramp_target_c;
                        imu_thermal_id_ctrl.target_temp_c = ramp_target_c;
                        high_soak_announced = true;
                        if (buzzer_ready && !tone_played)
                        {
                            buzzer_play(BUZZER_MELODY_CHIRP_DOWN_2);
                            tone_played = true;
                        }
                    }
                }
                else if (auto_stage == IMU_THERMAL_AUTO_RAMP_DOWN)
                {
                    if (raw.temp_valid && isfinite(raw.temp_c))
                    {
                        if (!has_cool_start_temp)
                        {
                            cool_start_temp_c = raw.temp_c;
                            has_cool_start_temp = true;
                        }
                        const float rate_dn = (raw.temp_c > THERMAL_ID_LOW_BAND_MAX_C)
                            ? THERMAL_ID_RAMP_DOWN_HIGH_C_PER_S : THERMAL_ID_RAMP_DOWN_LOW_C_PER_S;
                        ramp_target_c = fmaxf(ramp_target_c - rate_dn * dt_s, cool_floor_c);
                        ramp_target_c = fmaxf(ramp_target_c, raw.temp_c - THERMAL_ID_RAMP_DOWN_LAG_MAX_C);
                        ramp_target_c = clamp_safe_target(ramp_target_c);
                        auto_written_target_c = ramp_target_c;
                        imu_thermal_id_ctrl.target_temp_c = ramp_target_c;
                    }

                    const float drop_c = (has_cool_start_temp && raw.temp_valid && isfinite(raw.temp_c))
                        ? (cool_start_temp_c - raw.temp_c) : 0.0f;
                    const bool floor_reached = raw.temp_valid && isfinite(raw.temp_c)
                        && (raw.temp_c <= (cool_floor_c + 0.5f))
                        && (drop_c >= THERMAL_ID_AUTO_COOL_MIN_DROP_C);
                    const bool cool_timeout = (uint32_t)(now_tick - auto_stage_start_tick) >= THERMAL_ID_AUTO_COOL_MAX_MS;
                    const bool near_cap = imu_thermal_id_live.progress_pct >= THERMAL_ID_AUTO_FINISH_PCT;
                    if (floor_reached || cool_timeout || near_cap)
                    {
                        imu_thermal_id_set_cooling_hint(false);
                        auto_written_target_c = -1.0f;
                        imu_thermal_id_ctrl.target_temp_c = -1.0f;
                        imu_thermal_id_ctrl.cmd = (uint32_t)IMU_THERMAL_ID_CMD_STOP;
                        auto_stage = IMU_THERMAL_AUTO_DONE;
                        imu_thermal_id_set_auto_stage(auto_stage);
                    }
                }
            }
            else if (auto_stage == IMU_THERMAL_AUTO_MANUAL)
            {
                /* 手动模式下保留高温保温 1 min 与降温回落 15 °C 提示音。 */
                if (buzzer_ready && !tone_played && target_settled_announced && !high_soak_announced
                    && cur_target_c > (TEMP_TARGET_C + 1.0f)
                    && (uint32_t)(now_tick - settled_tick) >= THERMAL_ID_HIGH_SOAK_MS)
                {
                    high_soak_announced = true;
                    buzzer_play(BUZZER_MELODY_ARPEGGIO_UP_3);
                    tone_played = true;
                }
                if (cooling_active && raw.temp_valid && isfinite(raw.temp_c))
                {
                    if (!has_cool_start_temp)
                    {
                        cool_start_temp_c = raw.temp_c;
                        has_cool_start_temp = true;
                    }
                    else if (buzzer_ready && !tone_played && !cool_drop_announced
                             && (cool_start_temp_c - raw.temp_c) >= THERMAL_ID_COOL_DROP_DONE_C)
                    {
                        cool_drop_announced = true;
                        buzzer_play(BUZZER_MELODY_ARPEGGIO_UP_3);
                        tone_played = true;
                    }
                }
            }
        }

        /* CCMRAM 录包进度达到 90%（剩余约 2 min）时发出紧凑双滴预警。 */
        if (buzzer_ready && cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING && !tone_played
            && !near_full_announced && imu_thermal_id_live.progress_pct >= THERMAL_ID_NEAR_FULL_PCT)
        {
            near_full_announced = true;
            buzzer_play(BUZZER_MELODY_DOUBLE_PULSE);
            tone_played = true;
        }

        if (buzzer_ready && cur_state == (uint32_t)IMU_THERMAL_ID_RECORDING && !tone_played)
        {
            const bool heater_fault = (hs.fault != HEATER_FAULT_NONE);
            const bool motion_fault = ((imu_thermal_id_live.flags & IMU_THERMAL_ID_FLAG_ACC_MOTION) != 0U)
                || (imu_thermal_id_live.gyr_std_max > CAL_GYR_SIGMA_MAX);
            if ((heater_fault || motion_fault)
                && (!has_fault_beep
                    || (uint32_t)(now_tick - last_fault_beep_tick) >= THERMAL_ID_FAULT_BEEP_COOLDOWN))
            {
                buzzer_play(BUZZER_MELODY_ALARM_DOWN_2);
                last_fault_beep_tick = now_tick;
                has_fault_beep = true;
            }
        }

        prev_state = cur_state;
        prev_run_id = cur_run_id;
        prev_target_c = cur_target_c;

        if (imu_thermal_id_exit_requested())
        {
            imu_thermal_id_set_cooling_hint(false);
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
