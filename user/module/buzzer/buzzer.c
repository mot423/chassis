#include "buzzer.h"

#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"
#include "tim.h"

/* TIM4 经 84 MHz / 84 分频后计数基频为 1 MHz；软件定时器步进 10 ms，静默时停止。 */
#define BUZZER_TIM_CLK_HZ 1000000U
#define BUZZER_TICK_MS    10U

#define BUZZER_ARRAY_LEN(arr) ((uint16_t)(sizeof(arr) / sizeof((arr)[0])))

/* 内置预设曲调表（主响度对齐 C 板无源蜂鸣器 4000 Hz 额定谐振峰）。 */
static const buzzer_note_t notes_beep_single[] = {
    {BUZZER_NOTE_PEAK, 140U, 0U},
};

static const buzzer_note_t notes_double_pulse[] = {
    {BUZZER_NOTE_PEAK, 110U, 70U},
    {BUZZER_NOTE_PEAK, 130U, 0U},
};

static const buzzer_note_t notes_chirp_up_2[] = {
    {BUZZER_NOTE_A7,   110U, 60U},
    {BUZZER_NOTE_PEAK, 150U, 0U},
};

static const buzzer_note_t notes_chirp_down_2[] = {
    {BUZZER_NOTE_PEAK, 110U, 60U},
    {BUZZER_NOTE_A7,   160U, 0U},
};

static const buzzer_note_t notes_arpeggio_up_3[] = {
    {BUZZER_NOTE_G7,   110U, 50U},
    {BUZZER_NOTE_A7,   110U, 50U},
    {BUZZER_NOTE_PEAK, 180U, 0U},
};

static const buzzer_note_t notes_fanfare_up_4[] = {
    {BUZZER_NOTE_E7,   90U, 40U},
    {BUZZER_NOTE_G7,   90U, 40U},
    {BUZZER_NOTE_A7,   110U, 50U},
    {BUZZER_NOTE_PEAK, 200U, 0U},
};

static const buzzer_note_t notes_alarm_long[] = {
    {BUZZER_NOTE_PEAK, 750U, 0U},
};

static const buzzer_note_t notes_alarm_down_2[] = {
    {BUZZER_NOTE_PEAK, 180U, 70U},
    {BUZZER_NOTE_G7,   420U, 0U},
};

static const buzzer_melody_t preset_melodies[BUZZER_MELODY_COUNT] = {
    [BUZZER_MELODY_BEEP_SINGLE]   = {notes_beep_single,   BUZZER_ARRAY_LEN(notes_beep_single)},
    [BUZZER_MELODY_DOUBLE_PULSE]  = {notes_double_pulse,  BUZZER_ARRAY_LEN(notes_double_pulse)},
    [BUZZER_MELODY_CHIRP_UP_2]    = {notes_chirp_up_2,    BUZZER_ARRAY_LEN(notes_chirp_up_2)},
    [BUZZER_MELODY_CHIRP_DOWN_2]  = {notes_chirp_down_2,  BUZZER_ARRAY_LEN(notes_chirp_down_2)},
    [BUZZER_MELODY_ARPEGGIO_UP_3] = {notes_arpeggio_up_3, BUZZER_ARRAY_LEN(notes_arpeggio_up_3)},
    [BUZZER_MELODY_FANFARE_UP_4]  = {notes_fanfare_up_4,  BUZZER_ARRAY_LEN(notes_fanfare_up_4)},
    [BUZZER_MELODY_ALARM_LONG]    = {notes_alarm_long,    BUZZER_ARRAY_LEN(notes_alarm_long)},
    [BUZZER_MELODY_ALARM_DOWN_2]  = {notes_alarm_down_2,  BUZZER_ARRAY_LEN(notes_alarm_down_2)},
};

typedef struct
{
    const buzzer_note_t *notes;
    uint16_t count;
    uint16_t index;
    uint16_t phase_ticks;
    bool in_gap;
} buzzer_player_t;

static osTimerId_t buzzer_timer;
static buzzer_player_t player;

static void buzzer_timer_callback(void *argument);

static uint16_t ms_to_ticks(uint16_t ms)
{
    if (ms == 0U)
    {
        return 0U;
    }
    const uint32_t ticks = ((uint32_t)ms + BUZZER_TICK_MS - 1U) / BUZZER_TICK_MS;
    return (ticks > 65535U) ? 65535U : (uint16_t)ticks;
}

static void buzzer_apply_freq(uint32_t freq_hz)
{
    if (freq_hz == 0U)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
        return;
    }

    uint32_t period = (BUZZER_TIM_CLK_HZ + (freq_hz / 2U)) / freq_hz;
    if (period < 2U)
    {
        period = 2U;
    }
    else if (period > 65535U)
    {
        period = 65535U;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim4, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, period / 2U);
    htim4.Instance->EGR = TIM_EGR_UG;
}

static void player_clear_locked(void)
{
    player.notes = NULL;
    player.count = 0U;
    player.index = 0U;
    player.phase_ticks = 0U;
    player.in_gap = false;
    buzzer_apply_freq(BUZZER_NOTE_REST);
}

/* 从 player.index 起装载下一个非零时长阶段；若序列已播完则静音并返回 false。 */
static bool player_load_current_locked(void)
{
    while (player.notes != NULL && player.index < player.count)
    {
        const buzzer_note_t note = player.notes[player.index];
        const uint16_t on_ticks = ms_to_ticks(note.on_ms);
        const uint16_t gap_ticks = ms_to_ticks(note.gap_ms);

        if (!player.in_gap && on_ticks > 0U)
        {
            player.phase_ticks = on_ticks;
            buzzer_apply_freq(note.freq_hz);
            return true;
        }
        if (gap_ticks > 0U)
        {
            player.in_gap = true;
            player.phase_ticks = gap_ticks;
            buzzer_apply_freq(BUZZER_NOTE_REST);
            return true;
        }
        player.index++;
        player.in_gap = false;
    }

    player_clear_locked();
    return false;
}

bool buzzer_init(void)
{
    if (buzzer_timer != NULL)
    {
        return true;
    }
    htim4.Instance->CR1 |= TIM_CR1_ARPE;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    if (HAL_TIM_Base_Start(&htim4) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
    {
        (void)HAL_TIM_Base_Stop(&htim4);
        return false;
    }
    player_clear_locked();
    buzzer_timer = osTimerNew(buzzer_timer_callback, osTimerPeriodic, NULL, NULL);
    if (buzzer_timer == NULL)
    {
        (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
        (void)HAL_TIM_Base_Stop(&htim4);
        return false;
    }
    return true;
}

void buzzer_stop(void)
{
    if (buzzer_timer == NULL)
    {
        return;
    }
    (void)osTimerStop(buzzer_timer);
    const int32_t previous_lock = osKernelLock();
    if (previous_lock >= 0)
    {
        player_clear_locked();
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
    }
    else
    {
        buzzer_apply_freq(BUZZER_NOTE_REST);
    }
}

void buzzer_play_melody(const buzzer_melody_t *melody)
{
    if (buzzer_timer == NULL || melody == NULL || melody->notes == NULL || melody->count == 0U)
    {
        return;
    }

    (void)osTimerStop(buzzer_timer);
    bool active = false;
    const int32_t previous_lock = osKernelLock();
    if (previous_lock >= 0)
    {
        player.notes = melody->notes;
        player.count = melody->count;
        player.index = 0U;
        player.phase_ticks = 0U;
        player.in_gap = false;
        active = player_load_current_locked();
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
    }
    else
    {
        return;
    }

    if (active && osTimerStart(buzzer_timer, BUZZER_TICK_MS) != osOK)
    {
        const int32_t err_lock = osKernelLock();
        if (err_lock >= 0)
        {
            player_clear_locked();
            if (err_lock == 0)
            {
                (void)osKernelRestoreLock(err_lock);
            }
        }
        else
        {
            buzzer_apply_freq(BUZZER_NOTE_REST);
        }
    }
}

void buzzer_play(buzzer_melody_id_t melody_id)
{
    const uint32_t idx = (uint32_t)melody_id;
    if (idx >= (uint32_t)BUZZER_MELODY_COUNT)
    {
        return;
    }
    buzzer_play_melody(&preset_melodies[idx]);
}

static void buzzer_timer_callback(void *argument)
{
    (void)argument;
    bool finished = false;

    const int32_t previous_lock = osKernelLock();
    if (previous_lock >= 0)
    {
        if (player.notes == NULL || player.index >= player.count)
        {
            player_clear_locked();
            finished = true;
        }
        else if (player.phase_ticks > 1U)
        {
            player.phase_ticks--;
        }
        else
        {
            if (!player.in_gap)
            {
                const uint16_t gap_ticks = ms_to_ticks(player.notes[player.index].gap_ms);
                if (gap_ticks > 0U)
                {
                    player.in_gap = true;
                    player.phase_ticks = gap_ticks;
                    buzzer_apply_freq(BUZZER_NOTE_REST);
                }
                else
                {
                    player.index++;
                    player.in_gap = false;
                    finished = !player_load_current_locked();
                }
            }
            else
            {
                player.index++;
                player.in_gap = false;
                finished = !player_load_current_locked();
            }
        }
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
    }

    if (finished)
    {
        (void)osTimerStop(buzzer_timer);
    }
}
