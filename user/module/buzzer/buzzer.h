#ifndef SENTRY_CHASSIS_BUZZER_H
#define SENTRY_CHASSIS_BUZZER_H

#include <stdbool.h>
#include <stdint.h>

/* 独立蜂鸣器音频模块（TIM4_CH3 PWM，1 MHz 计数基频 + RTOS 10 ms 周期定时器步进）。
 * 仅提供声学/曲调抽象与自定义音符序列播放，不耦合任何上层业务状态语义。 */

/* 标准十二平均律与 4000 Hz 谐振主峰音高常量（Hz）：RoboMaster C 板贴片蜂鸣器额定最响谐振点为 4000 Hz。 */
#define BUZZER_NOTE_REST 0U
#define BUZZER_NOTE_G6   1568U
#define BUZZER_NOTE_A6   1760U
#define BUZZER_NOTE_B6   1976U
#define BUZZER_NOTE_C7   2093U
#define BUZZER_NOTE_D7   2349U
#define BUZZER_NOTE_E7   2637U
#define BUZZER_NOTE_F7   2794U
#define BUZZER_NOTE_G7   3136U
#define BUZZER_NOTE_A7   3520U
#define BUZZER_NOTE_B7   3951U
#define BUZZER_NOTE_PEAK 4000U
#define BUZZER_NOTE_C8   4186U

/* 单个音符描述符：频率 + 发声时长 + 音后静音间隔（ms，内部按 10 ms 对齐）。 */
typedef struct
{
    uint16_t freq_hz; /* 0 表示静音休止 */
    uint16_t on_ms;   /* 发声时长，ms */
    uint16_t gap_ms;  /* 发声后的静音间隔，ms */
} buzzer_note_t;

/* 完整曲调描述符：notes 必须具有静态存储期，在播放完成或 buzzer_stop() 前保持有效。 */
typedef struct
{
    const buzzer_note_t *notes;
    uint16_t count;
} buzzer_melody_t;

/* 内置纯音频预设曲调（按声调、间隔与次数划分，主响度对齐 4000 Hz 额定谐振峰，不含业务含义）。 */
typedef enum
{
    BUZZER_MELODY_BEEP_SINGLE = 0, /* 单声最响短鸣（4000 Hz, 140 ms） */
    BUZZER_MELODY_DOUBLE_PULSE,    /* 响亮紧凑双滴（4000 Hz × 2） */
    BUZZER_MELODY_CHIRP_UP_2,      /* 双音明快上行（A7 → 4000 Hz） */
    BUZZER_MELODY_CHIRP_DOWN_2,    /* 双音清晰下行（4000 Hz → A7） */
    BUZZER_MELODY_ARPEGGIO_UP_3,   /* 三音清脆上行（G7 → A7 → 4000 Hz） */
    BUZZER_MELODY_FANFARE_UP_4,    /* 四音欢快琶音（E7 → G7 → A7 → 4000 Hz） */
    BUZZER_MELODY_ALARM_LONG,      /* 最响长鸣（4000 Hz, 750 ms） */
    BUZZER_MELODY_ALARM_DOWN_2,    /* 醒目下行双警报（4000 Hz → G7） */
    BUZZER_MELODY_COUNT
} buzzer_melody_id_t;

bool buzzer_init(void);
/* 以下接口仅在 buzzer_init 成功后生效；未初始化时安全空操作。 */
void buzzer_play(buzzer_melody_id_t melody_id);
void buzzer_play_melody(const buzzer_melody_t *melody);
void buzzer_stop(void);

#endif
