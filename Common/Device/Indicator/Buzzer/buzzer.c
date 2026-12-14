/**
 * @file buzzer.c
 * @brief 多优先级蜂鸣器报警与内置 Flash 曲谱播放实现。
 */

#include "buzzer.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define BUZZER_DEFAULT_NOTE_MS 150u

/* 十二平均律标准半音频率（Hz，C4~C7，0 为静音休止）。 */
#define NOTE_REST 0u
#define NOTE_A4   440u
#define NOTE_Ab4  415u
#define NOTE_C5   523u
#define NOTE_D5   587u
#define NOTE_Eb5  622u
#define NOTE_E5   659u
#define NOTE_F5   698u
#define NOTE_Gb5  740u
#define NOTE_G5   784u
#define NOTE_Ab5  831u
#define NOTE_A5   880u
#define NOTE_Bb5  932u
#define NOTE_B5   988u
#define NOTE_C6   1047u
#define NOTE_D6   1175u
#define NOTE_Eb6  1245u
#define NOTE_E6   1319u
#define NOTE_G6   1568u
#define NOTE_C7   2093u

typedef struct
{
    const buzzer_note_t *notes;
    uint16_t count;
} buzzer_tune_desc_t;

#define TUNE_DESC(arr) {(arr), (uint16_t)(sizeof(arr) / sizeof((arr)[0]))}

static const buzzer_note_t s_tune_winxp_boot[] = {
    {NOTE_Eb6, 130u}, {NOTE_REST, 20u}, {NOTE_Eb5, 130u}, {NOTE_REST, 20u},
    {NOTE_Bb5, 300u}, {NOTE_REST, 40u}, {NOTE_Ab5, 150u}, {NOTE_REST, 20u},
    {NOTE_Eb6, 150u}, {NOTE_REST, 20u}, {NOTE_Bb5, 340u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_winxp_ready[] = {
    {NOTE_Ab5, 100u}, {NOTE_REST, 20u}, {NOTE_G5, 100u},  {NOTE_REST, 20u},
    {NOTE_Eb5, 100u}, {NOTE_REST, 20u}, {NOTE_Bb5, 130u}, {NOTE_REST, 30u},
    {NOTE_Eb6, 300u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_dji_boot[] = {
    {NOTE_C6, 120u}, {NOTE_REST, 30u}, {NOTE_D6, 120u},
    {NOTE_REST, 30u}, {NOTE_E6, 200u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_dji_ready[] = {
    {NOTE_G5, 140u}, {NOTE_REST, 60u}, {NOTE_G6, 360u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_mario_intro[] = {
    {NOTE_E6, 90u},  {NOTE_REST, 30u},  {NOTE_E6, 90u},  {NOTE_REST, 110u},
    {NOTE_E6, 90u},  {NOTE_REST, 110u}, {NOTE_C6, 90u},  {NOTE_REST, 30u},
    {NOTE_E6, 120u}, {NOTE_REST, 80u},  {NOTE_G6, 220u}, {NOTE_REST, 80u},
    {NOTE_G5, 160u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_mario_coin[] = {
    {NOTE_B5, 80u}, {NOTE_E6, 280u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_mario_1up[] = {
    {NOTE_E5, 100u}, {NOTE_REST, 20u}, {NOTE_G5, 100u}, {NOTE_REST, 20u},
    {NOTE_E6, 100u}, {NOTE_REST, 20u}, {NOTE_C6, 100u}, {NOTE_REST, 20u},
    {NOTE_D6, 100u}, {NOTE_REST, 20u}, {NOTE_G6, 140u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_starwars_imp[] = {
    {NOTE_G5, 220u}, {NOTE_REST, 40u}, {NOTE_G5, 220u},  {NOTE_REST, 40u},
    {NOTE_G5, 220u}, {NOTE_REST, 40u}, {NOTE_Eb5, 160u}, {NOTE_REST, 20u},
    {NOTE_Bb5, 80u}, {NOTE_REST, 20u}, {NOTE_G5, 260u},  {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_zelda_secret[] = {
    {NOTE_G5, 90u},  {NOTE_REST, 10u}, {NOTE_Gb5, 90u}, {NOTE_REST, 10u},
    {NOTE_Eb5, 90u}, {NOTE_REST, 10u}, {NOTE_A4, 90u},  {NOTE_REST, 10u},
    {NOTE_Ab4, 90u}, {NOTE_REST, 10u}, {NOTE_E5, 90u},  {NOTE_REST, 10u},
    {NOTE_Ab5, 90u}, {NOTE_REST, 10u}, {NOTE_C6, 200u}, {NOTE_REST, 60u},
};

static const buzzer_note_t s_tune_mecha_scan[] = {
    {NOTE_C5, 70u}, {NOTE_REST, 10u}, {NOTE_G5, 70u},  {NOTE_REST, 10u},
    {NOTE_C6, 70u}, {NOTE_REST, 10u}, {NOTE_E6, 70u},  {NOTE_REST, 10u},
    {NOTE_G6, 80u}, {NOTE_REST, 20u}, {NOTE_C7, 260u}, {NOTE_REST, 60u},
};

static const buzzer_tune_desc_t s_builtin_tunes[BUZZER_TUNE_COUNT] = {
    [BUZZER_TUNE_WINXP_BOOT]   = TUNE_DESC(s_tune_winxp_boot),
    [BUZZER_TUNE_WINXP_READY]  = TUNE_DESC(s_tune_winxp_ready),
    [BUZZER_TUNE_DJI_BOOT]     = TUNE_DESC(s_tune_dji_boot),
    [BUZZER_TUNE_DJI_READY]    = TUNE_DESC(s_tune_dji_ready),
    [BUZZER_TUNE_MARIO_INTRO]  = TUNE_DESC(s_tune_mario_intro),
    [BUZZER_TUNE_MARIO_COIN]   = TUNE_DESC(s_tune_mario_coin),
    [BUZZER_TUNE_MARIO_1UP]    = TUNE_DESC(s_tune_mario_1up),
    [BUZZER_TUNE_STARWARS_IMP] = TUNE_DESC(s_tune_starwars_imp),
    [BUZZER_TUNE_ZELDA_SECRET] = TUNE_DESC(s_tune_zelda_secret),
    [BUZZER_TUNE_MECHA_SCAN]   = TUNE_DESC(s_tune_mecha_scan),
};

static uint16_t buzzer_scale_freq(buzzer_scale_t scale)
{
    static const uint16_t table[7] = {
        NOTE_C5, NOTE_D5, NOTE_E5, NOTE_F5, NOTE_G5, NOTE_A5, NOTE_B5
    };
    return ((unsigned)scale < 7u) ? table[scale] : 0u;
}

static bool buzzer_note_valid(const buzzer_note_t *note)
{
    return note->duration_ms > 0u &&
           (note->freq_hz == 0u || (note->freq_hz >= 20u && note->freq_hz <= 20000u));
}

static char buzzer_lower_ascii(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

static uint8_t buzzer_parse_note_head(char c)
{
    switch (buzzer_lower_ascii(c))
    {
    case 'd': return 1u;
    case 'r': return 2u;
    case 'm': return 3u;
    case 'f': return 4u;
    case 's': return 5u;
    case 'l': return 6u;
    case 'i': return 7u;
    default:  return 0u;
    }
}

static bool buzzer_is_separator(char c)
{
    return c == ' ' || c == '\t' || c == '-' || c == ',' || c == '.';
}

static uint16_t buzzer_seq_len(const buzzer_alarm_t *a)
{
    return a->score_notes != NULL ? a->score_len : a->melody_len;
}

static uint16_t buzzer_seq_freq(const buzzer_alarm_t *a, uint16_t idx)
{
    return a->score_notes != NULL ? a->score_notes[idx].freq_hz : a->melody[idx];
}

static uint16_t buzzer_seq_duration(const buzzer_alarm_t *a, uint16_t idx)
{
    if (a->score_notes != NULL)
        return a->score_notes[idx].duration_ms;
    return a->durations[idx] != 0u ? a->durations[idx] : a->default_note_ms;
}

bsp_status_t buzzer_init(buzzer_t *dev, const buzzer_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->clock_ms_fn == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    const bsp_pwm_cfg_t pwm_cfg = {
        .timer_id = cfg->timer_id,
        .channel = cfg->channel,
        .period_s = 0.001f,
        .duty_ratio = 0.0f,
    };
    dev->pwm = bsp_pwm_open(&pwm_cfg);
    if (dev->pwm == NULL)
        return BSP_ERR_IO;

    dev->clock_ms_fn = cfg->clock_ms_fn;
    dev->last_freq_hz = 0u;
    dev->last_loudness = -1.0f;
    return BSP_OK;
}

buzzer_alarm_t *buzzer_register_alarm(buzzer_t *dev, const buzzer_alarm_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || (unsigned)cfg->level >= BUZZER_LEVEL_COUNT ||
        !isfinite(cfg->loudness) || cfg->loudness <= 0.0f || cfg->loudness > 1.0f)
        return NULL;

    buzzer_alarm_t *alarm = &dev->alarms[cfg->level];
    memset(alarm, 0, sizeof(*alarm));
    alarm->level = cfg->level;
    alarm->base_note = cfg->base_note;
    alarm->loudness = cfg->loudness;
    alarm->default_note_ms = BUZZER_DEFAULT_NOTE_MS;
    alarm->in_use = true;
    return alarm;
}

void buzzer_alarm_set_active(buzzer_alarm_t *alarm, bool active)
{
    if (alarm == NULL)
        return;

    alarm->active = active;
    alarm->play_duration_ms = 0u;
    alarm->play_start_ms = 0u;
    alarm->play_timed = false;
    if (!active)
    {
        alarm->melody_index = 0u;
        alarm->note_start_ms = 0u;
        alarm->melody_started = false;
    }
}

bool buzzer_alarm_is_active(const buzzer_alarm_t *alarm)
{
    return alarm != NULL && alarm->in_use && alarm->active;
}

bool buzzer_alarm_set_melody(buzzer_alarm_t *alarm, const char *melody)
{
    if (alarm == NULL)
        return false;

    alarm->score_notes = NULL;
    alarm->score_len = 0u;
    alarm->melody_len = 0u;
    alarm->melody_index = 0u;
    alarm->note_start_ms = 0u;
    alarm->melody_started = false;
    memset(alarm->durations, 0, sizeof(alarm->durations));

    if (melody == NULL)
        return true;

    const size_t len = strlen(melody);
    if (len == 0u || len >= BUZZER_MAX_NOTE_LEN)
        return false;

    static const char s_second_char[8] = {'\0', 'o', 'e', 'i', 'a', 'o', 'a', 'i'};
    for (size_t i = 0u; i < len;)
    {
        const uint8_t which = buzzer_parse_note_head(melody[i]);
        if (which == 0u)
        {
            if (!buzzer_is_separator(melody[i]))
                return false;
            ++i;
            continue;
        }
        if (i + 1u >= len || buzzer_lower_ascii(melody[i + 1u]) != s_second_char[which])
            return false;
        if (alarm->melody_len >= BUZZER_MAX_NOTES)
            break;

        alarm->melody[alarm->melody_len++] = buzzer_scale_freq((buzzer_scale_t)(which - 1u));
        i += 2u;
    }
    return alarm->melody_len > 0u;
}

bool buzzer_alarm_set_score(buzzer_alarm_t *alarm, const buzzer_note_t *notes, uint8_t count)
{
    if (alarm == NULL || notes == NULL || count == 0u || count > BUZZER_MAX_NOTES)
        return false;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (!buzzer_note_valid(&notes[i]))
            return false;
    }

    alarm->score_notes = NULL;
    alarm->score_len = 0u;
    alarm->melody_index = 0u;
    alarm->note_start_ms = 0u;
    alarm->melody_started = false;
    for (uint8_t i = 0u; i < count; ++i)
    {
        alarm->melody[i] = notes[i].freq_hz;
        alarm->durations[i] = notes[i].duration_ms;
    }
    alarm->melody_len = count;
    return true;
}

bool buzzer_alarm_set_tune(buzzer_alarm_t *alarm, buzzer_tune_t tune)
{
    if (alarm == NULL || (unsigned)tune >= BUZZER_TUNE_COUNT)
        return false;

    const buzzer_tune_desc_t *desc = &s_builtin_tunes[tune];
    if (desc->notes == NULL || desc->count == 0u)
        return false;

    for (uint16_t i = 0u; i < desc->count; ++i)
    {
        if (!buzzer_note_valid(&desc->notes[i]))
            return false;
    }

    alarm->melody_len = 0u;
    alarm->melody_index = 0u;
    alarm->note_start_ms = 0u;
    alarm->melody_started = false;
    alarm->score_notes = desc->notes;
    alarm->score_len = desc->count;
    return true;
}

bool buzzer_alarm_play_tune(buzzer_alarm_t *alarm, buzzer_tune_t tune, uint32_t duration_ms)
{
    if (!buzzer_alarm_set_tune(alarm, tune))
        return false;

    alarm->active = true;
    alarm->play_duration_ms = duration_ms;
    alarm->play_start_ms = 0u;
    alarm->play_timed = false;
    return true;
}

uint32_t buzzer_tune_duration_ms(buzzer_tune_t tune)
{
    if ((unsigned)tune >= BUZZER_TUNE_COUNT)
        return 0u;

    const buzzer_tune_desc_t *desc = &s_builtin_tunes[tune];
    uint32_t total = 0u;
    for (uint16_t i = 0u; i < desc->count; ++i)
        total += desc->notes[i].duration_ms;
    return total;
}

void buzzer_poll(buzzer_t *dev)
{
    if (dev == NULL || dev->pwm == NULL || dev->clock_ms_fn == NULL)
        return;

    const uint32_t now = dev->clock_ms_fn();
    buzzer_alarm_t *active = NULL;

    for (size_t i = 0u; i < BUZZER_LEVEL_COUNT; ++i)
    {
        buzzer_alarm_t *a = &dev->alarms[i];
        if (!a->in_use || !a->active)
            continue;

        if (a->play_duration_ms > 0u)
        {
            if (!a->play_timed)
            {
                a->play_start_ms = now;
                a->play_timed = true;
            }
            else if ((uint32_t)(now - a->play_start_ms) >= a->play_duration_ms)
            {
                buzzer_alarm_set_active(a, false);
                continue;
            }
        }

        if (active == NULL)
            active = a;
    }

    if (active == NULL)
    {
        if (dev->last_loudness != 0.0f)
        {
            (void)bsp_pwm_set_duty(dev->pwm, 0.0f);
            dev->last_loudness = 0.0f;
        }
        return;
    }

    uint16_t freq = buzzer_scale_freq(active->base_note);
    const uint16_t seq_len = buzzer_seq_len(active);
    if (seq_len > 0u)
    {
        if (!active->melody_started)
        {
            active->note_start_ms = now;
            active->melody_started = true;
        }
        else
        {
            const uint32_t held = (uint32_t)(now - active->note_start_ms);
            const uint16_t cur_ms = buzzer_seq_duration(active, active->melody_index);
            if (cur_ms > 0u && held >= cur_ms)
            {
                uint32_t rem = held;
                uint16_t steps = 0u;
                while (steps + 1u < seq_len)
                {
                    const uint16_t step_ms = buzzer_seq_duration(active, active->melody_index);
                    if (step_ms == 0u || rem < step_ms)
                        break;
                    rem -= step_ms;
                    active->melody_index = (uint16_t)((active->melody_index + 1u) % seq_len);
                    ++steps;
                }
                if (steps == 0u)
                {
                    active->melody_index = (uint16_t)((active->melody_index + 1u) % seq_len);
                    rem = 0u;
                }
                const uint16_t landed_ms = buzzer_seq_duration(active, active->melody_index);
                active->note_start_ms =
                    (landed_ms > 0u && rem < landed_ms) ? (now - rem) : now;
            }
        }
        freq = buzzer_seq_freq(active, active->melody_index);
    }

    if (freq == 0u)
    {
        if (dev->last_loudness != 0.0f)
        {
            (void)bsp_pwm_set_duty(dev->pwm, 0.0f);
            dev->last_loudness = 0.0f;
        }
        return;
    }

    if (freq != dev->last_freq_hz)
    {
        (void)bsp_pwm_set_freq_hz(dev->pwm, (float)freq);
        dev->last_freq_hz = freq;
        dev->last_loudness = -1.0f;
    }
    if (active->loudness != dev->last_loudness)
    {
        (void)bsp_pwm_set_duty(dev->pwm, active->loudness);
        dev->last_loudness = active->loudness;
    }
}
