/**
 * @file buzzer.h
 * @brief 多优先级蜂鸣器报警与乐曲播放驱动，基于 bsp_pwm 与注入毫秒时钟实现，零 HAL 依赖。
 */

#ifndef BUZZER_H
#define BUZZER_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_pwm.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUZZER_LEVEL_COUNT   5u
#define BUZZER_MAX_NOTE_LEN  32u
#define BUZZER_MAX_NOTES     32u

typedef uint32_t (*buzzer_clock_ms_fn_t)(void);

typedef enum
{
    BUZZER_LEVEL_HIGH = 0,
    BUZZER_LEVEL_ABOVE_MEDIUM,
    BUZZER_LEVEL_MEDIUM,
    BUZZER_LEVEL_BELOW_MEDIUM,
    BUZZER_LEVEL_LOW
} buzzer_level_t;

typedef enum
{
    BUZZER_NOTE_DO = 0,
    BUZZER_NOTE_RE,
    BUZZER_NOTE_MI,
    BUZZER_NOTE_FA,
    BUZZER_NOTE_SO,
    BUZZER_NOTE_LA,
    BUZZER_NOTE_SI
} buzzer_scale_t;

typedef struct
{
    uint16_t freq_hz;
    uint16_t duration_ms;
} buzzer_note_t;

typedef enum
{
    BUZZER_TUNE_WINXP_BOOT = 0,
    BUZZER_TUNE_WINXP_READY,
    BUZZER_TUNE_DJI_BOOT,
    BUZZER_TUNE_DJI_READY,
    BUZZER_TUNE_MARIO_INTRO,
    BUZZER_TUNE_MARIO_COIN,
    BUZZER_TUNE_MARIO_1UP,
    BUZZER_TUNE_STARWARS_IMP,
    BUZZER_TUNE_ZELDA_SECRET,
    BUZZER_TUNE_MECHA_SCAN,
    BUZZER_TUNE_COUNT
} buzzer_tune_t;

typedef struct
{
    uint8_t timer_id;
    uint8_t channel;
    buzzer_clock_ms_fn_t clock_ms_fn;
} buzzer_cfg_t;

typedef struct
{
    buzzer_level_t level;
    buzzer_scale_t base_note;
    float loudness;
} buzzer_alarm_cfg_t;

typedef struct
{
    buzzer_level_t level;
    buzzer_scale_t base_note;
    float loudness;
    bool active;
    bool in_use;
    bool melody_started;
    bool play_timed;
    uint16_t melody[BUZZER_MAX_NOTES];
    uint16_t durations[BUZZER_MAX_NOTES];
    const buzzer_note_t *score_notes;
    uint16_t score_len;
    uint8_t melody_len;
    uint16_t melody_index;
    uint16_t default_note_ms;
    uint32_t note_start_ms;
    uint32_t play_duration_ms;
    uint32_t play_start_ms;
} buzzer_alarm_t;

/* 蜂鸣器设备上下文（由调用方持有，也可作为单车全局静态实例）。 */
typedef struct
{
    bsp_pwm_dev_t *pwm;
    buzzer_clock_ms_fn_t clock_ms_fn;
    buzzer_alarm_t alarms[BUZZER_LEVEL_COUNT];
    uint16_t last_freq_hz;
    float last_loudness;
} buzzer_t;

/* 打开 PWM 通道并初始化蜂鸣器设备。 */
bsp_status_t buzzer_init(buzzer_t *dev, const buzzer_cfg_t *cfg);

/* 周期调度入口（如 10 ms 任务）：按优先级仲裁并刷新 PWM 频率与占空比。 */
void buzzer_poll(buzzer_t *dev);

/* 登记一路报警通道；同优先级重复登记覆盖旧配置，参数非法返回 NULL。 */
buzzer_alarm_t *buzzer_register_alarm(buzzer_t *dev, const buzzer_alarm_cfg_t *cfg);

/* 启停指定报警通道。 */
void buzzer_alarm_set_active(buzzer_alarm_t *alarm, bool active);
bool buzzer_alarm_is_active(const buzzer_alarm_t *alarm);

/* 设置音阶字符串（如 "DoReMi" 或 "Do Re Mi"），传 NULL 恢复持续单音。 */
bool buzzer_alarm_set_melody(buzzer_alarm_t *alarm, const char *melody);

/* 设置自定义曲谱（freq_hz=0 表示休止符）。 */
bool buzzer_alarm_set_score(buzzer_alarm_t *alarm, const buzzer_note_t *notes, uint8_t count);

/* 装填或立即限时播放内置常驻 Flash 曲谱；duration_ms 为 0 表示循环播放直至手动关闭。 */
bool buzzer_alarm_set_tune(buzzer_alarm_t *alarm, buzzer_tune_t tune);
bool buzzer_alarm_play_tune(buzzer_alarm_t *alarm, buzzer_tune_t tune, uint32_t duration_ms);

/* 查询内置曲目单遍播放总时长（单位 ms）。 */
uint32_t buzzer_tune_duration_ms(buzzer_tune_t tune);


#ifdef __cplusplus
}
#endif

#endif
