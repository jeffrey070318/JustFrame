/**
 * @file test_buzzer.c
 * @brief 测试蜂鸣器多优先级仲裁、音阶解析、曲谱时间推进与定时自动静音。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "buzzer.h"
#include "mock_bsp.h"

static uint32_t s_now_ms;

static uint32_t test_clock_ms(void)
{
    return s_now_ms;
}

int main(void)
{
    mock_bsp_reset();
    s_now_ms = 100u;

    buzzer_t buz;
    const buzzer_cfg_t cfg = {
        .timer_id = 12u,
        .channel = 2u,
        .clock_ms_fn = test_clock_ms,
    };
    assert(buzzer_init(&buz, &cfg) == BSP_OK);

    const buzzer_alarm_cfg_t high_cfg = {
        .level = BUZZER_LEVEL_HIGH,
        .base_note = BUZZER_NOTE_LA,
        .loudness = 0.5f,
    };
    const buzzer_alarm_cfg_t low_cfg = {
        .level = BUZZER_LEVEL_LOW,
        .base_note = BUZZER_NOTE_DO,
        .loudness = 0.25f,
    };
    buzzer_alarm_t *high = buzzer_register_alarm(&buz, &high_cfg);
    buzzer_alarm_t *low = buzzer_register_alarm(&buz, &low_cfg);
    assert(high != NULL && low != NULL);

    /* 音阶解析合法与非法校验。 */
    assert(buzzer_alarm_set_melody(low, "Do Re Mi"));
    assert(!buzzer_alarm_set_melody(low, "Do Xx Mi"));
    assert(buzzer_alarm_set_melody(low, NULL));

    /* 低优先级开启 -> 输出 Do (523 Hz, 0.25)。 */
    buzzer_alarm_set_active(low, true);
    buzzer_poll(&buz);
    const mock_pwm_state_t *pwm = mock_bsp_pwm_state(buz.pwm);
    assert(fabsf(pwm->freq_hz - 523.0f) < 1.0f);
    assert(fabsf(pwm->duty_ratio - 0.25f) < 1e-4f);

    /* 高优先级抢占 -> 输出 La (880 Hz, 0.50)；关闭高优先级后低优先级自动恢复。 */
    buzzer_alarm_set_active(high, true);
    buzzer_poll(&buz);
    assert(fabsf(pwm->freq_hz - 880.0f) < 1.0f);
    assert(fabsf(pwm->duty_ratio - 0.50f) < 1e-4f);

    buzzer_alarm_set_active(high, false);
    buzzer_poll(&buz);
    assert(fabsf(pwm->freq_hz - 523.0f) < 1.0f);
    assert(fabsf(pwm->duty_ratio - 0.25f) < 1e-4f);

    buzzer_alarm_set_active(low, false);
    buzzer_poll(&buz);
    assert(pwm->duty_ratio == 0.0f);

    /* 内置曲谱定时播放：DJI 开机三连升调（120ms C6 + 30ms REST + 120ms D6...）。 */
    const uint32_t tune_ms = buzzer_tune_duration_ms(BUZZER_TUNE_DJI_BOOT);
    assert(tune_ms == 560u);
    assert(buzzer_alarm_play_tune(high, BUZZER_TUNE_DJI_BOOT, tune_ms));

    buzzer_poll(&buz);
    assert(fabsf(pwm->freq_hz - 1047.0f) < 1.0f);
    assert(fabsf(pwm->duty_ratio - 0.50f) < 1e-4f);

    /* 推进 125 ms 进入静音休止符，占空比应归零。 */
    s_now_ms += 125u;
    buzzer_poll(&buz);
    assert(pwm->duty_ratio == 0.0f);

    /* 推进到第二个音符 D6 (1175 Hz)。 */
    s_now_ms += 30u;
    buzzer_poll(&buz);
    assert(fabsf(pwm->freq_hz - 1175.0f) < 1.0f);
    assert(fabsf(pwm->duty_ratio - 0.50f) < 1e-4f);

    /* 超过定时总时长后自动停止并静音。 */
    s_now_ms += 500u;
    buzzer_poll(&buz);
    assert(!buzzer_alarm_is_active(high));
    assert(pwm->duty_ratio == 0.0f);
    return 0;
}
