/**
 * @file test_f103_devices.c
 * @brief 测试 LED、Key、Grayscale 与 Stepper28BYJ48 通用设备驱动。
 */

#include <assert.h>
#include <stdint.h>
#include "grayscale.h"
#include "key.h"
#include "led.h"
#include "mock_bsp.h"
#include "stepper_28byj48.h"

static void test_led_blink(void)
{
    mock_bsp_reset();
    led_t led;
    const led_cfg_t cfg = {.pin = BSP_PIN(C, 13), .active_high = false}; /* 低电平点亮 */
    assert(led_init(&led, &cfg) == BSP_OK);
    assert(mock_bsp_gpio_get_level(BSP_PIN(C, 13)) == true); /* 初始熄灭 -> 高电平 */

    assert(led_set_blink(&led, 2u, 100u));
    led_update(&led, 110u); /* 第 1 次亮（0..60ms） */
    assert(mock_bsp_gpio_get_level(BSP_PIN(C, 13)) == false);
    led_update(&led, 170u); /* 第 1 次灭（60..120ms） */
    assert(mock_bsp_gpio_get_level(BSP_PIN(C, 13)) == true);
    led_update(&led, 230u); /* 第 2 次亮（120..180ms） */
    assert(mock_bsp_gpio_get_level(BSP_PIN(C, 13)) == false);
    led_update(&led, 400u); /* 组末停顿熄灭 */
    assert(mock_bsp_gpio_get_level(BSP_PIN(C, 13)) == true);
}

static void test_key_debounce_click(void)
{
    mock_bsp_reset();
    const bsp_gpio_pin_t pin = BSP_PIN(A, 0);
    mock_bsp_gpio_set_level(pin, true); /* 上拉未按下 */

    key_t key;
    const key_cfg_t cfg = {.pin = pin, .active_high = false, .debounce_ms = 20u};
    assert(key_init(&key, &cfg) == BSP_OK);
    assert(!key_is_pressed(&key));

    /* 短抖动 10 ms 不应触发 */
    mock_bsp_gpio_set_level(pin, false);
    assert(key_scan(&key, 100u) == KEY_EVENT_NONE);
    mock_bsp_gpio_set_level(pin, true);
    assert(key_scan(&key, 110u) == KEY_EVENT_NONE);
    assert(!key_is_pressed(&key));

    /* 稳定按下 25 ms -> 进入按压态，松开稳定 25 ms -> 触发一次单击 */
    mock_bsp_gpio_set_level(pin, false);
    assert(key_scan(&key, 200u) == KEY_EVENT_NONE);
    assert(key_scan(&key, 225u) == KEY_EVENT_NONE);
    assert(key_is_pressed(&key));

    mock_bsp_gpio_set_level(pin, true);
    assert(key_scan(&key, 300u) == KEY_EVENT_NONE);
    assert(key_scan(&key, 325u) == KEY_EVENT_CLICK);
    assert(!key_is_pressed(&key));
    assert(key_scan(&key, 350u) == KEY_EVENT_NONE);
}

static void test_grayscale_hysteresis_and_calibrate(void)
{
    mock_bsp_reset();
    grayscale_t gray;
    const grayscale_cfg_t cfg = {
        .adc = {.unit = BSP_ADC_1, .channel = 2u, .dummy_reads = 1u, .average_samples = 2u},
        .threshold = 2000u,
        .hysteresis = 100u,
        .black_high = true,
    };
    assert(grayscale_init(&gray, &cfg) == BSP_OK);

    /* 校准白底 1000、黑线 3000 -> 阈值 2000，black_high=true */
    assert(!grayscale_calibrate(&gray, 1000u, 1050u)); /* 跨度不足拒绝 */
    assert(grayscale_calibrate(&gray, 1000u, 3000u));
    assert(gray.threshold == 2000u && gray.black_high);

    mock_bsp_adc_set_value(BSP_ADC_1, 2u, 2500u);
    assert(grayscale_read(&gray));
    assert(gray.is_black && gray.blackness == 750u);

    /* 落入迟滞带 [1900, 2100] 保持原黑色判定 */
    mock_bsp_adc_set_value(BSP_ADC_1, 2u, 1950u);
    assert(grayscale_read(&gray));
    assert(gray.is_black);

    /* 低于 1900 切回白色 */
    mock_bsp_adc_set_value(BSP_ADC_1, 2u, 1500u);
    assert(grayscale_read(&gray));
    assert(!gray.is_black && gray.blackness == 250u);
}

static void test_stepper_motion_and_timeout(void)
{
    mock_bsp_reset();
    stepper_28byj48_t m;
    const stepper_28byj48_cfg_t cfg = {
        .coil_pins = {BSP_PIN(B, 0), BSP_PIN(B, 1), BSP_PIN(B, 10), BSP_PIN(B, 11)},
        .tick_hz = 10000u,
        .max_step_hz = 1400u,
        .accel_hz_per_s = 0u,
        .cmd_timeout_ms = 50u,
        .reverse = false,
        .full_step = false,
    };
    assert(stepper_28byj48_init(&m, &cfg) == BSP_OK);

    /* 1000 半步/秒 运行 100 tick (10 ms) -> 精确走 10 步。 */
    stepper_28byj48_set_speed(&m, 1000);
    for (uint32_t i = 0u; i < 100u; ++i)
        stepper_28byj48_tick(&m);
    assert(stepper_28byj48_get_steps(&m) == 10);

    /* 继续不喂指令超过 50 ms (500 tick) -> 自动超时停机并断电全部 4 相线圈。 */
    for (uint32_t i = 0u; i < 500u; ++i)
        stepper_28byj48_tick(&m);
    assert(m.speed == 0 && m.target_speed == 0);
    for (uint8_t i = 0u; i < 4u; ++i)
        assert(!mock_bsp_gpio_get_level(cfg.coil_pins[i]));
}

int main(void)
{
    test_led_blink();
    test_key_debounce_click();
    test_grayscale_hysteresis_and_calibrate();
    test_stepper_motion_and_timeout();
    return 0;
}
