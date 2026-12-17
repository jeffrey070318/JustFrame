/**
 * @file app_main.c
 * @brief STM32F103C8T6 最小参考节点，验证 LED、Key、Grayscale 与 Stepper28BYJ48 全链路接入。
 */

#include <stddef.h>
#include "cmsis_os.h"

#include "board_cfg.h"
#include "bsp_adc.h"
#include "bsp_dwt.h"
#include "bsp_tim.h"
#include "grayscale.h"
#include "key.h"
#include "led.h"
#include "stepper_28byj48.h"

static led_t s_led;
static key_t s_key;
static grayscale_t s_gray;
static stepper_28byj48_t s_motor;

static uint32_t f103_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void f103_motor_tim_cb(void *ctx)
{
    (void)ctx;
    stepper_28byj48_tick(&s_motor);
}

static void f103_app_task(void const *argument)
{
    (void)argument;
    uint32_t prev_wake = osKernelSysTick();
    uint8_t blink = 1u;

    for (;;)
    {
        osDelayUntil(&prev_wake, 10u);
        const uint32_t now_ms = f103_clock_ms();

        if (key_scan(&s_key, now_ms) == KEY_EVENT_CLICK)
        {
            blink = (uint8_t)((blink % 3u) + 1u);
            (void)led_set_blink(&s_led, blink, now_ms);
        }
        (void)grayscale_read(&s_gray);
        led_update(&s_led, now_ms);
    }
}

void jf_app_init(void)
{
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    (void)bsp_adc_calibrate(BSP_ADC_1);

    const led_cfg_t lcfg = {.pin = BOARD_PIN_LED, .active_high = false};
    (void)led_init(&s_led, &lcfg);
    (void)led_set_blink(&s_led, 1u, 0u);

    const key_cfg_t kcfg = {.pin = BSP_PIN(A, 0), .active_high = false, .debounce_ms = 20u};
    (void)key_init(&s_key, &kcfg);

    const grayscale_cfg_t gcfg = {
        .adc = {.unit = BSP_ADC_1, .channel = 2u, .dummy_reads = 1u, .average_samples = 2u},
        .threshold = 2000u,
        .hysteresis = 100u,
        .black_high = true,
    };
    (void)grayscale_init(&s_gray, &gcfg);

    const stepper_28byj48_cfg_t mcfg = {
        .coil_pins = {BSP_PIN(B, 12), BSP_PIN(B, 13), BSP_PIN(B, 14), BSP_PIN(B, 15)},
        .tick_hz = 10000u,
        .max_step_hz = 1400u,
        .accel_hz_per_s = 2000u,
        .cmd_timeout_ms = 100u,
        .reverse = false,
        .full_step = false,
    };
    if (stepper_28byj48_init(&s_motor, &mcfg) == BSP_OK)
        (void)bsp_tim_start_it(2u, 10000u, f103_motor_tim_cb, NULL);

    osThreadDef(f103_app, f103_app_task, osPriorityNormal, 0, 192);
    (void)osThreadCreate(osThread(f103_app), NULL);
}
