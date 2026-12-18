/**
 * @file app_main.c
 * @brief 大疆 A 板（DJI_A_F427）参考模板节点：验证 bxCAN、UART(DMA/IT)、PWM、GPIO 与 Common 底座。
 */

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include "daemon.h"
#include "dbus.h"
#include "dji_motor.h"
#include "event_bus.h"
#include "led.h"
#include "referee.h"
#include "topic_bus.h"

typedef struct
{
    uint32_t uptime_ms;
    uint8_t dbus_online;
    uint8_t referee_online;
    uint8_t motor_online;
} f427_diag_t;

volatile f427_diag_t g_f427_diag;

static led_t s_led;
static bsp_pwm_dev_t *s_pwm_ch2;
static dbus_t s_dbus;
static referee_t s_referee;
static dji_motor_t s_motor;

static uint32_t f427_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void f427_app_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u)); /* 100 Hz */

        const uint32_t now_ms = f427_clock_ms();
        g_f427_diag.uptime_ms = now_ms;

        daemon_poll();
        led_update(&s_led, now_ms);

        dbus_state_t rc;
        dbus_get_state(&s_dbus, &rc);
        g_f427_diag.dbus_online = rc.online ? 1u : 0u;

        referee_state_t ref;
        referee_get_state(&s_referee, &ref);
        g_f427_diag.referee_online = ref.online ? 1u : 0u;

        dji_motor_state_t mst;
        dji_motor_get_state(&s_motor, &mst);
        g_f427_diag.motor_online = mst.online ? 1u : 0u;
    }
}

void jf_app_init(void)
{
    memset((void *)&g_f427_diag, 0, sizeof(g_f427_diag));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(f427_clock_ms);
    dji_motor_reset_registry();

    const led_cfg_t lcfg = {.pin = BOARD_PIN_OUT_PI0, .active_high = false};
    if (led_init(&s_led, &lcfg) == BSP_OK)
        (void)led_set_blink(&s_led, 1u, 0u);

    const bsp_pwm_cfg_t pcfg = {
        .timer_id = BOARD_PWM_TIMER,
        .channel = 2u,
        .period_s = 0.02f,
        .duty_ratio = 0.05f,
    };
    s_pwm_ch2 = bsp_pwm_open(&pcfg);
    (void)s_pwm_ch2;

    /* DBUS (USART1 RX DMA)、裁判系统 (UART7 RX+TX DMA)、CAN1 测试电机只读注册 */
    const dbus_cfg_t dcfg = {.port = BSP_UART_1, .daemon_timeout_ms = 100u, .daemon_group = 1u};
    (void)dbus_init(&s_dbus, &dcfg);

    const referee_cfg_t rcfg = {.port = BSP_UART_7, .daemon_timeout_ms = 200u, .daemon_group = 2u};
    (void)referee_init(&s_referee, &rcfg);

    const dji_motor_cfg_t mcfg = {
        .bus = BSP_CAN_BUS_1,
        .motor_id = 1u,
        .type = DJI_MOTOR_M3508,
        .gear_ratio = 19.0f,
        .daemon_timeout_ms = 100u,
        .daemon_group = 3u,
    };
    (void)dji_motor_init(&s_motor, &mcfg);

    (void)xTaskCreate(f427_app_task, "f427_app", 512u, NULL, tskIDLE_PRIORITY + 2u, NULL);
}
