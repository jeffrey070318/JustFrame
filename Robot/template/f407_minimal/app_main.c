/**
 * @file app_main.c
 * @brief 大疆 C 板（DJI_C_F407）参考模板节点：验证板载 BMI088/VQF、蜂鸣器、RGB、bxCAN 与 DBUS 链路。
 */

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "bmi088.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include "bsp_usb.h"
#include "buzzer.h"
#include "daemon.h"
#include "dbus.h"
#include "dji_motor.h"
#include "event_bus.h"
#include "math_utils.h"
#include "topic_bus.h"
#include "vqf.h"

typedef struct
{
    uint32_t uptime_ms;
    uint32_t imu_rx_count;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float temp_c;
    uint8_t buzzer_ok;
    uint8_t bmi088_ok;
    uint8_t dbus_online;
    uint8_t usb_ready;
} f407_diag_t;

volatile f407_diag_t g_f407_diag;

static buzzer_t s_buzzer;
static bsp_pwm_dev_t *s_rgb_g;
static bmi088_t s_bmi088;
static vqf_t s_vqf;
static dbus_t s_dbus;
static dji_motor_t s_test_motor;

static uint32_t f407_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void f407_app_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick_cnt = 0u;

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2u)); /* 500 Hz */
        tick_cnt++;

        if (g_f407_diag.bmi088_ok != 0u)
        {
            bmi088_state_t raw = {0};
            if (bmi088_read(&s_bmi088, &raw) == BSP_OK && raw.valid)
            {
                vqf_update(&s_vqf, raw.gyro_rad_s, raw.accel_m_s2);
                vqf_output(&s_vqf);
                g_f407_diag.roll_deg = s_vqf.euler_rad[0] * MATH_RAD_TO_DEG;
                g_f407_diag.pitch_deg = s_vqf.euler_rad[1] * MATH_RAD_TO_DEG;
                g_f407_diag.yaw_deg = s_vqf.euler_rad[2] * MATH_RAD_TO_DEG;
                g_f407_diag.temp_c = raw.temp_c;
                g_f407_diag.imu_rx_count++;
            }
        }

        if ((tick_cnt % 5u) == 0u) /* 100 Hz */
        {
            g_f407_diag.uptime_ms = f407_clock_ms();
            daemon_poll();
            if (g_f407_diag.buzzer_ok != 0u)
                buzzer_poll(&s_buzzer);

            dbus_state_t rc;
            dbus_get_state(&s_dbus, &rc);
            g_f407_diag.dbus_online = rc.online ? 1u : 0u;
            g_f407_diag.usb_ready = bsp_usb_is_ready() ? 1u : 0u;

            if (s_rgb_g != NULL && (tick_cnt % 250u) == 0u)
            {
                const float duty = ((tick_cnt / 250u) & 1u) != 0u ? 0.2f : 0.0f;
                (void)bsp_pwm_set_duty(s_rgb_g, duty);
            }
        }
    }
}

void jf_app_init(void)
{
    memset((void *)&g_f407_diag, 0, sizeof(g_f407_diag));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(f407_clock_ms);
    dji_motor_reset_registry();

    const bsp_usb_cfg_t ucfg = {.rx_cb = NULL, .tx_done_cb = NULL, .ctx = NULL};
    (void)bsp_usb_init(&ucfg);

    /* 板载绿灯 PWM（TIM5_CH2） */
    const bsp_pwm_cfg_t rgb_cfg = {
        .timer_id = BOARD_PWM_RGB_TIMER,
        .channel = BOARD_PWM_RGB_G_CHANNEL,
        .period_s = 0.001f,
        .duty_ratio = 0.0f,
    };
    s_rgb_g = bsp_pwm_open(&rgb_cfg);

    /* 板载蜂鸣器（TIM4_CH3）：开机播一遍 DJI 三连升调后静音 */
    const buzzer_cfg_t bcfg = {
        .timer_id = BOARD_PWM_BUZZER_TIMER,
        .channel = BOARD_PWM_BUZZER_CHANNEL,
        .clock_ms_fn = f407_clock_ms,
    };
    if (buzzer_init(&s_buzzer, &bcfg) == BSP_OK)
    {
        const buzzer_alarm_cfg_t acfg = {
            .level = BUZZER_LEVEL_LOW,
            .base_note = BUZZER_NOTE_DO,
            .loudness = 0.25f,
        };
        buzzer_alarm_t *alarm = buzzer_register_alarm(&s_buzzer, &acfg);
        if (alarm != NULL)
        {
            (void)buzzer_alarm_play_tune(alarm, BUZZER_TUNE_DJI_BOOT,
                                         buzzer_tune_duration_ms(BUZZER_TUNE_DJI_BOOT));
            g_f407_diag.buzzer_ok = 1u;
        }
    }

    /* 板载 BMI088（SPI1）+ VQF */
    const bmi088_cfg_t icfg = {
        .spi_bus = BSP_SPI_1,
        .acc_cs_pin = BOARD_PIN_IMU_ACC_CS,
        .gyro_cs_pin = BOARD_PIN_IMU_GYRO_CS,
    };
    if (bmi088_init(&s_bmi088, &icfg) == BSP_OK && vqf_init(&s_vqf, 0.002f))
        g_f407_diag.bmi088_ok = 1u;

    /* 遥控（USART3 DBUS）与 CAN1 测试电机只读注册（保持失能不出力） */
    const dbus_cfg_t dcfg = {.port = BSP_UART_3, .daemon_timeout_ms = 100u, .daemon_group = 1u};
    (void)dbus_init(&s_dbus, &dcfg);

    const dji_motor_cfg_t mcfg = {
        .bus = BSP_CAN_BUS_1,
        .motor_id = 1u,
        .type = DJI_MOTOR_M3508,
        .gear_ratio = 19.0f,
        .daemon_timeout_ms = 100u,
        .daemon_group = 2u,
    };
    (void)dji_motor_init(&s_test_motor, &mcfg);

    (void)xTaskCreate(f407_app_task, "f407_app", 512u, NULL, tskIDLE_PRIORITY + 2u, NULL);
}
