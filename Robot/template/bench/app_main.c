/**
 * @file app_main.c
 * @brief DM_MC02_H723 纯空板板载硬件冒烟测试节点。
 *
 * 覆盖链路：
 * - DWT 高精度计时 + FreeRTOS 多任务调度
 * - TopicBus 状态邮箱 + Daemon 分组心跳 + EventBus 离散事件
 * - PWM + Buzzer（开机三连升调提示音，播完自动静音）
 * - SPI6/BDMA + D-Cache + WS2812（正常绿/蓝/青轮换，IMU 异常红闪）
 * - SPI2 + GPIO + BMI088 + VQF（500 Hz 姿态解算）
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "cmsis_os.h"

#include "bmi088.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_gpio.h"
#include "buzzer.h"
#include "daemon.h"
#include "event_bus.h"
#include "math_utils.h"
#include "topic_bus.h"
#include "vqf.h"
#include "ws2812.h"

/* 本节点私有 Topic / Event / Daemon 分组定义 */
enum
{
    BENCH_TOPIC_IMU = 0u
};

enum
{
    BENCH_EVENT_LED_PHASE = 0u
};

enum
{
    BENCH_GROUP_ONBOARD = 1u
};

/* 供 Live Watch / EmberProbe / Ozone 观测的精简诊断快照 */
typedef struct
{
    uint32_t uptime_ms;
    uint32_t imu_rx_count;
    uint32_t imu_err_count;
    uint32_t topic_rx_count;
    uint32_t event_count;
    uint32_t led_flush_count;
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float yaw_total_deg;
    float temp_c;
    float imu_cost_us;
    float imu_max_cost_us;
    uint8_t buzzer_ok;
    uint8_t ws2812_ok;
    uint8_t bmi088_ok;
    uint8_t imu_online;
    uint8_t led_phase;
} bench_diag_t;

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float euler_rad[3];
    float yaw_total_rad;
    float temp_c;
} bench_imu_msg_t;

volatile bench_diag_t g_bench;

/* SPI6 绑定 BDMA，发送缓冲必须位于 D3 SRAM（由链接脚本 .ws2812_dma 段提供）。 */
static uint8_t s_ws2812_buf[WS2812_BUF_SIZE(1u)]
    __attribute__((section(".ws2812_dma"), aligned(32)));

static buzzer_t s_buzzer;
static buzzer_alarm_t *s_boot_alarm;
static ws2812_t s_led;
static bmi088_t s_bmi088;
static vqf_t s_vqf;
static daemon_dev_t *s_imu_daemon;
static topic_pub_t *s_imu_pub;
static topic_sub_t *s_imu_sub;
static bsp_dwt_profiler_t s_imu_prof;

static uint32_t bench_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void bench_on_led_event(event_id_t event, const void *payload, void *ctx)
{
    (void)event;
    (void)ctx;
    if (payload != NULL)
        g_bench.led_phase = *(const uint8_t *)payload;
    g_bench.event_count++;
}

static void bench_imu_task(void const *argument)
{
    (void)argument;
    uint32_t prev_wake = osKernelSysTick();

    for (;;)
    {
        osDelayUntil(&prev_wake, 2u); /* 500 Hz */

        if (g_bench.bmi088_ok == 0u)
            continue;

        bsp_dwt_profile_begin(&s_imu_prof);
        bmi088_state_t raw = {0};
        if (bmi088_read(&s_bmi088, &raw) == BSP_OK && raw.valid)
        {
            vqf_update(&s_vqf, raw.gyro_rad_s, raw.accel_m_s2);
            vqf_output(&s_vqf);

            if (s_imu_daemon != NULL)
                daemon_feed(s_imu_daemon);

            bench_imu_msg_t msg;
            memcpy(msg.accel_m_s2, raw.accel_m_s2, sizeof(msg.accel_m_s2));
            memcpy(msg.gyro_rad_s, raw.gyro_rad_s, sizeof(msg.gyro_rad_s));
            memcpy(msg.euler_rad, s_vqf.euler_rad, sizeof(msg.euler_rad));
            msg.yaw_total_rad = s_vqf.yaw_total_rad;
            msg.temp_c = raw.temp_c;
            (void)topic_bus_publish(s_imu_pub, &msg);

            g_bench.imu_rx_count++;
        }
        else
        {
            g_bench.imu_err_count++;
        }
        bsp_dwt_profile_end(&s_imu_prof);

        g_bench.imu_cost_us = s_imu_prof.last_us;
        g_bench.imu_max_cost_us = s_imu_prof.max_us;
    }
}

static void bench_aux_task(void const *argument)
{
    (void)argument;
    uint32_t prev_wake = osKernelSysTick();
    uint32_t last_led_ms = bench_clock_ms();
    uint8_t phase = 0u;

    for (;;)
    {
        osDelayUntil(&prev_wake, 10u); /* 100 Hz */

        const uint32_t now_ms = bench_clock_ms();
        g_bench.uptime_ms = now_ms;

        daemon_poll();
        if (g_bench.buzzer_ok != 0u)
            buzzer_poll(&s_buzzer);

        g_bench.imu_online = daemon_is_group_online(BENCH_GROUP_ONBOARD) ? 1u : 0u;

        bench_imu_msg_t msg;
        if (topic_bus_read_latest(s_imu_sub, &msg))
        {
            g_bench.accel_m_s2[0] = msg.accel_m_s2[0];
            g_bench.accel_m_s2[1] = msg.accel_m_s2[1];
            g_bench.accel_m_s2[2] = msg.accel_m_s2[2];
            g_bench.gyro_rad_s[0] = msg.gyro_rad_s[0];
            g_bench.gyro_rad_s[1] = msg.gyro_rad_s[1];
            g_bench.gyro_rad_s[2] = msg.gyro_rad_s[2];
            g_bench.roll_deg = msg.euler_rad[0] * MATH_RAD_TO_DEG;
            g_bench.pitch_deg = msg.euler_rad[1] * MATH_RAD_TO_DEG;
            g_bench.yaw_deg = msg.euler_rad[2] * MATH_RAD_TO_DEG;
            g_bench.yaw_total_deg = msg.yaw_total_rad * MATH_RAD_TO_DEG;
            g_bench.temp_c = msg.temp_c;
            g_bench.topic_rx_count++;
        }

        /* 每 500 ms 切换一次板载 WS2812 颜色：IMU 在线绿/蓝/青轮换，异常红灯闪烁。 */
        if (g_bench.ws2812_ok != 0u && (uint32_t)(now_ms - last_led_ms) >= 500u)
        {
            last_led_ms = now_ms;
            phase = (uint8_t)((phase + 1u) % 3u);
            (void)event_bus_publish(BENCH_EVENT_LED_PHASE, &phase);

            if (g_bench.bmi088_ok != 0u && g_bench.imu_online != 0u)
            {
                static const uint8_t s_ok_rgb[3][3] = {
                    {0u, 32u, 0u},   /* 绿 */
                    {0u, 0u, 32u},   /* 蓝 */
                    {0u, 24u, 24u},  /* 青 */
                };
                (void)ws2812_set_pixel(&s_led, 0u,
                                       s_ok_rgb[phase][0], s_ok_rgb[phase][1], s_ok_rgb[phase][2]);
            }
            else
            {
                const uint8_t r = ((phase & 1u) == 0u) ? 40u : 0u;
                (void)ws2812_set_pixel(&s_led, 0u, r, 0u, 0u);
            }

            if (ws2812_flush(&s_led) == BSP_OK)
                g_bench.led_flush_count++;
        }
    }
}

void jf_app_init(void)
{
    memset((void *)&g_bench, 0, sizeof(g_bench));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(bench_clock_ms);

    (void)bsp_gpio_write(BOARD_PIN_LED_5V, true);
    (void)event_bus_subscribe(BENCH_EVENT_LED_PHASE, bench_on_led_event, NULL);

    s_imu_pub = topic_bus_register_pub(BENCH_TOPIC_IMU, sizeof(bench_imu_msg_t));
    s_imu_sub = topic_bus_register_sub(BENCH_TOPIC_IMU, sizeof(bench_imu_msg_t));

    const daemon_cfg_t imu_dcfg = {
        .timeout_ms = 50u,
        .init_grace_ms = 0u,
        .group = BENCH_GROUP_ONBOARD,
        .repeat_offline_cb = false,
        .offline_cb = NULL,
        .ctx = NULL,
    };
    s_imu_daemon = daemon_register(&imu_dcfg);

    /* 板载蜂鸣器：开机播一遍 DJI 三连升调（560 ms）后自动静音。 */
    const buzzer_cfg_t bcfg = {
        .timer_id = BOARD_PWM_BUZZER_TIMER,
        .channel = BOARD_PWM_BUZZER_CHANNEL,
        .clock_ms_fn = bench_clock_ms,
    };
    if (buzzer_init(&s_buzzer, &bcfg) == BSP_OK)
    {
        const buzzer_alarm_cfg_t acfg = {
            .level = BUZZER_LEVEL_LOW,
            .base_note = BUZZER_NOTE_DO,
            .loudness = 0.25f,
        };
        s_boot_alarm = buzzer_register_alarm(&s_buzzer, &acfg);
        if (s_boot_alarm != NULL)
        {
            const uint32_t dur_ms = buzzer_tune_duration_ms(BUZZER_TUNE_DJI_BOOT);
            (void)buzzer_alarm_play_tune(s_boot_alarm, BUZZER_TUNE_DJI_BOOT, dur_ms);
            g_bench.buzzer_ok = 1u;
        }
    }

    /* 板载 WS2812 彩灯（SPI6 + BDMA）。 */
    const ws2812_cfg_t lcfg = {
        .spi_bus = BSP_SPI_6,
        .spi_mode = BSP_SPI_MODE_DMA,
        .led_count = 1u,
        .tx_buf = s_ws2812_buf,
        .tx_buf_size = sizeof(s_ws2812_buf),
    };
    if (ws2812_init(&s_led, &lcfg) == BSP_OK)
        g_bench.ws2812_ok = 1u;

    /* 板载 BMI088 六轴 IMU + VQF（500 Hz）。 */
    const bmi088_cfg_t icfg = {
        .spi_bus = BSP_SPI_2,
        .acc_cs_pin = BOARD_PIN_IMU_ACC_CS,
        .gyro_cs_pin = BOARD_PIN_IMU_GYRO_CS,
    };
    if (bmi088_init(&s_bmi088, &icfg) == BSP_OK && vqf_init(&s_vqf, 0.002f))
        g_bench.bmi088_ok = 1u;

    osThreadDef(bench_imu, bench_imu_task, osPriorityAboveNormal, 0, 512);
    (void)osThreadCreate(osThread(bench_imu), NULL);

    osThreadDef(bench_aux, bench_aux_task, osPriorityNormal, 0, 384);
    (void)osThreadCreate(osThread(bench_aux), NULL);
}
