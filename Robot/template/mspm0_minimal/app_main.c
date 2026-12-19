/**
 * @file app_main.c
 * @brief MSPM0G3507 裸机最小参考节点，验证全套 BSP（DWT/GPIO/PWM/TIM/I2C/UART/ADC/SPI/CAN/USB）与 DC/ZDT 电机接入。
 */

#include <stdbool.h>
#include <stdint.h>
#include "board_cfg.h"
#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_i2c.h"
#include "bsp_spi.h"
#include "bsp_tim.h"
#include "bsp_usb.h"
#include "daemon.h"
#include "dc_motor.h"
#include "event_bus.h"
#include "key.h"
#include "led.h"
#include "topic_bus.h"
#include "zdt_motor.h"

typedef struct
{
    uint32_t uptime_ms;
    uint32_t tim_ticks;
    uint32_t zdt_valid_frames;
    uint32_t zdt_timeouts;
    uint16_t adc_raw;
    int32_t dc_enc_total;
    float dc_speed_rad_s;
    uint8_t dc_ready;
    uint8_t spi_ready;
    uint8_t zdt_ready;
    uint8_t zdt_online;
    int16_t zdt_speed_rpm;
    int32_t zdt_position;
} mspm0_diag_t;

volatile mspm0_diag_t g_mspm0_diag;

static led_t s_led;
static key_t s_key;
static dc_motor_t s_dc_motor_l;
static bsp_i2c_dev_t *s_oled_i2c;
static bsp_adc_dev_t *s_adc_ch0;
static bsp_spi_dev_t *s_spi0_dev;
static ZDT_Bus_t s_zdt_bus;
static ZDT_Motor_t s_zdt_motor;
static uint32_t s_last_10ms;
static uint32_t s_last_50ms;
static uint8_t s_blink_cnt = 1u;

static uint32_t mspm0_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void mspm0_tim_cb(void *ctx)
{
    (void)ctx;
    g_mspm0_diag.tim_ticks++;
}

void jf_app_init(void)
{
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(mspm0_clock_ms);

    const led_cfg_t lcfg = {.pin = BOARD_PIN_LED, .active_high = true};
    (void)led_init(&s_led, &lcfg);
    (void)led_set_blink(&s_led, s_blink_cnt, 0u);

    const key_cfg_t kcfg = {.pin = BOARD_PIN_BOARD_KEY, .active_high = false, .debounce_ms = 20u};
    (void)key_init(&s_key, &kcfg);

    /* 左轮 6P 直流编码电机（默认按 TB6612 双方向引脚注册并保持失能，仅观测编码器）。 */
    const dc_motor_cfg_t dcfg = {
        .bridge = DC_MOTOR_BRIDGE_PWM_IN12,
        .stop_mode = DC_MOTOR_STOP_COAST,
        .pwm_timer_id = BOARD_PWM_MOTOR_TIMER,
        .pwm_channel = BOARD_PWM_MOTOR_L_CH,
        .pwm_period_s = 0.00005f,
        .dir_pin1 = BOARD_PIN_AIN1,
        .dir_pin2 = BOARD_PIN_AIN2,
        .enc_a_pin = BOARD_PIN_ENC_L_A,
        .enc_b_pin = BOARD_PIN_ENC_L_B,
        .counts_per_rev = 1040u,
        .max_duty = 0.8f,
        .motor_reverse = false,
        .encoder_reverse = false,
    };
    if (dc_motor_init(&s_dc_motor_l, &dcfg) == BSP_OK)
        g_mspm0_diag.dc_ready = 1u;

    /* 验证 I2C0 / ADC0 / SPI0 句柄初始化，以及 CAN/USB 空实现符号链接。 */
    const bsp_i2c_cfg_t icfg = {
        .bus = BOARD_I2C_OLED,
        .dev_addr_7bit = 0x3Cu,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = 5u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    s_oled_i2c = bsp_i2c_open(&icfg);

    (void)bsp_adc_calibrate(BOARD_ADC_0);
    const bsp_adc_cfg_t acfg = {
        .unit = BOARD_ADC_0,
        .channel = 0u,
        .dummy_reads = 1u,
        .average_samples = 2u,
    };
    s_adc_ch0 = bsp_adc_open(&acfg);

    const bsp_spi_cfg_t scfg = {
        .bus = BOARD_SPI_0,
        .cs_pin = BSP_GPIO_PIN_NONE,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 5u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    s_spi0_dev = bsp_spi_open(&scfg);
    g_mspm0_diag.spi_ready = (s_spi0_dev != NULL) ? 1u : 0u;
    (void)s_oled_i2c;
    (void)bsp_can_tx_free_level(BSP_CAN_BUS_1);
    (void)bsp_usb_is_ready();

    /* 启动 1 kHz 周期定时器中断，验证 bsp_tim 链路。 */
    (void)bsp_tim_start_it(BOARD_TIM_G0, 1000u, mspm0_tim_cb, NULL);

    /* 在 UART2 (PA8/PA9) 绑定 ZDT 总线并注册 1 号地址电机（仅轮询状态，不主动使能出力）。 */
    if (ZDTBus_InitWithBspUart(&s_zdt_bus, BOARD_UART_ZDT, 115200u, 20u) == ZDT_OK)
    {
        const ZDT_MotorConfig_t mcfg = {.address = 1u, .invert_direction = false};
        if (ZDTMotor_Register(&s_zdt_motor, &s_zdt_bus, &mcfg) == ZDT_OK)
            g_mspm0_diag.zdt_ready = 1u;
    }
}

void jf_app_loop(void)
{
    const uint32_t now_ms = mspm0_clock_ms();

    if (g_mspm0_diag.zdt_ready != 0u)
        ZDTBus_Poll(&s_zdt_bus, now_ms);

    if ((uint32_t)(now_ms - s_last_10ms) >= 10u)
    {
        s_last_10ms = now_ms;
        g_mspm0_diag.uptime_ms = now_ms;
        daemon_poll();

        if (g_mspm0_diag.dc_ready != 0u && dc_motor_update(&s_dc_motor_l, 0.01f) == BSP_OK)
        {
            dc_motor_state_t dst;
            dc_motor_get_state(&s_dc_motor_l, &dst);
            g_mspm0_diag.dc_enc_total = dst.total_counts;
            g_mspm0_diag.dc_speed_rad_s = dst.speed_rad_s;
        }

        if (key_scan(&s_key, now_ms) == KEY_EVENT_CLICK)
        {
            s_blink_cnt = (uint8_t)((s_blink_cnt % 3u) + 1u);
            (void)led_set_blink(&s_led, s_blink_cnt, now_ms);
        }
        led_update(&s_led, now_ms);
    }

    if ((uint32_t)(now_ms - s_last_50ms) >= 50u)
    {
        s_last_50ms = now_ms;

        if (s_adc_ch0 != NULL)
        {
            uint16_t raw = 0u;
            if (bsp_adc_read(s_adc_ch0, &raw) == BSP_OK)
                g_mspm0_diag.adc_raw = raw;
        }

        if (g_mspm0_diag.zdt_ready != 0u)
        {
            (void)ZDTMotor_RequestStatus(&s_zdt_motor);

            ZDT_MotorStatus_t st = {0};
            if (ZDTMotor_GetStatus(&s_zdt_motor, &st))
            {
                g_mspm0_diag.zdt_online = st.online ? 1u : 0u;
                g_mspm0_diag.zdt_speed_rpm = st.actual_speed_rpm;
                g_mspm0_diag.zdt_position = st.actual_position;
            }
            g_mspm0_diag.zdt_valid_frames = s_zdt_bus.valid_frame_count;
            g_mspm0_diag.zdt_timeouts = s_zdt_bus.timeout_count;
        }
    }
}
