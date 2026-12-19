/**
 * @file app_main.c
 * @brief 立创·梁山派·天空星（TKX_F407）参考模板节点：验证板载 LED/按键/USB/调试串口及全套 BSP 链路。
 */

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "board_cfg.h"
#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_dcache.h"
#include "bsp_dwt.h"
#include "bsp_i2c.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_tim.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include "daemon.h"
#include "event_bus.h"
#include "key.h"
#include "led.h"
#include "topic_bus.h"

typedef struct
{
    uint32_t uptime_ms;
    uint32_t tim6_ticks;
    uint32_t uart1_rx_bytes;
    uint32_t key_clicks;
    uint16_t adc_temp_raw;
    uint8_t blink_mode;
    uint8_t usb_ready;
    uint8_t can1_ok;
} tkx_diag_t;

volatile tkx_diag_t g_tkx_diag;

static led_t s_led;
static key_t s_key;
static bsp_uart_dev_t *s_uart1;
static bsp_adc_dev_t *s_adc_temp;
static bsp_pwm_dev_t *s_pwm_ch1;
static bsp_spi_dev_t *s_spi_flash;
static bsp_i2c_dev_t *s_i2c1;

static uint32_t tkx_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void tkx_tim6_cb(void *ctx)
{
    (void)ctx;
    g_tkx_diag.tim6_ticks++;
}

static void tkx_uart1_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)data;
    (void)ctx;
    g_tkx_diag.uart1_rx_bytes += len;
}

static void tkx_app_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick_cnt = 0u;

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u)); /* 100 Hz */
        tick_cnt++;

        const uint32_t now_ms = tkx_clock_ms();
        g_tkx_diag.uptime_ms = now_ms;
        g_tkx_diag.usb_ready = bsp_usb_is_ready() ? 1u : 0u;

        if (key_scan(&s_key, now_ms) == KEY_EVENT_CLICK)
        {
            g_tkx_diag.key_clicks++;
            g_tkx_diag.blink_mode = (uint8_t)((g_tkx_diag.blink_mode % 3u) + 1u);
            (void)led_set_blink(&s_led, g_tkx_diag.blink_mode, now_ms);
        }

        led_update(&s_led, now_ms);
        daemon_poll();

        if ((tick_cnt % 10u) == 0u && s_adc_temp != NULL) /* 10 Hz */
        {
            uint16_t raw = 0u;
            if (bsp_adc_read(s_adc_temp, &raw) == BSP_OK)
                g_tkx_diag.adc_temp_raw = raw;
        }
    }
}

void jf_app_init(void)
{
    memset((void *)&g_tkx_diag, 0, sizeof(g_tkx_diag));
    g_tkx_diag.blink_mode = 1u;

    bsp_dcache_clean((const void *)&g_tkx_diag, sizeof(g_tkx_diag));
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(tkx_clock_ms);

    /* 板载用户 LED（PB2，高电平点亮）与唤醒按键（PA0，按下高电平）。 */
    const led_cfg_t lcfg = {.pin = BOARD_PIN_LED, .active_high = true};
    (void)led_init(&s_led, &lcfg);
    (void)led_set_blink(&s_led, g_tkx_diag.blink_mode, 0u);

    const key_cfg_t kcfg = {.pin = BOARD_PIN_KEY, .active_high = true, .debounce_ms = 20u};
    (void)key_init(&s_key, &kcfg);

    /* USB FS CDC 与调试口 USART1（PA9/PA10，115200 8N1 DMA 空闲接收）。 */
    const bsp_usb_cfg_t usb_cfg = {.rx_cb = NULL, .tx_done_cb = NULL, .ctx = NULL};
    (void)bsp_usb_init(&usb_cfg);

    const bsp_uart_cfg_t uart_cfg = {
        .port = BOARD_UART_DEBUG,
        .baudrate = 115200u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_cb = tkx_uart1_rx_cb,
        .ctx = NULL,
    };
    s_uart1 = bsp_uart_open(&uart_cfg);

    /* ADC1 内部温度传感器通道（CH16，空板无需外接即可采样）。 */
    (void)bsp_adc_calibrate(BSP_ADC_1);
    const bsp_adc_cfg_t adc_cfg = {
        .unit = BSP_ADC_1,
        .channel = 16u,
        .dummy_reads = 1u,
        .average_samples = 4u,
    };
    s_adc_temp = bsp_adc_open(&adc_cfg);

    /* 通用扩展总线注册检查：TIM4_CH1 PWM、TIM6 1 kHz 周期中断、SPI1、I2C1、CAN1。 */
    const bsp_pwm_cfg_t pwm_cfg = {
        .timer_id = 4u,
        .channel = 1u,
        .period_s = 0.001f,
        .duty_ratio = 0.0f,
    };
    s_pwm_ch1 = bsp_pwm_open(&pwm_cfg);

    (void)bsp_tim_start_it(6u, 1000u, tkx_tim6_cb, NULL);

    const bsp_spi_cfg_t spi_cfg = {
        .bus = BOARD_SPI_FLASH_BUS,
        .cs_pin = BOARD_PIN_FLASH_CS,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
    };
    s_spi_flash = bsp_spi_open(&spi_cfg);

    const bsp_i2c_cfg_t i2c_cfg = {
        .bus = BSP_I2C_1,
        .dev_addr_7bit = 0x50u,
        .mode = BSP_I2C_MODE_BLOCKING,
    };
    s_i2c1 = bsp_i2c_open(&i2c_cfg);

    if (bsp_can_bus_init(BSP_CAN_BUS_1, BSP_CAN_MODE_KEEP) == BSP_OK)
        g_tkx_diag.can1_ok = 1u;

    (void)s_uart1;
    (void)s_pwm_ch1;
    (void)s_spi_flash;
    (void)s_i2c1;

    (void)xTaskCreate(tkx_app_task, "tkx_app", 384u, NULL, tskIDLE_PRIORITY + 2u, NULL);
}
