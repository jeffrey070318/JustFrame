/**
 * @file app_main.cpp
 * @brief 立创·梁山派·天空星（TKX_F407）参考模板节点：验证板载 LED/按键/USB/调试串口及全套 BSP 链路。
 */

#include <cstdint>
#include <cstring>

extern "C" {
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
}

#include "daemon.hpp"
#include "event_bus.hpp"
#include "key.hpp"
#include "led.hpp"
#include "topic_bus.hpp"

namespace {

struct TkxDiag {
    uint32_t uptime_ms;
    uint32_t tim6_ticks;
    uint32_t uart1_rx_bytes;
    uint32_t key_clicks;
    uint16_t adc_temp_raw;
    uint8_t blink_mode;
    uint8_t usb_ready;
    uint8_t can1_ok;
};

jf::Led g_led;
jf::Key g_key;
bsp_uart_dev_t *g_uart1 = nullptr;
bsp_adc_dev_t *g_adc_temp = nullptr;
bsp_pwm_dev_t *g_pwm_ch1 = nullptr;
bsp_spi_dev_t *g_spi_flash = nullptr;
bsp_i2c_dev_t *g_i2c1 = nullptr;

uint32_t TkxClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

volatile TkxDiag g_tkx_diag{};

namespace {

void TkxTim6Cb(void *) noexcept {
    g_tkx_diag.tim6_ticks = g_tkx_diag.tim6_ticks + 1u;
}

void TkxUart1RxCb(const uint8_t *, uint16_t len, void *) noexcept {
    g_tkx_diag.uart1_rx_bytes = g_tkx_diag.uart1_rx_bytes + len;
}

void TkxAppTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick_cnt = 0u;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u)); /* 100 Hz */
        ++tick_cnt;

        const uint32_t now_ms = TkxClockMs();
        g_tkx_diag.uptime_ms = now_ms;
        g_tkx_diag.usb_ready = bsp_usb_is_ready() ? 1u : 0u;

        if (g_key.Scan(now_ms) == jf::KeyEvent::Click) {
            g_tkx_diag.key_clicks = g_tkx_diag.key_clicks + 1u;
            g_tkx_diag.blink_mode = static_cast<uint8_t>((g_tkx_diag.blink_mode % 3u) + 1u);
            (void)g_led.Blink(g_tkx_diag.blink_mode, now_ms);
        }

        g_led.Update(now_ms);
        jf::Daemon::Poll();

        if ((tick_cnt % 10u) == 0u && g_adc_temp != nullptr) { /* 10 Hz */
            uint16_t raw = 0u;
            if (bsp_adc_read(g_adc_temp, &raw) == BSP_OK) {
                g_tkx_diag.adc_temp_raw = raw;
            }
        }
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    std::memset(const_cast<TkxDiag *>(&g_tkx_diag), 0, sizeof(g_tkx_diag));
    g_tkx_diag.blink_mode = 1u;

    bsp_dcache_clean(const_cast<const TkxDiag *>(&g_tkx_diag), sizeof(g_tkx_diag));
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(TkxClockMs);

    /* 板载用户 LED（PB2，高电平点亮）与唤醒按键（PA0，按下高电平）。 */
    jf::LedConfig lcfg{};
    lcfg.pin = BOARD_PIN_LED;
    lcfg.active_high = true;
    (void)g_led.Init(lcfg);
    (void)g_led.Blink(g_tkx_diag.blink_mode, 0u);

    jf::KeyConfig kcfg{};
    kcfg.pin = BOARD_PIN_KEY;
    kcfg.active_high = true;
    kcfg.debounce_ms = 20u;
    (void)g_key.Init(kcfg);

    /* USB FS CDC 与调试口 USART1（PA9/PA10，115200 8N1 DMA 空闲接收）。 */
    const bsp_usb_cfg_t usb_cfg = {nullptr, nullptr, nullptr};
    (void)bsp_usb_init(&usb_cfg);

    bsp_uart_cfg_t uart_cfg{};
    uart_cfg.port = BOARD_UART_DEBUG;
    uart_cfg.baudrate = 115200u;
    uart_cfg.data_bits = 8u;
    uart_cfg.parity = BSP_UART_PARITY_NONE;
    uart_cfg.stop_bits = BSP_UART_STOPBITS_1;
    uart_cfg.rx_cb = TkxUart1RxCb;
    uart_cfg.ctx = nullptr;
    g_uart1 = bsp_uart_open(&uart_cfg);

    /* ADC1 内部温度传感器通道（CH16，空板无需外接即可采样）。 */
    (void)bsp_adc_calibrate(BSP_ADC_1);
    const bsp_adc_cfg_t adc_cfg = {BSP_ADC_1, 16u, 1u, 4u};
    g_adc_temp = bsp_adc_open(&adc_cfg);

    /* 通用扩展总线注册检查：TIM4_CH1 PWM、TIM6 1 kHz 周期中断、SPI1、I2C1、CAN1。 */
    const bsp_pwm_cfg_t pwm_cfg = {4u, 1u, 0.001f, 0.0f};
    g_pwm_ch1 = bsp_pwm_open(&pwm_cfg);

    (void)bsp_tim_start_it(6u, 1000u, TkxTim6Cb, nullptr);

    bsp_spi_cfg_t spi_cfg{};
    spi_cfg.bus = BOARD_SPI_FLASH_BUS;
    spi_cfg.cs_pin = BOARD_PIN_FLASH_CS;
    spi_cfg.cs_active_low = true;
    spi_cfg.mode = BSP_SPI_MODE_BLOCKING;
    g_spi_flash = bsp_spi_open(&spi_cfg);

    bsp_i2c_cfg_t i2c_cfg{};
    i2c_cfg.bus = BSP_I2C_1;
    i2c_cfg.dev_addr_7bit = 0x50u;
    i2c_cfg.mode = BSP_I2C_MODE_BLOCKING;
    g_i2c1 = bsp_i2c_open(&i2c_cfg);

    if (bsp_can_bus_init(BSP_CAN_BUS_1, BSP_CAN_MODE_KEEP) == BSP_OK) {
        g_tkx_diag.can1_ok = 1u;
    }

    (void)g_uart1;
    (void)g_pwm_ch1;
    (void)g_spi_flash;
    (void)g_i2c1;

    (void)xTaskCreate(TkxAppTask, "tkx_app", 384u, nullptr, tskIDLE_PRIORITY + 2u, nullptr);
}
