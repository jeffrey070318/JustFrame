/**
 * @file app_main.cpp
 * @brief MSPM0G3507 裸机最小参考节点，验证全套 BSP 与 DC/ZDT C++17 电机驱动接入。
 */

#include <cstdint>

extern "C" {
#include "board_cfg.h"
#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_i2c.h"
#include "bsp_spi.h"
#include "bsp_tim.h"
#include "bsp_usb.h"
}

#include "daemon.hpp"
#include "dc_motor.hpp"
#include "event_bus.hpp"
#include "key.hpp"
#include "led.hpp"
#include "topic_bus.hpp"
#include "zdt_motor.hpp"

namespace {

struct Mspm0Diag {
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
};

jf::Led g_led;
jf::Key g_key;
jf::DcMotor g_dc_motor_l;
bsp_i2c_dev_t *g_oled_i2c = nullptr;
bsp_adc_dev_t *g_adc_ch0 = nullptr;
bsp_spi_dev_t *g_spi0_dev = nullptr;
jf::ZdtBus g_zdt_bus;
jf::ZdtMotor g_zdt_motor;
uint32_t g_last_10ms = 0u;
uint32_t g_last_50ms = 0u;
uint8_t g_blink_cnt = 1u;

uint32_t Mspm0ClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

volatile Mspm0Diag g_mspm0_diag{};

namespace {

void Mspm0TimCb(void *) noexcept {
    g_mspm0_diag.tim_ticks = g_mspm0_diag.tim_ticks + 1u;
}

} // namespace

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(Mspm0ClockMs);

    jf::LedConfig lcfg{};
    lcfg.pin = BOARD_PIN_LED;
    lcfg.active_high = true;
    (void)g_led.Init(lcfg);
    (void)g_led.Blink(g_blink_cnt, 0u);

    jf::KeyConfig kcfg{};
    kcfg.pin = BOARD_PIN_BOARD_KEY;
    kcfg.active_high = false;
    kcfg.debounce_ms = 20u;
    (void)g_key.Init(kcfg);

    /* 左轮 6P 直流编码电机（默认按 TB6612 双方向引脚注册并保持失能，仅观测编码器）。 */
    jf::DcMotorConfig dcfg{};
    dcfg.bridge = jf::DcMotorBridge::PwmIn12;
    dcfg.stop_mode = jf::DcMotorStopMode::Coast;
    dcfg.pwm_timer_id = BOARD_PWM_MOTOR_TIMER;
    dcfg.pwm_channel = BOARD_PWM_MOTOR_L_CH;
    dcfg.pwm_period_s = 0.00005f;
    dcfg.dir_pin1 = BOARD_PIN_AIN1;
    dcfg.dir_pin2 = BOARD_PIN_AIN2;
    dcfg.enc_a_pin = BOARD_PIN_ENC_L_A;
    dcfg.enc_b_pin = BOARD_PIN_ENC_L_B;
    dcfg.counts_per_rev = 1040u;
    dcfg.max_duty = 0.8f;
    if (g_dc_motor_l.Init(dcfg) == BSP_OK) {
        g_mspm0_diag.dc_ready = 1u;
    }

    /* 验证 I2C0 / ADC0 / SPI0 句柄初始化，以及 CAN/USB 空实现符号链接。 */
    const bsp_i2c_cfg_t icfg = {
        BOARD_I2C_OLED, 0x3Cu, BSP_I2C_MODE_BLOCKING, 5u, nullptr, nullptr,
    };
    g_oled_i2c = bsp_i2c_open(&icfg);

    (void)bsp_adc_calibrate(BOARD_ADC_0);
    const bsp_adc_cfg_t acfg = {BOARD_ADC_0, 0u, 1u, 2u};
    g_adc_ch0 = bsp_adc_open(&acfg);

    const bsp_spi_cfg_t scfg = {
        BOARD_SPI_0, BSP_GPIO_PIN_NONE, true, BSP_SPI_MODE_BLOCKING, 5u, nullptr, nullptr,
    };
    g_spi0_dev = bsp_spi_open(&scfg);
    g_mspm0_diag.spi_ready = (g_spi0_dev != nullptr) ? 1u : 0u;
    (void)g_oled_i2c;
    (void)bsp_can_tx_free_level(BSP_CAN_BUS_1);
    (void)bsp_usb_is_ready();

    /* 启动 1 kHz 周期定时器中断，验证 bsp_tim 链路。 */
    (void)bsp_tim_start_it(BOARD_TIM_G0, 1000u, Mspm0TimCb, nullptr);

    /* 在 UART2 (PA8/PA9) 绑定 ZDT 总线并注册 1 号地址电机（仅轮询状态，不主动使能出力）。 */
    if (g_zdt_bus.InitWithBspUart(BOARD_UART_ZDT, 115200u, 20u) == jf::ZdtResult::Ok) {
        jf::ZdtMotorConfig mcfg{};
        mcfg.address = 1u;
        mcfg.invert_direction = false;
        if (g_zdt_motor.Register(g_zdt_bus, mcfg) == jf::ZdtResult::Ok) {
            g_mspm0_diag.zdt_ready = 1u;
        }
    }
}

extern "C" void jf_app_loop(void) {
    const uint32_t now_ms = Mspm0ClockMs();

    if (g_mspm0_diag.zdt_ready != 0u) {
        g_zdt_bus.Poll(now_ms);
    }

    if (static_cast<uint32_t>(now_ms - g_last_10ms) >= 10u) {
        g_last_10ms = now_ms;
        g_mspm0_diag.uptime_ms = now_ms;
        jf::Daemon::Poll();

        if (g_mspm0_diag.dc_ready != 0u && g_dc_motor_l.Update(0.01f) == BSP_OK) {
            const jf::DcMotorState dst = g_dc_motor_l.GetState();
            g_mspm0_diag.dc_enc_total = dst.total_counts;
            g_mspm0_diag.dc_speed_rad_s = dst.speed_rad_s;
        }

        if (g_key.Scan(now_ms) == jf::KeyEvent::Click) {
            g_blink_cnt = static_cast<uint8_t>((g_blink_cnt % 3u) + 1u);
            (void)g_led.Blink(g_blink_cnt, now_ms);
        }
        g_led.Update(now_ms);
    }

    if (static_cast<uint32_t>(now_ms - g_last_50ms) >= 50u) {
        g_last_50ms = now_ms;

        if (g_adc_ch0 != nullptr) {
            uint16_t raw = 0u;
            if (bsp_adc_read(g_adc_ch0, &raw) == BSP_OK) {
                g_mspm0_diag.adc_raw = raw;
            }
        }

        if (g_mspm0_diag.zdt_ready != 0u) {
            (void)g_zdt_motor.RequestStatus();

            jf::ZdtMotorStatus st{};
            if (g_zdt_motor.GetStatus(st)) {
                g_mspm0_diag.zdt_online = st.online ? 1u : 0u;
                g_mspm0_diag.zdt_speed_rpm = st.actual_speed_rpm;
                g_mspm0_diag.zdt_position = st.actual_position;
            }
            g_mspm0_diag.zdt_valid_frames = g_zdt_bus.ValidFrameCount();
            g_mspm0_diag.zdt_timeouts = g_zdt_bus.TimeoutCount();
        }
    }
}
