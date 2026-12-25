/**
 * @file app_main.cpp
 * @brief 大疆 C 板（DJI_C_F407）参考模板节点：验证板载 BMI088/VQF、蜂鸣器、RGB、bxCAN 与 DBUS 链路。
 */

#include <cstdint>
#include <cstring>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include "bsp_usb.h"
}

#include "bmi088.hpp"
#include "buzzer.hpp"
#include "buzzer_tunes.hpp"
#include "daemon.hpp"
#include "dbus.hpp"
#include "dji_motor.hpp"
#include "event_bus.hpp"
#include "math_utils.hpp"
#include "topic_bus.hpp"
#include "vqf.hpp"

namespace {

struct F407Diag {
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
};

jf::Buzzer g_buzzer;
bsp_pwm_dev_t *g_rgb_g = nullptr;
jf::Bmi088 g_bmi088;
jf::Vqf g_vqf;
jf::Dbus g_dbus;
jf::DjiMotor g_test_motor;

uint32_t F407ClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

volatile F407Diag g_f407_diag{};

namespace {

void F407AppTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick_cnt = 0u;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2u)); /* 500 Hz */
        ++tick_cnt;

        if (g_f407_diag.bmi088_ok != 0u) {
            jf::Bmi088State raw{};
            if (g_bmi088.Read(raw) == BSP_OK && raw.valid) {
                g_vqf.Update(raw.gyro_rad_s, raw.accel_m_s2);
                const auto &euler = g_vqf.EulerRad();
                g_f407_diag.roll_deg = euler[0] * jf::kRadToDeg;
                g_f407_diag.pitch_deg = euler[1] * jf::kRadToDeg;
                g_f407_diag.yaw_deg = euler[2] * jf::kRadToDeg;
                g_f407_diag.temp_c = raw.temp_c;
                g_f407_diag.imu_rx_count = g_f407_diag.imu_rx_count + 1u;
            }
        }

        if ((tick_cnt % 5u) == 0u) { /* 100 Hz */
            g_f407_diag.uptime_ms = F407ClockMs();
            jf::Daemon::Poll();
            if (g_f407_diag.buzzer_ok != 0u) {
                g_buzzer.Poll();
            }

            const jf::DbusState rc = g_dbus.State();
            g_f407_diag.dbus_online = rc.online ? 1u : 0u;
            g_f407_diag.usb_ready = bsp_usb_is_ready() ? 1u : 0u;

            if (g_rgb_g != nullptr && (tick_cnt % 250u) == 0u) {
                const float duty = (((tick_cnt / 250u) & 1u) != 0u) ? 0.2f : 0.0f;
                (void)bsp_pwm_set_duty(g_rgb_g, duty);
            }
        }
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    std::memset(const_cast<F407Diag *>(&g_f407_diag), 0, sizeof(g_f407_diag));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(F407ClockMs);
    jf::DjiMotor::ResetRegistry();

    const bsp_usb_cfg_t ucfg = {nullptr, nullptr, nullptr};
    (void)bsp_usb_init(&ucfg);

    /* 板载绿灯 PWM（TIM5_CH2）。 */
    const bsp_pwm_cfg_t rgb_cfg = {
        BOARD_PWM_RGB_TIMER,
        BOARD_PWM_RGB_G_CHANNEL,
        0.001f,
        0.0f,
    };
    g_rgb_g = bsp_pwm_open(&rgb_cfg);

    /* 板载蜂鸣器（TIM4_CH3）：开机播一遍 DJI 三连升调后静音。 */
    jf::BuzzerConfig bcfg{};
    bcfg.timer_id = BOARD_PWM_BUZZER_TIMER;
    bcfg.channel = BOARD_PWM_BUZZER_CHANNEL;
    bcfg.clock_ms_fn = F407ClockMs;
    bcfg.default_loudness = 0.25f;
    if (g_buzzer.Init(bcfg) == BSP_OK) {
        (void)g_buzzer.Channel(jf::BuzzerLevel::Low).PlayScore(jf::tunes::kDjiBoot, 1u);
        g_f407_diag.buzzer_ok = 1u;
    }

    /* 板载 BMI088（SPI1）+ VQF。 */
    jf::Bmi088Config icfg{};
    icfg.spi_bus = BSP_SPI_1;
    icfg.acc_cs_pin = BOARD_PIN_IMU_ACC_CS;
    icfg.gyro_cs_pin = BOARD_PIN_IMU_GYRO_CS;
    if (g_bmi088.Init(icfg) == BSP_OK && g_vqf.Init(0.002f)) {
        g_f407_diag.bmi088_ok = 1u;
    }

    /* 遥控（USART3 DBUS）与 CAN1 测试电机只读注册（保持失能不出力）。 */
    jf::DbusConfig dcfg{};
    dcfg.port = BSP_UART_3;
    dcfg.daemon_timeout_ms = 100u;
    dcfg.daemon_group = 1u;
    (void)g_dbus.Init(dcfg);

    jf::DjiMotorConfig mcfg{};
    mcfg.bus = BSP_CAN_BUS_1;
    mcfg.motor_id = 1u;
    mcfg.type = jf::DjiMotorType::M3508;
    mcfg.gear_ratio = 19.0f;
    mcfg.daemon_timeout_ms = 100u;
    mcfg.daemon_group = 2u;
    (void)g_test_motor.Init(mcfg);

    (void)xTaskCreate(F407AppTask, "f407_app", 512u, nullptr, tskIDLE_PRIORITY + 2u, nullptr);
}
