/**
 * @file app_main.cpp
 * @brief 大疆 A 板（DJI_A_F427）参考模板节点：验证 bxCAN、UART(DMA/IT)、PWM、GPIO 与 Common C++17 底座。
 */

#include <cstdint>
#include <cstring>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
}

#include "daemon.hpp"
#include "dbus.hpp"
#include "dji_motor.hpp"
#include "event_bus.hpp"
#include "led.hpp"
#include "referee.hpp"
#include "topic_bus.hpp"

namespace {

struct F427Diag {
    uint32_t uptime_ms;
    uint8_t dbus_online;
    uint8_t referee_online;
    uint8_t motor_online;
};

jf::Led g_led;
bsp_pwm_dev_t *g_pwm_ch2 = nullptr;
jf::Dbus g_dbus;
jf::Referee g_referee;
jf::DjiMotor g_motor;

uint32_t F427ClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

volatile F427Diag g_f427_diag{};

namespace {

void F427AppTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u)); /* 100 Hz */

        const uint32_t now_ms = F427ClockMs();
        g_f427_diag.uptime_ms = now_ms;

        jf::Daemon::Poll();
        g_led.Update(now_ms);

        g_f427_diag.dbus_online = g_dbus.IsOnline() ? 1u : 0u;
        g_f427_diag.referee_online = g_referee.IsOnline() ? 1u : 0u;
        g_f427_diag.motor_online = g_motor.IsOnline() ? 1u : 0u;
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    std::memset(const_cast<F427Diag *>(&g_f427_diag), 0, sizeof(g_f427_diag));

    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(F427ClockMs);
    jf::DjiMotor::ResetRegistry();

    jf::LedConfig lcfg{};
    lcfg.pin = BOARD_PIN_OUT_PI0;
    lcfg.active_high = false;
    if (g_led.Init(lcfg) == BSP_OK) {
        (void)g_led.Blink(1u, 0u);
    }

    const bsp_pwm_cfg_t pcfg = {BOARD_PWM_TIMER, 2u, 0.02f, 0.05f};
    g_pwm_ch2 = bsp_pwm_open(&pcfg);
    (void)g_pwm_ch2;

    /* DBUS (USART1 RX DMA)、裁判系统 (UART7 RX+TX DMA)、CAN1 测试电机只读注册。 */
    jf::DbusConfig dcfg{};
    dcfg.port = BSP_UART_1;
    dcfg.daemon_timeout_ms = 100u;
    dcfg.daemon_group = 1u;
    (void)g_dbus.Init(dcfg);

    jf::RefereeConfig rcfg{};
    rcfg.port = BSP_UART_7;
    rcfg.daemon_timeout_ms = 200u;
    rcfg.daemon_group = 2u;
    (void)g_referee.Init(rcfg);

    jf::DjiMotorConfig mcfg{};
    mcfg.bus = BSP_CAN_BUS_1;
    mcfg.motor_id = 1u;
    mcfg.type = jf::DjiMotorType::M3508;
    mcfg.gear_ratio = 19.0f;
    mcfg.daemon_timeout_ms = 100u;
    mcfg.daemon_group = 3u;
    (void)g_motor.Init(mcfg);

    (void)xTaskCreate(F427AppTask, "f427_app", 512u, nullptr, tskIDLE_PRIORITY + 2u, nullptr);
}
