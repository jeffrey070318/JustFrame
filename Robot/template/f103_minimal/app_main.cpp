/**
 * @file app_main.cpp
 * @brief STM32F103C8T6 最小参考节点，验证 LED、Key、Grayscale 与 Stepper28Byj48 C++17 全链路接入。
 */

#include <cstddef>
#include <cstdint>

extern "C" {
#include "board_cfg.h"
#include "bsp_adc.h"
#include "bsp_dwt.h"
#include "bsp_tim.h"
#include "cmsis_os.h"
}

#include "grayscale.hpp"
#include "key.hpp"
#include "led.hpp"
#include "stepper_28byj48.hpp"

namespace {

jf::Led g_led;
jf::Key g_key;
jf::Grayscale g_gray;
jf::Stepper28Byj48 g_motor;

uint32_t F103ClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

void F103MotorTimCb(void *) noexcept {
    g_motor.Tick();
}

void F103AppTask(void const *) {
    uint32_t prev_wake = osKernelSysTick();
    uint8_t blink = 1u;

    for (;;) {
        osDelayUntil(&prev_wake, 10u);
        const uint32_t now_ms = F103ClockMs();

        if (g_key.Scan(now_ms) == jf::KeyEvent::Click) {
            blink = static_cast<uint8_t>((blink % 3u) + 1u);
            (void)g_led.Blink(blink, now_ms);
        }
        (void)g_gray.Read();
        g_led.Update(now_ms);
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    (void)bsp_adc_calibrate(BSP_ADC_1);

    jf::LedConfig lcfg{};
    lcfg.pin = BOARD_PIN_LED;
    lcfg.active_high = false;
    (void)g_led.Init(lcfg);
    (void)g_led.Blink(1u, 0u);

    jf::KeyConfig kcfg{};
    kcfg.pin = BSP_PIN(A, 0);
    kcfg.active_high = false;
    kcfg.debounce_ms = 20u;
    (void)g_key.Init(kcfg);

    jf::GrayscaleConfig gcfg{};
    gcfg.adc = {BSP_ADC_1, 2u, 1u, 2u};
    gcfg.threshold = 2000u;
    gcfg.hysteresis = 100u;
    gcfg.black_high = true;
    (void)g_gray.Init(gcfg);

    jf::Stepper28Byj48Config mcfg{};
    mcfg.coil_pins[0] = BSP_PIN(B, 12);
    mcfg.coil_pins[1] = BSP_PIN(B, 13);
    mcfg.coil_pins[2] = BSP_PIN(B, 14);
    mcfg.coil_pins[3] = BSP_PIN(B, 15);
    mcfg.tick_hz = 10000u;
    mcfg.max_step_hz = 1400u;
    mcfg.accel_hz_per_s = 2000u;
    mcfg.cmd_timeout_ms = 100u;
    mcfg.reverse = false;
    mcfg.full_step = false;
    if (g_motor.Init(mcfg) == BSP_OK) {
        (void)bsp_tim_start_it(2u, 10000u, F103MotorTimCb, nullptr);
    }

    static char kTaskName[] = "f103_app";
    const osThreadDef_t task_def = {kTaskName, F103AppTask, osPriorityNormal, 0, 192};
    (void)osThreadCreate(&task_def, nullptr);
}
