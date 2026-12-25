/**
 * @file stepper_28byj48.hpp
 * @brief 28BYJ-48 / ULN2003 四相步进电机纯驱动（基于 bsp_gpio，支持跨端口引脚、八拍半步/四拍全步与定时换相）。
 */

#pragma once

#include <cstdint>
#include "bsp_gpio.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint32_t kStepper28Byj48DefaultTickHz = 10000u;
inline constexpr uint16_t kStepper28Byj48MaxStepHz = 1400u;
inline constexpr uint16_t kStepper28Byj48DefaultTimeoutMs = 100u;

struct Stepper28Byj48Config {
    bsp_gpio_pin_t coil_pins[4]{
        BSP_GPIO_PIN_NONE, BSP_GPIO_PIN_NONE, BSP_GPIO_PIN_NONE, BSP_GPIO_PIN_NONE};
    uint32_t tick_hz{0u};         /* 定时中断调用频率 [Hz]，0 默认 10000 Hz（最低 1000 Hz） */
    uint16_t max_step_hz{0u};     /* 最高速度上限 [等效半步/s]，0 默认 1400 */
    uint16_t accel_hz_per_s{0u};  /* 步频斜率上限 [等效半步/s²]，0 表示立即切换 */
    uint16_t cmd_timeout_ms{0u};  /* 失联自动断电超时 [ms]，0 默认 100 ms */
    bool reverse{false};
    bool full_step{false};        /* false=八拍半步，true=四拍双相高力矩全步 */
};

class Stepper28Byj48 {
public:
    Stepper28Byj48() noexcept = default;
    Stepper28Byj48(const Stepper28Byj48 &) = delete;
    Stepper28Byj48 &operator=(const Stepper28Byj48 &) = delete;

    bsp_status_t Init(const Stepper28Byj48Config &cfg) noexcept;

    /* 设定目标步频（带方向，单位：等效半步/s）并重置指令超时计时；任务上下文调用。 */
    void SetSpeed(int16_t step_hz) noexcept;

    /* 立即停机并断电四相线圈（不经减速斜坡）。 */
    void Stop() noexcept;

    /* 原子读取逻辑前进方向累计等效半步数（4096 对应输出轴 1 圈）。 */
    int32_t GetSteps() const noexcept;

    /* 定时中断驱动入口（禁阻塞/延时/堆分配）：按 tick_hz 频率推进斜坡、超时保护与相位输出。 */
    void Tick() noexcept;

    bool Initialized() const noexcept { return initialized_; }

private:
    void WriteCoils(uint8_t mask) const noexcept;
    void RampStep() noexcept;

    Stepper28Byj48Config cfg_{};
    uint32_t timeout_ticks_{0u};
    uint16_t ticks_per_ms_{0u};
    uint16_t accel_per_ms_{0u};
    volatile int16_t target_speed_{0};
    volatile int16_t speed_{0};
    uint32_t accumulator_{0u};
    uint32_t command_age_{0u};
    volatile int32_t step_count_{0};
    uint16_t accel_div_{0u};
    uint8_t phase_{7u};
    bool initialized_{false};
};

} // namespace jf
