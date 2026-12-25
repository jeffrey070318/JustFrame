/**
 * @file servo.hpp
 * @brief 通用舵机驱动：支持 PWM 180° 位置舵机、PWM 360° 连续调速舵机与 0x55 0x55 串口总线舵机。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_pwm.h"
#include "bsp_status.h"
#include "bsp_uart.h"

namespace jf {

enum class ServoMode : uint8_t {
    PwmPos = 0u, /* 位置型 PWM 舵机（默认 50 Hz，500..2500 us 映射 0..max_angle_deg） */
    Pwm360,      /* 360° 连续旋转 PWM 舵机（[-1, 1] 映射 min..max 脉宽，0 居中停转） */
    UartBus      /* 幻尔/LewanSoul 0x55 0x55 串口总线舵机 */
};

struct ServoConfig {
    ServoMode mode{ServoMode::PwmPos};
    /* PWM 模式参数（0 值采用对应模式的默认脉宽/周期/行程）。 */
    bsp_pwm_cfg_t pwm{};
    float period_s{0.0f};      /* PWM 周期 [s]，0 默认 0.020 s */
    float min_pulse_s{0.0f};   /* 最小脉宽 [s]，0 默认 0.0005 s（360° 为 0.0010 s） */
    float max_pulse_s{0.0f};   /* 最大脉宽 [s]，<=min 默认 0.0025 s（360° 为 0.0020 s） */
    float max_angle_deg{0.0f}; /* 最大行程 [deg]，0 默认 180°（总线舵机 240°） */
    /* 串口总线模式参数。 */
    bsp_uart_dev_t *uart{nullptr}; /* 允许多个总线舵机共享同一已打开串口 */
    uint8_t bus_id{0u};            /* 总线舵机 ID（0..253，0xFE 广播） */
};

class Servo {
public:
    Servo() noexcept = default;
    Servo(const Servo &) = delete;
    Servo &operator=(const Servo &) = delete;

    /* 0x55 0x55 串口总线舵机纯帧编解码工具（返回帧字节数，缓冲不足返回 0）。 */
    static uint16_t BusPackMove(uint8_t id, uint16_t pos_0_1000, uint16_t time_ms,
                                uint8_t *out_buf, std::size_t out_cap) noexcept;
    static uint16_t BusPackUnload(uint8_t id, uint8_t *out_buf, std::size_t out_cap) noexcept;
    static uint16_t BusPackReadPos(uint8_t id, uint8_t *out_buf, std::size_t out_cap) noexcept;
    static bool BusParsePosResp(const uint8_t *frame, std::size_t len, uint8_t expected_id,
                                uint16_t *pos_out) noexcept;

    bsp_status_t Init(const ServoConfig &cfg) noexcept;

    /* PWM 位置舵机设角 [0 .. max_angle_deg]；总线舵机设角并指定运行时间 time_ms [ms]。 */
    bsp_status_t SetAngle(float angle_deg, uint16_t time_ms = 0u) noexcept;

    /* 360° 连续旋转 PWM 舵机调速，speed_norm 范围 [-1.0, 1.0]，0 为中停。 */
    bsp_status_t SetSpeed(float speed_norm) noexcept;

    /* 释放力矩（PWM 置 0 占空比；总线舵机发送卸力指令）。 */
    bsp_status_t Release() noexcept;

    float TargetDeg() const noexcept { return target_deg_; }
    float TargetSpeed() const noexcept { return target_speed_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    ServoConfig cfg_{};
    bsp_pwm_dev_t *pwm_{nullptr};
    float target_deg_{0.0f};
    float target_speed_{0.0f};
    bool initialized_{false};
};

} // namespace jf
