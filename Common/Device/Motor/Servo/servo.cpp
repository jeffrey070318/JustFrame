/**
 * @file servo.cpp
 * @brief PWM 与 0x55 0x55 串口总线舵机驱动实现。
 */

#include "servo.hpp"
#include <cmath>
#include "math_utils.hpp"

namespace jf {

namespace {

uint8_t BusChecksum(const uint8_t *buf, std::size_t len) noexcept {
    uint32_t sum = 0u;
    for (std::size_t i = 2u; i < len; ++i) {
        sum += buf[i];
    }
    return static_cast<uint8_t>(~(sum & 0xFFu));
}

} // namespace

uint16_t Servo::BusPackMove(uint8_t id, uint16_t pos_0_1000, uint16_t time_ms, uint8_t *out_buf,
                            std::size_t out_cap) noexcept {
    if (out_buf == nullptr || out_cap < 10u) {
        return 0u;
    }
    if (pos_0_1000 > 1000u) {
        pos_0_1000 = 1000u;
    }

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 7u; /* 长度 = 参数(4) + 3 */
    out_buf[4] = 1u; /* SERVO_MOVE_TIME_WRITE */
    out_buf[5] = static_cast<uint8_t>(pos_0_1000 & 0xFFu);
    out_buf[6] = static_cast<uint8_t>(pos_0_1000 >> 8);
    out_buf[7] = static_cast<uint8_t>(time_ms & 0xFFu);
    out_buf[8] = static_cast<uint8_t>(time_ms >> 8);
    out_buf[9] = BusChecksum(out_buf, 9u);
    return 10u;
}

uint16_t Servo::BusPackUnload(uint8_t id, uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || out_cap < 7u) {
        return 0u;
    }

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 4u;
    out_buf[4] = 31u; /* SERVO_LOAD_OR_UNLOAD_WRITE */
    out_buf[5] = 0u;
    out_buf[6] = BusChecksum(out_buf, 6u);
    return 7u;
}

uint16_t Servo::BusPackReadPos(uint8_t id, uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || out_cap < 6u) {
        return 0u;
    }

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 3u;
    out_buf[4] = 28u; /* SERVO_POS_READ */
    out_buf[5] = BusChecksum(out_buf, 5u);
    return 6u;
}

bool Servo::BusParsePosResp(const uint8_t *frame, std::size_t len, uint8_t expected_id,
                            uint16_t *pos_out) noexcept {
    if (frame == nullptr || pos_out == nullptr || len < 8u) {
        return false;
    }
    if (frame[0] != 0x55u || frame[1] != 0x55u || frame[2] != expected_id || frame[3] != 5u ||
        frame[4] != 28u) {
        return false;
    }
    if (BusChecksum(frame, 7u) != frame[7]) {
        return false;
    }

    *pos_out = static_cast<uint16_t>(frame[5]) | (static_cast<uint16_t>(frame[6]) << 8);
    return true;
}

bsp_status_t Servo::Init(const ServoConfig &cfg) noexcept {
    cfg_ = cfg;
    pwm_ = nullptr;
    target_deg_ = 0.0f;
    target_speed_ = 0.0f;
    initialized_ = false;

    if (cfg_.period_s <= 0.0f) {
        cfg_.period_s = 0.020f;
    }
    if (cfg_.min_pulse_s <= 0.0f) {
        cfg_.min_pulse_s = (cfg.mode == ServoMode::Pwm360) ? 0.0010f : 0.0005f;
    }
    if (cfg_.max_pulse_s <= cfg_.min_pulse_s) {
        cfg_.max_pulse_s = (cfg.mode == ServoMode::Pwm360) ? 0.0020f : 0.0025f;
    }
    if (cfg_.max_angle_deg <= 0.0f) {
        cfg_.max_angle_deg = (cfg.mode == ServoMode::UartBus) ? 240.0f : 180.0f;
    }

    if (cfg.mode == ServoMode::UartBus) {
        if (cfg.uart == nullptr) {
            return BSP_ERR_INVALID_ARG;
        }
        initialized_ = true;
        return BSP_OK;
    }

    bsp_pwm_cfg_t pcfg = cfg.pwm;
    pcfg.period_s = cfg_.period_s;
    pcfg.duty_ratio = 0.0f;
    pwm_ = bsp_pwm_open(&pcfg);
    if (pwm_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Servo::SetAngle(float angle_deg, uint16_t time_ms) noexcept {
    if (!initialized_ || !std::isfinite(angle_deg)) {
        return BSP_ERR_INVALID_ARG;
    }

    const float clamped = Clamp(angle_deg, 0.0f, cfg_.max_angle_deg);
    target_deg_ = clamped;

    if (cfg_.mode == ServoMode::UartBus) {
        const auto pos = static_cast<uint16_t>(std::lrintf((clamped / cfg_.max_angle_deg) * 1000.0f));
        uint8_t buf[10]{};
        const uint16_t len = BusPackMove(cfg_.bus_id, pos, time_ms, buf, sizeof(buf));
        return bsp_uart_send(cfg_.uart, buf, len, BSP_UART_TX_BLOCKING);
    }

    if (cfg_.mode != ServoMode::PwmPos) {
        return BSP_ERR_UNSUPPORTED;
    }

    const float ratio = clamped / cfg_.max_angle_deg;
    const float pulse_s = Lerp(cfg_.min_pulse_s, cfg_.max_pulse_s, ratio);
    return bsp_pwm_set_duty(pwm_, pulse_s / cfg_.period_s);
}

bsp_status_t Servo::SetSpeed(float speed_norm) noexcept {
    if (!initialized_ || !std::isfinite(speed_norm)) {
        return BSP_ERR_INVALID_ARG;
    }
    if (cfg_.mode != ServoMode::Pwm360) {
        return BSP_ERR_UNSUPPORTED;
    }

    const float s = Clamp(speed_norm, -1.0f, 1.0f);
    target_speed_ = s;
    const float pulse_s = Lerp(cfg_.min_pulse_s, cfg_.max_pulse_s, 0.5f * (s + 1.0f));
    return bsp_pwm_set_duty(pwm_, pulse_s / cfg_.period_s);
}

bsp_status_t Servo::Release() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    if (cfg_.mode == ServoMode::UartBus) {
        uint8_t buf[7]{};
        const uint16_t len = BusPackUnload(cfg_.bus_id, buf, sizeof(buf));
        return bsp_uart_send(cfg_.uart, buf, len, BSP_UART_TX_BLOCKING);
    }

    return bsp_pwm_set_duty(pwm_, 0.0f);
}

} // namespace jf
