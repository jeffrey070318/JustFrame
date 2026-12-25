/**
 * @file joystick.cpp
 * @brief 模拟 ADC 摇杆平滑滤波与死区归一化实现。
 */

#include "joystick.hpp"
#include "math_utils.hpp"

namespace jf {

bool JoystickAxis::Init(const JoystickAxisConfig &cfg) noexcept {
    if (cfg.raw_max <= cfg.raw_min ||
        cfg.raw_center < cfg.raw_min || cfg.raw_center > cfg.raw_max) {
        return false;
    }

    *this = JoystickAxis{};
    cfg_ = cfg;
    if (static_cast<unsigned>(cfg.adc.unit) != 0u) {
        adc_ = bsp_adc_open(&cfg.adc);
        if (adc_ == nullptr) {
            return false;
        }
    }
    initialized_ = true;
    return true;
}

float JoystickAxis::Update(uint16_t raw_adc) noexcept {
    if (!initialized_) {
        return 0.0f;
    }

    hist_[hist_idx_] = raw_adc;
    hist_idx_ = static_cast<uint8_t>((hist_idx_ + 1u) & 0x03u);
    if (hist_count_ < 4u) {
        hist_count_ += 1u;
    }

    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < hist_count_; ++i) {
        sum += hist_[i];
    }
    const float avg = static_cast<float>(sum) / static_cast<float>(hist_count_);

    const float delta = avg - static_cast<float>(cfg_.raw_center);
    const float db = static_cast<float>(cfg_.deadband);
    float norm = 0.0f;

    if (delta > db) {
        const float span = static_cast<float>(cfg_.raw_max - cfg_.raw_center) - db;
        norm = (span > 1.0f) ? ((delta - db) / span) : 1.0f;
    } else if (delta < -db) {
        const float span = static_cast<float>(cfg_.raw_center - cfg_.raw_min) - db;
        norm = (span > 1.0f) ? ((delta + db) / span) : -1.0f;
    }

    norm = Clamp(norm, -1.0f, 1.0f);
    if (cfg_.invert) {
        norm = -norm;
    }
    norm_val_ = norm;
    return norm;
}

bool JoystickAxis::ReadUpdate(float *norm_out) noexcept {
    uint16_t raw = 0u;
    if (!initialized_ || adc_ == nullptr || bsp_adc_read(adc_, &raw) != BSP_OK) {
        return false;
    }
    const float v = Update(raw);
    if (norm_out != nullptr) {
        *norm_out = v;
    }
    return true;
}

} // namespace jf
