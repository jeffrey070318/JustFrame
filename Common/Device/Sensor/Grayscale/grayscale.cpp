/**
 * @file grayscale.cpp
 * @brief 模拟灰度传感器采样、迟滞判定与黑白校准实现。
 */

#include "grayscale.hpp"

namespace jf {

uint16_t Grayscale::Normalize(uint16_t raw) const noexcept {
    if (white_ref_ == black_ref_) {
        return is_black_ ? kGrayscaleLevelScale : 0u;
    }

    if (black_high_) {
        if (raw <= white_ref_) {
            return 0u;
        }
        if (raw >= black_ref_) {
            return kGrayscaleLevelScale;
        }
        return static_cast<uint16_t>((static_cast<uint32_t>(raw - white_ref_) *
                                      kGrayscaleLevelScale) /
                                     static_cast<uint32_t>(black_ref_ - white_ref_));
    }

    if (raw >= white_ref_) {
        return 0u;
    }
    if (raw <= black_ref_) {
        return kGrayscaleLevelScale;
    }
    return static_cast<uint16_t>((static_cast<uint32_t>(white_ref_ - raw) *
                                  kGrayscaleLevelScale) /
                                 static_cast<uint32_t>(white_ref_ - black_ref_));
}

bsp_status_t Grayscale::Init(const GrayscaleConfig &cfg) noexcept {
    if (cfg.threshold > kGrayscaleAdcMax || cfg.hysteresis > cfg.threshold ||
        cfg.hysteresis > static_cast<uint16_t>(kGrayscaleAdcMax - cfg.threshold)) {
        return BSP_ERR_INVALID_ARG;
    }

    bsp_adc_dev_t *adc = bsp_adc_open(&cfg.adc);
    if (adc == nullptr) {
        return BSP_ERR_IO;
    }

    adc_ = adc;
    raw_ = 0u;
    threshold_ = cfg.threshold;
    hysteresis_ = cfg.hysteresis;
    white_ref_ = 0u;
    black_ref_ = 0u;
    blackness_ = 0u;
    black_high_ = cfg.black_high;
    is_black_ = false;
    valid_ = false;
    initialized_ = true;
    return BSP_OK;
}

bool Grayscale::ReadRaw() noexcept {
    if (!initialized_) {
        return false;
    }

    valid_ = (bsp_adc_read(adc_, &raw_) == BSP_OK);
    return valid_;
}

bool Grayscale::Read() noexcept {
    if (!ReadRaw()) {
        return false;
    }

    const uint16_t low = static_cast<uint16_t>(threshold_ - hysteresis_);
    const uint16_t high = static_cast<uint16_t>(threshold_ + hysteresis_);
    if (raw_ >= high) {
        is_black_ = black_high_;
        blackness_ = Normalize(raw_);
        return true;
    }
    if (raw_ <= low) {
        is_black_ = !black_high_;
    }

    blackness_ = Normalize(raw_);
    return true;
}

bool Grayscale::Calibrate(uint16_t white_raw, uint16_t black_raw) noexcept {
    if (!initialized_ || white_raw > kGrayscaleAdcMax || black_raw > kGrayscaleAdcMax) {
        return false;
    }

    const uint16_t span = (white_raw > black_raw)
                              ? static_cast<uint16_t>(white_raw - black_raw)
                              : static_cast<uint16_t>(black_raw - white_raw);
    if (span < kGrayscaleMinSpan) {
        return false;
    }

    white_ref_ = white_raw;
    black_ref_ = black_raw;
    threshold_ = static_cast<uint16_t>(
        (static_cast<uint32_t>(white_raw) + static_cast<uint32_t>(black_raw)) / 2u);
    black_high_ = (black_raw > white_raw);

    /* 限制迟滞不超过黑白跨度的 1/8，避免掩盖实测黑白差值。 */
    const uint16_t max_hyst = static_cast<uint16_t>(span / 8u);
    if (hysteresis_ > max_hyst) {
        hysteresis_ = max_hyst;
    }

    is_black_ = false;
    blackness_ = 0u;
    return true;
}

} // namespace jf
