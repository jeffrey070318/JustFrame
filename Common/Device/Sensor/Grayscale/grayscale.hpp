/**
 * @file grayscale.hpp
 * @brief 通用模拟灰度传感器驱动（基于 bsp_adc），支持迟滞黑白判定、归一化黑度与现场黑白校准。
 */

#pragma once

#include <cstdint>
#include "bsp_adc.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint16_t kGrayscaleAdcMax = 4095u;
inline constexpr uint16_t kGrayscaleMinSpan = 120u;
inline constexpr uint16_t kGrayscaleLevelScale = 1000u; /* 归一化黑度量程：0 为白底，1000 为黑线 */

struct GrayscaleConfig {
    bsp_adc_cfg_t adc{BSP_ADC_1, 0u, 0u, 0u};
    uint16_t threshold{2048u};
    uint16_t hysteresis{0u};
    bool black_high{true}; /* true=黑线 ADC 值高于白底，false=黑线低于白底 */
};

class Grayscale {
public:
    Grayscale() noexcept = default;

    bsp_status_t Init(const GrayscaleConfig &cfg) noexcept;

    /* 仅采样刷新 raw 与 valid，不更新黑白判定与归一化黑度（适用于校准采点）。 */
    bool ReadRaw() noexcept;

    /* 采样并更新迟滞黑白判定 is_black 与归一化黑度 blackness。 */
    bool Read() noexcept;

    /* 现场黑白校准：黑白差值不足 kGrayscaleMinSpan 时拒绝；成功同步更新阈值、极性与参考点。 */
    bool Calibrate(uint16_t white_raw, uint16_t black_raw) noexcept;

    uint16_t Raw() const noexcept { return raw_; }
    uint16_t Threshold() const noexcept { return threshold_; }
    uint16_t Hysteresis() const noexcept { return hysteresis_; }
    uint16_t WhiteRef() const noexcept { return white_ref_; }
    uint16_t BlackRef() const noexcept { return black_ref_; }
    uint16_t Blackness() const noexcept { return blackness_; }
    bool BlackHigh() const noexcept { return black_high_; }
    bool IsBlack() const noexcept { return is_black_; }
    bool Valid() const noexcept { return valid_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    uint16_t Normalize(uint16_t raw) const noexcept;

    bsp_adc_dev_t *adc_{nullptr};
    uint16_t raw_{0u};
    uint16_t threshold_{0u};
    uint16_t hysteresis_{0u};
    uint16_t white_ref_{0u};
    uint16_t black_ref_{0u};
    uint16_t blackness_{0u};
    bool black_high_{true};
    bool is_black_{false};
    bool valid_{false};
    bool initialized_{false};
};

} // namespace jf
