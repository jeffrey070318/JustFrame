/**
 * @file joystick.hpp
 * @brief 模拟 ADC 摇杆通道驱动（4 点滑动平均滤波、中心校准、死区去偏与 [-1.0, 1.0] 归一化）。
 */

#pragma once

#include <cstdint>
#include "bsp_adc.h"

namespace jf {

/* adc.unit != 0 时 Init 自动调用 bsp_adc_open 绑定硬件 ADC 通道。 */
struct JoystickAxisConfig {
    uint16_t raw_min{0u};
    uint16_t raw_center{2048u};
    uint16_t raw_max{4095u};
    uint16_t deadband{0u};
    bool invert{false};
    bsp_adc_cfg_t adc{};
};

class JoystickAxis {
public:
    JoystickAxis() noexcept = default;

    bool Init(const JoystickAxisConfig &cfg) noexcept;

    /* 喂入一次原始 ADC 采样值，返回归一化结果 [-1.0, 1.0]。 */
    float Update(uint16_t raw_adc) noexcept;

    /* 阻塞读取已绑定 ADC 通道并更新滤波输出，成功返回 true。 */
    bool ReadUpdate(float *norm_out = nullptr) noexcept;

    float Value() const noexcept { return norm_val_; }

private:
    JoystickAxisConfig cfg_{};
    bsp_adc_dev_t *adc_{nullptr};
    uint16_t hist_[4]{};
    uint8_t hist_count_{0u};
    uint8_t hist_idx_{0u};
    float norm_val_{0.0f};
    bool initialized_{false};
};

} // namespace jf
