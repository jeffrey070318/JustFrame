/**
 * @file emberprobe_view.hpp
 * @brief EmberProbe Live Watch 遥测观测结构体（零堆全局静态变量，供调试器 100 Hz 实时采样）。
 */

#pragma once

#include <cstdint>

namespace bi {

struct EmberProbeChassisView {
    uint32_t timestamp_ms{0u};
    uint8_t power{0u};
    uint8_t mode{0u};
    uint8_t work_mode{0u};
    uint8_t offline_mask{0u};
    float pitch_rad{0.0f};
    float roll_rad{0.0f};
    float yaw_rate_rad_s{0.0f};
    float vel_m_s{0.0f};
    float leg_len_r_m{0.0f};
    float leg_len_l_m{0.0f};
    float theta_r_rad{0.0f};
    float theta_l_rad{0.0f};
    float fn_r_n{0.0f};
    float fn_l_n{0.0f};
    uint8_t take_off_r{0u};
    uint8_t take_off_l{0u};
    float cap_energy_ratio{0.0f};
    float ref_power_limit_w{0.0f};
};

struct EmberProbeGimbalView {
    uint32_t timestamp_ms{0u};
    float yaw_enc_rad{0.0f};
    float pitch_enc_rad{0.0f};
    float yaw_imu_rad{0.0f};
    float pitch_imu_rad{0.0f};
    float yaw_target_rad{0.0f};
    float pitch_target_rad{0.0f};
    uint8_t friction_ready{0u};
    uint8_t firing{0u};
    uint8_t vision_tracking{0u};
    uint8_t sysid_state{0u};
    float sysid_j{0.0f};
    float sysid_b{0.0f};
};

} // namespace bi
