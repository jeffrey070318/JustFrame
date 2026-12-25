/**
 * @file imu_sample.hpp
 * @brief 跨型号统一 IMU 样本契约与零堆多态基类接口（全部采用 SI 单位：m/s^2、rad/s、rad、℃）。
 */

#pragma once

#include <cstdint>

namespace jf {

struct ImuSample {
    float accel_m_s2[3]{0.0f, 0.0f, 0.0f};
    float gyro_rad_s[3]{0.0f, 0.0f, 0.0f};
    float euler_rad[3]{0.0f, 0.0f, 0.0f};  /* {roll, pitch, yaw} [rad] */
    float quat[4]{0.0f, 0.0f, 0.0f, 0.0f}; /* {w, x, y, z} */
    float temp_c{0.0f};
    uint64_t timestamp_us{0u};
    bool has_attitude{false};
    bool valid{false};
};

/* 零堆多态 IMU 基类，供姿态解算与控制模块统一持有。 */
class IImu {
public:
    virtual bool ReadSample(ImuSample &out) noexcept = 0;
    virtual bool IsOnline() const noexcept = 0;

protected:
    /* 禁止通过基类指针 delete，非虚保护析构避免固件拉入 operator delete。 */
    ~IImu() = default;
};

} // namespace jf
