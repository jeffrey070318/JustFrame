/**
 * @file flu_imu.hpp
 * @brief FLU 抬头为正坐标系惯导适配器（基于 jf::Hipnuc，保持与现役实车一致的欧拉角与角速度符号）。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "hipnuc.hpp"
#include "math_utils.hpp"
#include "robot_topics.hpp"

namespace bi {

struct FluImuConfig {
    bsp_uart_port_t port{BSP_UART_10};
    uint32_t baudrate{921600u};
    uint32_t daemon_timeout_ms{100u};
    jf::DaemonGroup daemon_group{1u};
    float local_gravity_m_s2{9.791f};
    bool swap_roll_pitch{false}; /* 底盘 HI05R2 安装轴互换：Roll=euler[1], Pitch=euler[0] */
    bool rotate_z_180{false};    /* 云台 HI04S2 绕 Z 轴旋转 180° */
};

class FluImu {
public:
    bsp_status_t Init(const FluImuConfig &cfg) noexcept {
        cfg_ = cfg;
        yaw_inited_ = false;
        yaw_zero_rad_ = 0.0f;
        last_yaw_rad_ = 0.0f;
        yaw_rounds_ = 0;
        last_rx_count_ = 0u;

        jf::HipnucConfig hcfg{};
        hcfg.port = cfg.port;
        hcfg.baudrate = cfg.baudrate;
        hcfg.daemon_timeout_ms = cfg.daemon_timeout_ms;
        hcfg.daemon_group = cfg.daemon_group;
        return hipnuc_.Init(hcfg);
    }

    /* FLU 抬头为正（pitch = asin(+R20)，绕 -Y 轴）精确欧拉角导数。 */
    static void ComputeFluEulerRates(float roll, float pitch, const float gyro[3],
                                     float &droll, float &dpitch, float &dyaw) noexcept {
        const float sr = std::sin(roll);
        const float cr = std::cos(roll);
        const float sp = std::sin(pitch);
        const float cp = std::cos(pitch);
        const float cp_safe = (std::fabs(cp) < 0.2f) ? (cp >= 0.0f ? 0.2f : -0.2f) : cp;
        const float proj = sr * gyro[1] + cr * gyro[2];
        droll = gyro[0] - (sp / cp_safe) * proj;
        dpitch = -cr * gyro[1] + sr * gyro[2];
        dyaw = proj / cp_safe;
    }

    bool Poll(ImuFrame &out, uint32_t now_ms) noexcept {
        const jf::HipnucState st = hipnuc_.State();
        if (!st.valid || !st.online) {
            out.valid = false;
            return false;
        }

        const float g_scale = cfg_.local_gravity_m_s2 / 9.80665f;
        float ax = st.accel_m_s2[0] * g_scale;
        float ay = st.accel_m_s2[1] * g_scale;
        const float az = st.accel_m_s2[2] * g_scale;
        float gx = st.gyro_rad_s[0];
        float gy = st.gyro_rad_s[1];
        const float gz = st.gyro_rad_s[2];
        float roll = cfg_.swap_roll_pitch ? st.euler_rad[1] : st.euler_rad[0];
        float pitch = cfg_.swap_roll_pitch ? st.euler_rad[0] : st.euler_rad[1];
        float yaw = st.euler_rad[2];

        if (cfg_.rotate_z_180) {
            ax = -ax;
            ay = -ay;
            gx = -gx;
            gy = -gy;
            roll = -roll;
            pitch = -pitch;
            yaw = jf::WrapRad(yaw + jf::kPi);
        }

        if (!yaw_inited_) {
            yaw_zero_rad_ = cfg_.rotate_z_180 ? yaw : 0.0f;
            last_yaw_rad_ = jf::WrapRad(yaw - yaw_zero_rad_);
            yaw_rounds_ = 0;
            yaw_inited_ = true;
        }

        const float yaw_rel = jf::WrapRad(yaw - yaw_zero_rad_);
        const float dy = yaw_rel - last_yaw_rad_;
        if (dy > jf::kPi) {
            yaw_rounds_ -= 1;
        } else if (dy < -jf::kPi) {
            yaw_rounds_ += 1;
        }
        last_yaw_rad_ = yaw_rel;

        out.roll_rad = roll;
        out.pitch_rad = pitch;
        out.yaw_rad = yaw_rel;
        out.yaw_total_rad = static_cast<float>(yaw_rounds_) * jf::kTwoPi + yaw_rel;
        out.gyro_rad_s[0] = gx;
        out.gyro_rad_s[1] = gy;
        out.gyro_rad_s[2] = gz;
        out.accel_m_s2[0] = ax;
        out.accel_m_s2[1] = ay;
        out.accel_m_s2[2] = az;
        ComputeFluEulerRates(roll, pitch, out.gyro_rad_s,
                             out.droll_rad_s, out.dpitch_rad_s, out.dyaw_rad_s);
        for (int i = 0; i < 4; ++i) {
            out.quat[i] = st.quat[i];
        }
        out.main_status = st.main_status;
        out.converged = (st.main_status & jf::kHipnucStatusAttConv) != 0u && st.quat_valid;
        out.seq = st.rx_count;
        out.timestamp_ms = (st.last_rx_ms != 0u) ? st.last_rx_ms : now_ms;
        out.valid = true;
        last_rx_count_ = st.rx_count;
        return true;
    }

    bool IsOnline() const noexcept { return hipnuc_.IsOnline(); }

private:
    FluImuConfig cfg_{};
    jf::Hipnuc hipnuc_{};
    bool yaw_inited_{false};
    float yaw_zero_rad_{0.0f};
    float last_yaw_rad_{0.0f};
    int32_t yaw_rounds_{0};
    uint32_t last_rx_count_{0u};
};

} // namespace bi
