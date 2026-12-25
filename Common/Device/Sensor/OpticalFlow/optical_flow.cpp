/**
 * @file optical_flow.cpp
 * @brief 优象光流（UPixels）全功能驱动实现。
 */

#include "optical_flow.hpp"
#include <cmath>
#include <cstring>
#include "crc.hpp"
#include "math_utils.hpp"

namespace jf {

void OpticalFlow::ProcessFrame(const uint8_t f[kOpticalFlowFrameLen]) noexcept {
    const int16_t fx =
        static_cast<int16_t>(static_cast<uint16_t>(f[2]) | (static_cast<uint16_t>(f[3]) << 8));
    const int16_t fy =
        static_cast<int16_t>(static_cast<uint16_t>(f[4]) | (static_cast<uint16_t>(f[5]) << 8));
    const uint16_t dt_us =
        static_cast<uint16_t>(static_cast<uint16_t>(f[6]) | (static_cast<uint16_t>(f[7]) << 8));
    const uint16_t tof_mm =
        static_cast<uint16_t>(static_cast<uint16_t>(f[8]) | (static_cast<uint16_t>(f[9]) << 8));
    const uint8_t tof_valid = f[10];
    const uint8_t quality = f[11];

    state_.raw_flow_x = fx;
    state_.raw_flow_y = fy;
    state_.integration_us = dt_us;
    state_.raw_tof_mm = tof_mm;
    state_.tof_valid = tof_valid;
    state_.quality = quality;

    const float dt_s = (dt_us > 0u) ? (static_cast<float>(dt_us) * 1e-6f) : 0.02f;

    /* ToF 斜距倾角投影修正：h = d_tof * cos(roll) * cos(pitch)。 */
    float height_m = cfg_.fixed_height_m;
    if (cfg_.use_tof_height && tof_valid != 0u && tof_mm > 0u) {
        const float tilt_cos =
            std::fmax(0.2f, std::cos(imu_roll_rad_) * std::cos(imu_pitch_rad_));
        height_m = (static_cast<float>(tof_mm) * 1e-3f) * tilt_cos;
    }
    state_.height_m = height_m;

    if (quality < cfg_.min_quality) {
        /* 坏帧时用上一帧机体系速度外推，降低短时丢纹理造成的里程跳变。 */
        state_.bad_frames += 1u;
        float vx_w = 0.0f;
        float vy_w = 0.0f;
        (void)Rotate2D(state_.vx_body_m_s, state_.vy_body_m_s, imu_yaw_rad_, vx_w, vy_w);
        state_.pos_x_m += vx_w * dt_s;
        state_.pos_y_m += vy_w * dt_s;
        return;
    }

    /* 扣除机身俯仰/横滚角速度产生的伪光流分量。 */
    const float ang_x = static_cast<float>(fx) * cfg_.scale_x - imu_gy_rad_s_ * dt_s;
    const float ang_y = static_cast<float>(fy) * cfg_.scale_y - imu_gx_rad_s_ * dt_s;

    float dx_body = ang_x * height_m;
    float dy_body = ang_y * height_m;
    if (std::fabs(dx_body) < cfg_.deadband_m) {
        dx_body = 0.0f;
    }
    if (std::fabs(dy_body) < cfg_.deadband_m) {
        dy_body = 0.0f;
    }

    state_.vx_body_m_s = dx_body / dt_s;
    state_.vy_body_m_s = dy_body / dt_s;

    float dx_w = 0.0f;
    float dy_w = 0.0f;
    (void)Rotate2D(dx_body, dy_body, imu_yaw_rad_, dx_w, dy_w);
    state_.pos_x_m += dx_w;
    state_.pos_y_m += dy_w;
    state_.ok_frames += 1u;
}

uint16_t OpticalFlow::FeedBytes(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t ok_cnt = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ == 0u && data[i] != 0xFEu) {
            continue;
        }
        if (rx_len_ == 1u && data[i] != 0x0Au) {
            rx_len_ = (data[i] == 0xFEu) ? 1u : 0u;
            continue;
        }

        rx_buf_[rx_len_++] = data[i];
        if (rx_len_ < kOpticalFlowFrameLen) {
            continue;
        }

        if (rx_buf_[0] == 0xFEu && rx_buf_[1] == 0x0Au && rx_buf_[13] == 0x55u &&
            ChecksumXor8(&rx_buf_[2], 10u) == rx_buf_[12]) {
            ProcessFrame(rx_buf_);
            rx_len_ = 0u;
            ok_cnt += 1u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < kOpticalFlowFrameLen && rx_buf_[shift] != 0xFEu) {
            shift += 1u;
        }
        const uint8_t rem = static_cast<uint8_t>(kOpticalFlowFrameLen - shift);
        if (rem > 0u) {
            std::memmove(rx_buf_, &rx_buf_[shift], rem);
        }
        rx_len_ = rem;
    }

    return ok_cnt;
}

void OpticalFlow::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr || data == nullptr) {
        return;
    }
    static_cast<OpticalFlow *>(ctx)->OnUartRx(data, len);
}

void OpticalFlow::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    if (FeedBytes(data, len) > 0u && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t OpticalFlow::Init(const OpticalFlowConfig &cfg) noexcept {
    cfg_ = cfg;
    uart_ = nullptr;
    daemon_ = Daemon{};
    state_ = {};
    imu_roll_rad_ = 0.0f;
    imu_pitch_rad_ = 0.0f;
    imu_yaw_rad_ = 0.0f;
    imu_gx_rad_s_ = 0.0f;
    imu_gy_rad_s_ = 0.0f;
    rx_len_ = 0u;
    initialized_ = false;

    if (cfg_.scale_x == 0.0f) {
        cfg_.scale_x = 1e-4f;
    }
    if (cfg_.scale_y == 0.0f) {
        cfg_.scale_y = 1e-4f;
    }
    if (cfg_.deadband_m == 0.0f) {
        cfg_.deadband_m = 1e-4f;
    }
    if (cfg_.min_quality == 0u) {
        cfg_.min_quality = 10u;
    }

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    if (cfg_.port != static_cast<bsp_uart_port_t>(0)) {
        bsp_uart_cfg_t ucfg{};
        ucfg.port = cfg_.port;
        ucfg.baudrate = (cfg_.baudrate > 0u) ? cfg_.baudrate : kOpticalFlowDefaultBaudrate;
        ucfg.data_bits = 8u;
        ucfg.parity = BSP_UART_PARITY_NONE;
        ucfg.stop_bits = BSP_UART_STOPBITS_1;
        ucfg.rx_cb = &OpticalFlow::UartRxThunk;
        ucfg.ctx = this;

        uart_ = bsp_uart_open(&ucfg);
        if (uart_ == nullptr) {
            return BSP_ERR_IO;
        }
    }

    initialized_ = true;
    return BSP_OK;
}

void OpticalFlow::ResetOdom(float x_m, float y_m) noexcept {
    state_.pos_x_m = std::isfinite(x_m) ? x_m : 0.0f;
    state_.pos_y_m = std::isfinite(y_m) ? y_m : 0.0f;
}

void OpticalFlow::SetImu(float roll_rad, float pitch_rad, float yaw_rad, float gx_rad_s,
                         float gy_rad_s) noexcept {
    imu_roll_rad_ = roll_rad;
    imu_pitch_rad_ = pitch_rad;
    imu_yaw_rad_ = yaw_rad;
    imu_gx_rad_s_ = gx_rad_s;
    imu_gy_rad_s_ = gy_rad_s;
}

OpticalFlowState OpticalFlow::State() const noexcept {
    OpticalFlowState out = state_;
    out.online = IsOnline();
    return out;
}

bool OpticalFlow::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.ok_frames > 0u);
}

} // namespace jf
