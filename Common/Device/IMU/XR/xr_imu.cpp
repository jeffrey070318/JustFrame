/**
 * @file xr_imu.cpp
 * @brief XRobot IMU 经典 CAN 21 bit 位流解包、配对一致性检查与状态快照实现。
 */

#include "xr_imu.hpp"

#include <cmath>
#include <cstddef>

#include "bitstream.hpp"
#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_XR_IMU_LOCK()   taskENTER_CRITICAL()
#define JF_XR_IMU_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_XR_IMU_LOCK()   ((void)0)
#define JF_XR_IMU_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr uint32_t kXrImuEnc21Max = (1u << 21) - 1u;

/* 三路 21 bit 连续排布于 64 bit 小端整数（bit 0..20、21..41、42..62），按位拆包屏蔽编译器位域布局差异。 */
void Unpack3(const uint8_t data[8], uint32_t field[3]) noexcept {
    const uint64_t packed = BitstreamBytesToU64(data);
    field[0] = static_cast<uint32_t>(packed & kXrImuEnc21Max);
    field[1] = static_cast<uint32_t>((packed >> 21) & kXrImuEnc21Max);
    field[2] = static_cast<uint32_t>((packed >> 42) & kXrImuEnc21Max);
}

float Decode21(uint32_t encoded, float min_val, float max_val) noexcept {
    const float norm =
        static_cast<float>(encoded & kXrImuEnc21Max) / static_cast<float>(kXrImuEnc21Max);
    return min_val + norm * (max_val - min_val);
}

uint32_t U32Diff(uint32_t a, uint32_t b) noexcept {
    const uint32_t d1 = static_cast<uint32_t>(a - b);
    const uint32_t d2 = static_cast<uint32_t>(b - a);
    return (d1 <= d2) ? d1 : d2;
}

uint32_t U32Earlier(uint32_t a, uint32_t b) noexcept {
    return (static_cast<uint32_t>(b - a) <= 0x7FFFFFFFu) ? a : b;
}

} // namespace

void XrImu::EncodeFrame3(const float value[3], float min_val, float max_val,
                         uint8_t out_data[8]) noexcept {
    if (value == nullptr || out_data == nullptr || !std::isfinite(min_val) ||
        !std::isfinite(max_val) || max_val <= min_val) {
        return;
    }

    const float inv_span = 1.0f / (max_val - min_val);
    uint64_t packed = 0u;
    for (uint8_t i = 0u; i < 3u; ++i) {
        float norm = std::isfinite(value[i]) ? ((value[i] - min_val) * inv_span) : 0.0f;
        if (norm < 0.0f) {
            norm = 0.0f;
        }
        if (norm > 1.0f) {
            norm = 1.0f;
        }
        const uint64_t encoded =
            static_cast<uint64_t>(norm * static_cast<float>(kXrImuEnc21Max) + 0.5f) &
            static_cast<uint64_t>(kXrImuEnc21Max);
        packed |= encoded << (21u * i);
    }
    BitstreamU64ToBytes(packed, out_data);
}

void XrImu::UpdatePair() noexcept {
    if (!state_.gyro_valid || !state_.euler_valid) {
        state_.valid = false;
        return;
    }

    const uint32_t skew = U32Diff(state_.gyro_rx_ms, state_.euler_rx_ms);
    if (cfg_.max_skew_ms > 0u && skew > cfg_.max_skew_ms) {
        state_.valid = false;
        return;
    }

    state_.last_rx_ms = U32Earlier(state_.gyro_rx_ms, state_.euler_rx_ms);
    state_.valid = true;
}

void XrImu::CanRxCb(const bsp_can_frame_t *frame, void *ctx) noexcept {
    if (ctx == nullptr || frame == nullptr || frame->len != 8u || frame->data == nullptr) {
        return;
    }
    static_cast<XrImu *>(ctx)->OnCanRx(*frame);
}

/* CAN 接收中断上下文执行，禁止阻塞；仅在配对有效时喂狗，防止单路欧拉角刷新过期角速度。 */
void XrImu::OnCanRx(const bsp_can_frame_t &frame) noexcept {
    const uint32_t now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (ParseFrame(frame.id, frame.data, now_ms) != XrImuFrame::None && state_.valid &&
        daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t XrImu::Init(const XrImuConfig &cfg) noexcept {
    if (cfg.bus >= BSP_CAN_BUS_MAX || cfg.gyro_id > 0x7FFu || cfg.euler_id > 0x7FFu) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint16_t gyro_id = (cfg.gyro_id != 0u) ? cfg.gyro_id : kXrImuDefaultGyroId;
    const uint16_t euler_id = (cfg.euler_id != 0u) ? cfg.euler_id : kXrImuDefaultEulerId;
    if (gyro_id == euler_id) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    cfg_.gyro_id = gyro_id;
    cfg_.euler_id = euler_id;
    gyro_can_ = nullptr;
    euler_can_ = nullptr;
    daemon_ = Daemon{};
    state_ = {};
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t gyro_cfg{};
    gyro_cfg.bus = cfg_.bus;
    gyro_cfg.tx_id = 0u;
    gyro_cfg.rx_id = cfg_.gyro_id;
    gyro_cfg.rx_mask = 0x7FFu;
    gyro_cfg.is_ext = false;
    gyro_cfg.is_fd = false;
    gyro_cfg.rx_cb = CanRxCb;
    gyro_cfg.ctx = this;

    gyro_can_ = bsp_can_register(&gyro_cfg);
    if (gyro_can_ == nullptr) {
        return BSP_ERR_IO;
    }

    bsp_can_dev_cfg_t euler_cfg{};
    euler_cfg.bus = cfg_.bus;
    euler_cfg.tx_id = 0u;
    euler_cfg.rx_id = cfg_.euler_id;
    euler_cfg.rx_mask = 0x7FFu;
    euler_cfg.is_ext = false;
    euler_cfg.is_fd = false;
    euler_cfg.rx_cb = CanRxCb;
    euler_cfg.ctx = this;

    euler_can_ = bsp_can_register(&euler_cfg);
    if (euler_can_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

XrImuFrame XrImu::ParseFrame(uint32_t can_id, const uint8_t data[8], uint32_t now_ms) noexcept {
    if (data == nullptr) {
        return XrImuFrame::None;
    }

    const uint16_t gyro_id = (cfg_.gyro_id != 0u) ? cfg_.gyro_id : kXrImuDefaultGyroId;
    const uint16_t euler_id = (cfg_.euler_id != 0u) ? cfg_.euler_id : kXrImuDefaultEulerId;

    uint32_t field[3]{};
    if (can_id == gyro_id) {
        /* 帧内顺序为 {gx, gy, gz}，量程 ±2000 deg/s，换算为 rad/s。 */
        const float max_rad_s = kXrImuGyroMaxDegS * kDegToRad;
        Unpack3(data, field);
        state_.gyro_rad_s[0] = Decode21(field[0], -max_rad_s, max_rad_s);
        state_.gyro_rad_s[1] = Decode21(field[1], -max_rad_s, max_rad_s);
        state_.gyro_rad_s[2] = Decode21(field[2], -max_rad_s, max_rad_s);
        state_.gyro_rx_ms = now_ms;
        state_.gyro_rx_count++;
        state_.rx_count++;
        state_.gyro_valid = true;
        UpdatePair();
        return XrImuFrame::Gyro;
    }

    if (can_id == euler_id) {
        /* 帧内顺序为 {pitch, roll, yaw}，量程 ±pi rad，按统一 {roll, pitch, yaw} 存放。 */
        Unpack3(data, field);
        state_.euler_rad[1] = Decode21(field[0], -kPi, kPi);
        state_.euler_rad[0] = Decode21(field[1], -kPi, kPi);
        state_.euler_rad[2] = Decode21(field[2], -kPi, kPi);
        state_.euler_rx_ms = now_ms;
        state_.euler_rx_count++;
        state_.rx_count++;
        state_.euler_valid = true;
        UpdatePair();
        return XrImuFrame::Euler;
    }

    return XrImuFrame::None;
}

void XrImu::GetState(XrImuState &out) const noexcept {
    JF_XR_IMU_LOCK();
    out = state_;
    JF_XR_IMU_UNLOCK();

    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
}

XrImuState XrImu::State() const noexcept {
    XrImuState out{};
    GetState(out);
    return out;
}

bool XrImu::ReadSample(ImuSample &out) noexcept {
    const XrImuState st = State();
    out = {};
    for (std::size_t i = 0u; i < 3u; ++i) {
        out.gyro_rad_s[i] = st.gyro_rad_s[i];
        out.euler_rad[i] = st.euler_rad[i];
    }
    out.timestamp_us = static_cast<uint64_t>(st.last_rx_ms) * 1000u;
    out.has_attitude = st.euler_valid;
    out.valid = st.valid;
    return st.valid;
}

bool XrImu::IsOnline() const noexcept {
    return State().online;
}

} // namespace jf
