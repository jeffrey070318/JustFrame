/**
 * @file dm_imu.cpp
 * @brief 达妙 DM-IMU-L1 CAN 主动模式帧解码、配对一致性检查与状态快照实现。
 */

#include "dm_imu.hpp"

#include <cmath>
#include <cstddef>
#include <cstring>

#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_DM_IMU_LOCK()   taskENTER_CRITICAL()
#define JF_DM_IMU_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_DM_IMU_LOCK()   ((void)0)
#define JF_DM_IMU_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

uint16_t ReadLe16(const uint8_t *p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[1]) << 8) | p[0]);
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

float DmImu::Uint16ToFloat(uint16_t raw, float min_val, float max_val) noexcept {
    return static_cast<float>(raw) * (max_val - min_val) / 65535.0f + min_val;
}

uint16_t DmImu::FloatToUint16(float value, float min_val, float max_val) noexcept {
    if (!std::isfinite(value) || !std::isfinite(min_val) || !std::isfinite(max_val) ||
        max_val <= min_val || value <= min_val) {
        return 0u;
    }
    if (value >= max_val) {
        return 65535u;
    }
    return static_cast<uint16_t>((value - min_val) * 65535.0f / (max_val - min_val));
}

void DmImu::UpdatePair() noexcept {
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

void DmImu::CanRxCb(const bsp_can_frame_t *frame, void *ctx) noexcept {
    if (ctx == nullptr || frame == nullptr || frame->len != 8u || frame->data == nullptr) {
        return;
    }
    static_cast<DmImu *>(ctx)->OnCanRx(*frame);
}

/* CAN 接收中断上下文执行，禁止阻塞；仅在配对有效时喂狗，防止单路欧拉角刷新过期角速度。 */
void DmImu::OnCanRx(const bsp_can_frame_t &frame) noexcept {
    const uint32_t now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (ParseFrame(frame.data, now_ms) != DmImuFrame::None && state_.valid && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t DmImu::Init(const DmImuConfig &cfg) noexcept {
    if (cfg.bus >= BSP_CAN_BUS_MAX || cfg.tx_id > 0x7FFu || cfg.rx_id > 0x7FFu) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = {};
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t can_cfg{};
    can_cfg.bus = cfg_.bus;
    can_cfg.tx_id = cfg_.tx_id;
    can_cfg.rx_id = cfg_.rx_id;
    can_cfg.rx_mask = 0x7FFu;
    can_cfg.is_ext = false;
    can_cfg.is_fd = false;
    can_cfg.rx_cb = CanRxCb;
    can_cfg.ctx = this;

    can_dev_ = bsp_can_register(&can_cfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

DmImuFrame DmImu::ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept {
    if (data == nullptr) {
        return DmImuFrame::None;
    }

    if (data[0] == kDmImuTypeGyro) {
        /* 帧内顺序为 {gx, gy, gz}，量程 ±34.88 rad/s。 */
        state_.gyro_rad_s[0] =
            Uint16ToFloat(ReadLe16(data + 2u), -kDmImuGyroMaxRadS, kDmImuGyroMaxRadS);
        state_.gyro_rad_s[1] =
            Uint16ToFloat(ReadLe16(data + 4u), -kDmImuGyroMaxRadS, kDmImuGyroMaxRadS);
        state_.gyro_rad_s[2] =
            Uint16ToFloat(ReadLe16(data + 6u), -kDmImuGyroMaxRadS, kDmImuGyroMaxRadS);
        state_.gyro_rx_ms = now_ms;
        state_.gyro_rx_count++;
        state_.rx_count++;
        state_.gyro_valid = true;
        UpdatePair();
        return DmImuFrame::Gyro;
    }

    if (data[0] == kDmImuTypeEuler) {
        /* 帧内顺序为 {pitch, yaw, roll} [deg]，转 rad 后按统一 {roll, pitch, yaw} 存放。 */
        state_.euler_rad[1] =
            Uint16ToFloat(ReadLe16(data + 2u), -kDmImuPitchMaxDeg, kDmImuPitchMaxDeg) * kDegToRad;
        state_.euler_rad[2] =
            Uint16ToFloat(ReadLe16(data + 4u), -kDmImuYawMaxDeg, kDmImuYawMaxDeg) * kDegToRad;
        state_.euler_rad[0] =
            Uint16ToFloat(ReadLe16(data + 6u), -kDmImuRollMaxDeg, kDmImuRollMaxDeg) * kDegToRad;
        state_.euler_rx_ms = now_ms;
        state_.euler_rx_count++;
        state_.rx_count++;
        state_.euler_valid = true;
        UpdatePair();
        return DmImuFrame::Euler;
    }

    return DmImuFrame::None;
}

void DmImu::GetState(DmImuState &out) const noexcept {
    JF_DM_IMU_LOCK();
    out = state_;
    JF_DM_IMU_UNLOCK();

    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
}

DmImuState DmImu::State() const noexcept {
    DmImuState out{};
    GetState(out);
    return out;
}

bool DmImu::ReadSample(ImuSample &out) noexcept {
    const DmImuState st = State();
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

bool DmImu::IsOnline() const noexcept {
    return State().online;
}

} // namespace jf
