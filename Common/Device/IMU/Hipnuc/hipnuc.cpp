/**
 * @file hipnuc.cpp
 * @brief 超核 HI91 惯导流式同步、CRC16 校验与 SI 物理量解码实现。
 */

#include "hipnuc.hpp"

#include <cmath>
#include <cstring>

#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_HIPNUC_LOCK()   taskENTER_CRITICAL()
#define JF_HIPNUC_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_HIPNUC_LOCK()   ((void)0)
#define JF_HIPNUC_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr float kHipnucGravity = 9.80665f;

float ReadF32Le(const uint8_t *p) noexcept {
    float v = 0.0f;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

uint32_t ReadU32Le(const uint8_t *p) noexcept {
    uint32_t v = 0u;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

int16_t ReadI16Le(const uint8_t *p) noexcept {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

uint16_t Crc16Update(uint16_t crc, const uint8_t *data, std::size_t len) noexcept {
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000u) != 0u ? 0x1021u : 0u));
        }
    }
    return crc;
}

} // namespace

uint16_t Hipnuc::Crc16(const uint8_t *hdr4, const uint8_t *payload,
                       uint16_t payload_len) noexcept {
    uint16_t crc = 0x0000u;
    if (hdr4 != nullptr) {
        crc = Crc16Update(crc, hdr4, 4u);
    }
    if (payload != nullptr && payload_len > 0u) {
        crc = Crc16Update(crc, payload, payload_len);
    }
    return crc;
}

bool Hipnuc::ParseHi91(const uint8_t *payload, uint16_t payload_len, uint32_t now_ms) noexcept {
    if (payload_len < kHipnucHi91Len || payload[0] != kHipnucTagHi91) {
        return false;
    }

    const float ax = ReadF32Le(payload + 12u) * kHipnucGravity;
    const float ay = ReadF32Le(payload + 16u) * kHipnucGravity;
    const float az = ReadF32Le(payload + 20u) * kHipnucGravity;
    const float gx = ReadF32Le(payload + 24u) * kDegToRad;
    const float gy = ReadF32Le(payload + 28u) * kDegToRad;
    const float gz = ReadF32Le(payload + 32u) * kDegToRad;
    const float roll = ReadF32Le(payload + 48u) * kDegToRad;
    const float pitch = ReadF32Le(payload + 52u) * kDegToRad;
    const float yaw = ReadF32Le(payload + 56u) * kDegToRad;

    const float qw = ReadF32Le(payload + 60u);
    const float qx = ReadF32Le(payload + 64u);
    const float qy = ReadF32Le(payload + 68u);
    const float qz = ReadF32Le(payload + 72u);

    if (!std::isfinite(ax + ay + az + gx + gy + gz + roll + pitch + yaw + qw + qx + qy + qz)) {
        return false;
    }

    const float q_norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    state_.main_status = static_cast<uint16_t>(payload[1]) |
                         static_cast<uint16_t>(static_cast<uint16_t>(payload[2]) << 8);
    state_.temp_c = static_cast<float>(static_cast<int8_t>(payload[3]));
    state_.imu_time_ms = ReadU32Le(payload + 8u);
    state_.accel_m_s2[0] = ax;
    state_.accel_m_s2[1] = ay;
    state_.accel_m_s2[2] = az;
    state_.gyro_rad_s[0] = gx;
    state_.gyro_rad_s[1] = gy;
    state_.gyro_rad_s[2] = gz;
    state_.euler_rad[0] = roll;
    state_.euler_rad[1] = pitch;
    state_.euler_rad[2] = yaw;
    state_.quat[0] = qw;
    state_.quat[1] = qx;
    state_.quat[2] = qy;
    state_.quat[3] = qz;
    state_.quat_valid = (q_norm_sq >= 0.25f && q_norm_sq <= 2.25f);
    state_.rx_count++;
    state_.last_rx_ms = now_ms;
    state_.valid = true;
    return true;
}

uint16_t Hipnuc::FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t valid_frames = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ >= kHipnucMaxFrameLen) {
            rx_len_ = 0u;
        }
        rx_buf_[rx_len_++] = data[i];

        while (rx_len_ > 0u &&
               (rx_buf_[0] != kHipnucSync0 || (rx_len_ >= 2u && rx_buf_[1] != kHipnucSync1))) {
            rx_len_--;
            if (rx_len_ > 0u) {
                std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
            }
        }

        if (rx_len_ < kHipnucHeaderLen) {
            continue;
        }

        const uint16_t payload_len =
            static_cast<uint16_t>(rx_buf_[2]) | (static_cast<uint16_t>(rx_buf_[3]) << 8);
        const uint32_t total_len = static_cast<uint32_t>(kHipnucHeaderLen) + payload_len;
        if (total_len > kHipnucMaxFrameLen) {
            rx_len_--;
            std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
            continue;
        }
        if (rx_len_ < total_len) {
            continue;
        }

        const uint16_t rx_crc =
            static_cast<uint16_t>(rx_buf_[4]) | (static_cast<uint16_t>(rx_buf_[5]) << 8);
        const uint16_t calc_crc = Crc16(rx_buf_, rx_buf_ + kHipnucHeaderLen, payload_len);
        if (rx_crc == calc_crc) {
            if (ParseHi91(rx_buf_ + kHipnucHeaderLen, payload_len, now_ms)) {
                valid_frames++;
            }
            rx_len_ = static_cast<uint16_t>(rx_len_ - total_len);
            if (rx_len_ > 0u) {
                std::memmove(rx_buf_, rx_buf_ + total_len, rx_len_);
            }
            continue;
        }

        rx_len_--;
        std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
    }
    return valid_frames;
}

void Hipnuc::UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr || data == nullptr) {
        return;
    }
    static_cast<Hipnuc *>(ctx)->OnUartRx(data, len);
}

/* 串口/DMA 中断上下文执行，禁止阻塞。 */
void Hipnuc::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    const uint32_t now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (FeedBytes(data, len, now_ms) > 0u && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t Hipnuc::Init(const HipnucConfig &cfg) noexcept {
    cfg_ = cfg;
    if (cfg_.baudrate == 0u) {
        cfg_.baudrate = 921600u;
    }
    uart_ = nullptr;
    daemon_ = Daemon{};
    state_ = {};
    rx_len_ = 0u;
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_uart_cfg_t ucfg{};
    ucfg.port = cfg_.port;
    ucfg.baudrate = cfg_.baudrate;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 256u;
    ucfg.rx_cb = UartRxCb;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

void Hipnuc::GetState(HipnucState &out) const noexcept {
    JF_HIPNUC_LOCK();
    out = state_;
    JF_HIPNUC_UNLOCK();

    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
}

HipnucState Hipnuc::State() const noexcept {
    HipnucState out{};
    GetState(out);
    return out;
}

bool Hipnuc::ReadSample(ImuSample &out) noexcept {
    const HipnucState st = State();
    out = {};
    for (std::size_t i = 0u; i < 3u; ++i) {
        out.accel_m_s2[i] = st.accel_m_s2[i];
        out.gyro_rad_s[i] = st.gyro_rad_s[i];
        out.euler_rad[i] = st.euler_rad[i];
    }
    for (std::size_t i = 0u; i < 4u; ++i) {
        out.quat[i] = st.quat[i];
    }
    out.temp_c = st.temp_c;
    out.timestamp_us = static_cast<uint64_t>(st.last_rx_ms) * 1000u;
    out.has_attitude = true;
    out.valid = st.valid;
    return st.valid;
}

bool Hipnuc::IsOnline() const noexcept {
    return State().online;
}

bool Hipnuc::ParseCanFrame(HipnucState &state, uint32_t can_id, uint8_t node_id,
                           const uint8_t data[8], uint32_t now_ms) noexcept {
    if (data == nullptr || can_id < node_id) {
        return false;
    }

    const uint32_t base = can_id - node_id;
    if (base == 0x180u) {
        for (uint8_t i = 0u; i < 3u; ++i) {
            state.accel_m_s2[i] =
                static_cast<float>(ReadI16Le(&data[i * 2u])) * 0.001f * kHipnucGravity;
        }
    } else if (base == 0x280u) {
        for (uint8_t i = 0u; i < 3u; ++i) {
            state.gyro_rad_s[i] = static_cast<float>(ReadI16Le(&data[i * 2u])) * 0.1f * kDegToRad;
        }
    } else if (base == 0x380u) {
        for (uint8_t i = 0u; i < 3u; ++i) {
            state.euler_rad[i] = static_cast<float>(ReadI16Le(&data[i * 2u])) * 0.01f * kDegToRad;
        }
    } else if (base == 0x480u) {
        for (uint8_t i = 0u; i < 4u; ++i) {
            state.quat[i] = static_cast<float>(ReadI16Le(&data[i * 2u])) * 0.0001f;
        }
    } else {
        return false;
    }

    state.rx_count += 1u;
    state.last_rx_ms = now_ms;
    state.valid = true;
    return true;
}

} // namespace jf
