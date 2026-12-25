/**
 * @file lpms.cpp
 * @brief LPMS LPBUS 帧流式同步、16 位累加和校验与 float32 传感数据解包实现。
 */

#include "lpms.hpp"

#include <cmath>
#include <cstring>

#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_LPMS_LOCK()   taskENTER_CRITICAL()
#define JF_LPMS_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_LPMS_LOCK()   ((void)0)
#define JF_LPMS_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr float kLpmsGravity = 9.80665f;

uint16_t ReadU16Le(const uint8_t *p) noexcept {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

float ReadF32Le(const uint8_t *p) noexcept {
    float v = 0.0f;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

uint16_t ComputeChecksum(const uint8_t *frame, uint16_t payload_len) noexcept {
    uint16_t sum = 0u;
    const uint16_t end = static_cast<uint16_t>(payload_len + kLpmsHeaderLen);
    for (uint16_t i = 1u; i < end; ++i) {
        sum = static_cast<uint16_t>(sum + frame[i]);
    }
    return sum;
}

} // namespace

uint16_t Lpms::BuildPacket(uint16_t device_id, uint16_t cmd, const uint8_t *payload,
                           uint16_t payload_len, uint8_t *out, std::size_t out_cap) noexcept {
    const std::size_t total = static_cast<std::size_t>(payload_len) + kLpmsOverheadLen;
    if (out == nullptr || total > kLpmsMaxFrameLen || out_cap < total ||
        (payload_len > 0u && payload == nullptr)) {
        return 0u;
    }

    out[0] = kLpmsSyncByte;
    out[1] = static_cast<uint8_t>(device_id & 0xFFu);
    out[2] = static_cast<uint8_t>(device_id >> 8);
    out[3] = static_cast<uint8_t>(cmd & 0xFFu);
    out[4] = static_cast<uint8_t>(cmd >> 8);
    out[5] = static_cast<uint8_t>(payload_len & 0xFFu);
    out[6] = static_cast<uint8_t>(payload_len >> 8);
    if (payload_len > 0u) {
        std::memcpy(out + 7u, payload, payload_len);
    }

    const uint16_t sum = ComputeChecksum(out, payload_len);
    out[7u + payload_len] = static_cast<uint8_t>(sum & 0xFFu);
    out[8u + payload_len] = static_cast<uint8_t>(sum >> 8);
    out[9u + payload_len] = kLpmsTail0;
    out[10u + payload_len] = kLpmsTail1;
    return static_cast<uint16_t>(total);
}

/* 解析标准 40 字节 float32 载荷：[timestamp(4), acc(12), gyro(12), euler(12)]。 */
bool Lpms::ParseData(const uint8_t *payload, uint16_t len, uint32_t now_ms) noexcept {
    if (len < 40u) {
        return false;
    }

    uint32_t ts = 0u;
    std::memcpy(&ts, payload, 4u);

    const float scale_ang = cfg_.angles_in_rad ? 1.0f : kDegToRad;
    const float ax = ReadF32Le(payload + 4u) * kLpmsGravity;
    const float ay = ReadF32Le(payload + 8u) * kLpmsGravity;
    const float az = ReadF32Le(payload + 12u) * kLpmsGravity;
    const float gx = ReadF32Le(payload + 16u) * scale_ang;
    const float gy = ReadF32Le(payload + 20u) * scale_ang;
    const float gz = ReadF32Le(payload + 24u) * scale_ang;
    const float roll = ReadF32Le(payload + 28u) * scale_ang;
    const float pitch = ReadF32Le(payload + 32u) * scale_ang;
    const float yaw = ReadF32Le(payload + 36u) * scale_ang;

    if (!std::isfinite(ax + ay + az + gx + gy + gz + roll + pitch + yaw)) {
        return false;
    }

    state_.imu_time_ms = ts;
    state_.accel_m_s2[0] = ax;
    state_.accel_m_s2[1] = ay;
    state_.accel_m_s2[2] = az;
    state_.gyro_rad_s[0] = gx;
    state_.gyro_rad_s[1] = gy;
    state_.gyro_rad_s[2] = gz;
    state_.euler_rad[0] = roll;
    state_.euler_rad[1] = pitch;
    state_.euler_rad[2] = yaw;
    state_.rx_count++;
    state_.last_rx_ms = now_ms;
    state_.valid = true;
    return true;
}

uint16_t Lpms::FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t valid_frames = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ == 0u && data[i] != kLpmsSyncByte) {
            continue;
        }
        if (rx_len_ >= kLpmsMaxFrameLen) {
            rx_len_ = 0u;
        }
        rx_buf_[rx_len_++] = data[i];

        while (rx_len_ >= kLpmsHeaderLen) {
            const uint16_t payload_len = ReadU16Le(rx_buf_ + 5u);
            const uint32_t total = static_cast<uint32_t>(payload_len) + kLpmsOverheadLen;
            uint16_t consumed = 1u;

            if (rx_buf_[0] == kLpmsSyncByte && total <= kLpmsMaxFrameLen) {
                if (rx_len_ < total) {
                    break;
                }

                const uint16_t rx_sum = ReadU16Le(rx_buf_ + 7u + payload_len);
                const uint16_t calc_sum = ComputeChecksum(rx_buf_, payload_len);
                if (rx_sum == calc_sum && rx_buf_[9u + payload_len] == kLpmsTail0 &&
                    rx_buf_[10u + payload_len] == kLpmsTail1) {
                    const uint16_t id = ReadU16Le(rx_buf_ + 1u);
                    const uint16_t cmd = ReadU16Le(rx_buf_ + 3u);
                    if ((cfg_.device_id == 0u || cfg_.device_id == id) &&
                        cmd == kLpmsCmdGetData &&
                        ParseData(rx_buf_ + 7u, payload_len, now_ms)) {
                        valid_frames++;
                    }
                    consumed = static_cast<uint16_t>(total);
                }
            }

            rx_len_ = static_cast<uint16_t>(rx_len_ - consumed);
            if (rx_len_ > 0u) {
                std::memmove(rx_buf_, rx_buf_ + consumed, rx_len_);
            }

            while (rx_len_ > 0u && rx_buf_[0] != kLpmsSyncByte) {
                rx_len_--;
                if (rx_len_ > 0u) {
                    std::memmove(rx_buf_, rx_buf_ + 1u, rx_len_);
                }
            }
        }
    }
    return valid_frames;
}

void Lpms::UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr || data == nullptr) {
        return;
    }
    static_cast<Lpms *>(ctx)->OnUartRx(data, len);
}

/* 串口/DMA 中断上下文执行，禁止阻塞。 */
void Lpms::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    const uint32_t now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (FeedBytes(data, len, now_ms) > 0u && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t Lpms::Init(const LpmsConfig &cfg) noexcept {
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

void Lpms::GetState(LpmsState &out) const noexcept {
    JF_LPMS_LOCK();
    out = state_;
    JF_LPMS_UNLOCK();

    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
}

LpmsState Lpms::State() const noexcept {
    LpmsState out{};
    GetState(out);
    return out;
}

bool Lpms::ReadSample(ImuSample &out) noexcept {
    const LpmsState st = State();
    out = {};
    for (std::size_t i = 0u; i < 3u; ++i) {
        out.accel_m_s2[i] = st.accel_m_s2[i];
        out.gyro_rad_s[i] = st.gyro_rad_s[i];
        out.euler_rad[i] = st.euler_rad[i];
    }
    out.timestamp_us = static_cast<uint64_t>(st.last_rx_ms) * 1000u;
    out.has_attitude = true;
    out.valid = st.valid;
    return st.valid;
}

bool Lpms::IsOnline() const noexcept {
    return State().online;
}

} // namespace jf
