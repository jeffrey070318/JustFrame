/**
 * @file wit_imu.cpp
 * @brief 维特 WT901 / HWT101 串口 IMU 11 字节 0x55 流式解包实现。
 */

#include "wit_imu.hpp"

#include <cstring>

#include "bsp_dwt.h"
#include "crc.hpp"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_WIT_LOCK()   taskENTER_CRITICAL()
#define JF_WIT_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_WIT_LOCK()   ((void)0)
#define JF_WIT_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

int16_t ReadLe16(const uint8_t *p) noexcept {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

} // namespace

bool WitImu::DecodePacket(const uint8_t frame[kWitFrameLen]) noexcept {
    if (frame[0] != 0x55u || ChecksumSum8(frame, 10u) != frame[10]) {
        return false;
    }

    const int16_t d0 = ReadLe16(&frame[2]);
    const int16_t d1 = ReadLe16(&frame[4]);
    const int16_t d2 = ReadLe16(&frame[6]);
    const int16_t d3 = ReadLe16(&frame[8]);

    switch (frame[1]) {
    case 0x51u:
        state_.accel_m_s2[0] = (static_cast<float>(d0) / 32768.0f) * 16.0f * 9.80665f;
        state_.accel_m_s2[1] = (static_cast<float>(d1) / 32768.0f) * 16.0f * 9.80665f;
        state_.accel_m_s2[2] = (static_cast<float>(d2) / 32768.0f) * 16.0f * 9.80665f;
        state_.temp_c = static_cast<float>(d3) * 0.01f;
        break;
    case 0x52u:
        state_.gyro_rad_s[0] = (static_cast<float>(d0) / 32768.0f) * 2000.0f * kDegToRad;
        state_.gyro_rad_s[1] = (static_cast<float>(d1) / 32768.0f) * 2000.0f * kDegToRad;
        state_.gyro_rad_s[2] = (static_cast<float>(d2) / 32768.0f) * 2000.0f * kDegToRad;
        break;
    case 0x53u:
        state_.euler_rad[0] = (static_cast<float>(d0) / 32768.0f) * kPi;
        state_.euler_rad[1] = (static_cast<float>(d1) / 32768.0f) * kPi;
        state_.euler_rad[2] = (static_cast<float>(d2) / 32768.0f) * kPi;
        break;
    case 0x59u:
        state_.quat[0] = static_cast<float>(d0) / 32768.0f;
        state_.quat[1] = static_cast<float>(d1) / 32768.0f;
        state_.quat[2] = static_cast<float>(d2) / 32768.0f;
        state_.quat[3] = static_cast<float>(d3) / 32768.0f;
        break;
    default:
        return false;
    }

    state_.rx_count += 1u;
    return true;
}

uint16_t WitImu::FeedBytes(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t ok_cnt = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        if (rx_len_ == 0u && data[i] != 0x55u) {
            continue;
        }

        rx_buf_[rx_len_++] = data[i];
        if (rx_len_ < kWitFrameLen) {
            continue;
        }

        if (DecodePacket(rx_buf_)) {
            rx_len_ = 0u;
            ok_cnt += 1u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < kWitFrameLen && rx_buf_[shift] != 0x55u) {
            shift += 1u;
        }
        const uint8_t rem = static_cast<uint8_t>(kWitFrameLen - shift);
        if (rem > 0u) {
            std::memmove(rx_buf_, &rx_buf_[shift], rem);
        }
        rx_len_ = rem;
    }
    return ok_cnt;
}

void WitImu::UartRxCb(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr || data == nullptr) {
        return;
    }
    static_cast<WitImu *>(ctx)->OnUartRx(data, len);
}

/* 串口/DMA 中断上下文执行，禁止阻塞。 */
void WitImu::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    if (FeedBytes(data, len) > 0u && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t WitImu::Init(const WitImuConfig &cfg) noexcept {
    cfg_ = cfg;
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

    if (static_cast<uint8_t>(cfg_.port) != 0u) {
        bsp_uart_cfg_t ucfg{};
        ucfg.port = cfg_.port;
        ucfg.baudrate = (cfg_.baudrate > 0u) ? cfg_.baudrate : 115200u;
        ucfg.data_bits = 8u;
        ucfg.parity = BSP_UART_PARITY_NONE;
        ucfg.stop_bits = BSP_UART_STOPBITS_1;
        ucfg.rx_cb = UartRxCb;
        ucfg.ctx = this;

        uart_ = bsp_uart_open(&ucfg);
        if (uart_ == nullptr) {
            return BSP_ERR_IO;
        }
    }

    initialized_ = true;
    return BSP_OK;
}

void WitImu::GetState(WitImuState &out) const noexcept {
    JF_WIT_LOCK();
    out = state_;
    JF_WIT_UNLOCK();

    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
}

WitImuState WitImu::State() const noexcept {
    WitImuState out{};
    GetState(out);
    return out;
}

bool WitImu::ReadSample(ImuSample &out) noexcept {
    const WitImuState st = State();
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
    out.timestamp_us = bsp_dwt_now_us();
    out.has_attitude = true;
    out.valid = (st.rx_count > 0u);
    return out.valid;
}

bool WitImu::IsOnline() const noexcept {
    return State().online;
}

} // namespace jf
