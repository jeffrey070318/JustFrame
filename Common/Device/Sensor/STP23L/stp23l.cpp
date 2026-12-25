/**
 * @file stp23l.cpp
 * @brief 乐动 STP-23L 激光 ToF 测距串口流式解析实现。
 */

#include "stp23l.hpp"
#include "crc.hpp"

namespace jf {

void Stp23l::DecodePoints(const uint8_t *payload, uint16_t plen) noexcept {
    /* 每个测距点 15 字节（前 2 字节小端距离 mm，第 2..3 字节环境噪声，第 10 字节置信度）；
     * 标准 0x02 测量帧共 12 点 = 180 字节载荷 + 4B 时间戳。 */
    const uint16_t point_cnt = (plen >= 180u) ? 12u : static_cast<uint16_t>(plen / 15u);
    uint32_t dist_sum = 0u;
    uint32_t noise_sum = 0u;
    uint8_t valid_cnt = 0u;

    for (uint16_t i = 0u; i < point_cnt; ++i) {
        const uint8_t *pt = &payload[i * 15u];
        const uint16_t d_mm =
            static_cast<uint16_t>(static_cast<uint16_t>(pt[0]) | (static_cast<uint16_t>(pt[1]) << 8));
        const uint16_t noise =
            static_cast<uint16_t>(static_cast<uint16_t>(pt[2]) | (static_cast<uint16_t>(pt[3]) << 8));
        const uint8_t conf = pt[10];
        if (d_mm > 0u && conf > 0u) {
            dist_sum += d_mm;
            noise_sum += noise;
            valid_cnt += 1u;
        }
    }

    state_.valid_points = valid_cnt;
    state_.rx_count += 1u;
    if (valid_cnt == 0u) {
        state_.valid = false;
        return;
    }

    state_.dist_mm = static_cast<uint16_t>(dist_sum / valid_cnt);
    state_.noise = static_cast<uint16_t>(noise_sum / valid_cnt);
    state_.valid = true;
}

uint16_t Stp23l::FeedBytes(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t ok_cnt = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        const uint8_t b = data[i];
        if (rx_len_ < 4u) {
            if (b == 0xAAu) {
                rx_buf_[rx_len_++] = b;
                continue;
            }
            rx_len_ = 0u;
            continue;
        }

        if (rx_len_ >= kStp23lMaxFrameLen) {
            rx_len_ = 0u;
        }
        rx_buf_[rx_len_++] = b;

        /* 帧格式：4B(0xAA) + dev_addr(1) + cmd(1) + offset(2) + data_len(2) + payload(N) + sum8(1)。 */
        if (rx_len_ < 10u) {
            continue;
        }

        const uint16_t dlen = static_cast<uint16_t>(static_cast<uint16_t>(rx_buf_[8]) |
                                                    (static_cast<uint16_t>(rx_buf_[9]) << 8));
        const uint32_t total = 10u + static_cast<uint32_t>(dlen) + 1u;
        if (total > kStp23lMaxFrameLen) {
            rx_len_ = 0u;
            continue;
        }
        if (rx_len_ < total) {
            continue;
        }

        const uint8_t cs = ChecksumSum8(&rx_buf_[4], static_cast<std::size_t>(6u + dlen));
        if (cs == rx_buf_[10u + dlen] && rx_buf_[5] == 0x02u) {
            DecodePoints(&rx_buf_[10], dlen);
            ok_cnt += 1u;
        }
        rx_len_ = 0u;
    }

    return ok_cnt;
}

void Stp23l::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx == nullptr || data == nullptr) {
        return;
    }
    static_cast<Stp23l *>(ctx)->OnUartRx(data, len);
}

void Stp23l::OnUartRx(const uint8_t *data, uint16_t len) noexcept {
    if (FeedBytes(data, len) > 0u && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t Stp23l::Init(const Stp23lConfig &cfg) noexcept {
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

    if (cfg_.port != static_cast<bsp_uart_port_t>(0)) {
        bsp_uart_cfg_t ucfg{};
        ucfg.port = cfg_.port;
        ucfg.baudrate = (cfg_.baudrate > 0u) ? cfg_.baudrate : kStp23lDefaultBaudrate;
        ucfg.data_bits = 8u;
        ucfg.parity = BSP_UART_PARITY_NONE;
        ucfg.stop_bits = BSP_UART_STOPBITS_1;
        ucfg.rx_cb = &Stp23l::UartRxThunk;
        ucfg.ctx = this;

        uart_ = bsp_uart_open(&ucfg);
        if (uart_ == nullptr) {
            return BSP_ERR_IO;
        }
    }

    initialized_ = true;
    return BSP_OK;
}

Stp23lState Stp23l::State() const noexcept {
    Stp23lState out = state_;
    out.online = IsOnline();
    return out;
}

bool Stp23l::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
