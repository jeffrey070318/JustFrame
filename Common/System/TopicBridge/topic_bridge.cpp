/**
 * @file topic_bridge.cpp
 * @brief 跨板串口多 Topic 透明同步协议实现（实例内对齐发送缓冲 + TopicBus 双向透明桥接 + 异步接收轮询）。
 */

#include "topic_bridge.hpp"
#include <cstring>
#include "crc.hpp"

namespace jf {

namespace {

constexpr uint8_t kSof0 = 0x5Au;
constexpr uint8_t kSof1 = 0xA5u;

} // namespace

bool TopicBridge::Init(TopicBridgeTxFn tx_fn, void *tx_ctx) noexcept {
    tx_fn_ = tx_fn;
    tx_ctx_ = tx_ctx;
    uart_ = nullptr;
    uart_tx_mode_ = BSP_UART_TX_DMA;
    daemon_ = nullptr;
    for (auto &r : routes_) {
        r = Route{};
    }
    route_count_ = 0u;
    for (auto &b : tx_binds_) {
        b = TxBind{};
    }
    tx_bind_count_ = 0u;
    rx_len_ = 0u;
    async_rx_poll_ = false;
    tx_frames_ = 0u;
    tx_drops_ = 0u;
    rx_frames_ = 0u;
    rx_errors_ = 0u;
    rx_ring_drops_ = 0u;
    (void)rx_ring_.Init(rx_ring_storage_, sizeof(rx_ring_storage_));
    initialized_ = true;
    return true;
}

bsp_status_t TopicBridge::UartTxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    auto *br = static_cast<TopicBridge *>(ctx);
    if (br == nullptr || br->uart_ == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_uart_send(br->uart_, data, len, br->uart_tx_mode_);
}

void TopicBridge::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    auto *br = static_cast<TopicBridge *>(ctx);
    if (br == nullptr || data == nullptr || len == 0u) {
        return;
    }
    if (br->async_rx_poll_) {
        const std::size_t written = br->rx_ring_.Write(data, len);
        if (written < len) {
            br->rx_ring_drops_ += static_cast<uint32_t>(len - written);
        }
        return;
    }
    (void)br->Feed(data, len);
}

bsp_status_t TopicBridge::InitUart(bsp_uart_port_t port, uint32_t baudrate,
                                   bsp_uart_tx_mode_t tx_mode) noexcept {
    if (port == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    (void)Init(UartTxThunk, this);
    uart_tx_mode_ = tx_mode;

    bsp_uart_cfg_t ucfg{};
    ucfg.port = port;
    ucfg.baudrate = (baudrate > 0u) ? baudrate : 921600u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr) {
        initialized_ = false;
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

void TopicBridge::SetAsyncRx(bool enable) noexcept {
    if (!initialized_) {
        return;
    }
    async_rx_poll_ = enable;
}

void TopicBridge::BindDaemon(DaemonDev *daemon) noexcept {
    if (!initialized_) {
        return;
    }
    daemon_ = daemon;
}

bool TopicBridge::Subscribe(uint16_t topic_id, TopicBridgeRxCb cb, void *ctx) noexcept {
    if (!initialized_ || cb == nullptr || route_count_ >= kTopicBridgeMaxRoutes) {
        return false;
    }
    Route &r = routes_[route_count_++];
    r = Route{};
    r.topic_id = topic_id;
    r.cb = cb;
    r.ctx = ctx;
    return true;
}

bool TopicBridge::BindRxTopic(uint16_t wire_topic_id, TopicId local_topic_id,
                              uint8_t payload_len) noexcept {
    if (!initialized_ || payload_len == 0u || payload_len > kTopicBridgeMaxPayload ||
        route_count_ >= kTopicBridgeMaxRoutes) {
        return false;
    }
    TopicPubSlot *pub = TopicBus::RegisterPub(local_topic_id, payload_len);
    if (pub == nullptr) {
        return false;
    }
    Route &r = routes_[route_count_++];
    r = Route{};
    r.topic_id = wire_topic_id;
    r.bus_pub = pub;
    r.expected_len = payload_len;
    return true;
}

bool TopicBridge::BindTxTopic(TopicId local_topic_id, uint16_t wire_topic_id,
                              uint8_t payload_len) noexcept {
    if (!initialized_ || payload_len == 0u || payload_len > kTopicBridgeMaxPayload ||
        tx_bind_count_ >= kTopicBridgeMaxTxBinds) {
        return false;
    }
    TopicSubSlot *sub = TopicBus::RegisterSub(local_topic_id, payload_len);
    if (sub == nullptr) {
        return false;
    }
    TxBind &b = tx_binds_[tx_bind_count_++];
    b.wire_topic_id = wire_topic_id;
    b.bus_sub = sub;
    b.payload_len = payload_len;
    return true;
}

bsp_status_t TopicBridge::Publish(uint16_t topic_id, const void *payload, uint8_t len) noexcept {
    if (!initialized_ || tx_fn_ == nullptr || len > kTopicBridgeMaxPayload ||
        (len > 0u && payload == nullptr)) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t *frame = tx_frame_;
    frame[0] = kSof0;
    frame[1] = kSof1;
    frame[2] = static_cast<uint8_t>(topic_id & 0xFFu);
    frame[3] = static_cast<uint8_t>(topic_id >> 8);
    frame[4] = len;
    if (len > 0u) {
        std::memcpy(&frame[5], payload, len);
    }

    const uint16_t crc = Crc16Mcrf4xx(frame, static_cast<std::size_t>(5u + len));
    frame[5u + len] = static_cast<uint8_t>(crc & 0xFFu);
    frame[6u + len] = static_cast<uint8_t>(crc >> 8);

    const bsp_status_t st = tx_fn_(frame, static_cast<uint16_t>(7u + len), tx_ctx_);
    if (st == BSP_OK) {
        tx_frames_ += 1u;
    } else {
        tx_drops_ += 1u;
    }
    return st;
}

uint16_t TopicBridge::SyncTx() noexcept {
    if (!initialized_) {
        return 0u;
    }
    uint8_t payload[kTopicBridgeMaxPayload];
    uint16_t sent = 0u;
    for (uint8_t i = 0u; i < tx_bind_count_; ++i) {
        const TxBind &b = tx_binds_[i];
        if (!TopicBus::ReadLatest(b.bus_sub, payload)) {
            continue;
        }
        if (Publish(b.wire_topic_id, payload, b.payload_len) == BSP_OK) {
            sent += 1u;
        }
    }
    return sent;
}

uint16_t TopicBridge::PollRx() noexcept {
    if (!initialized_) {
        return 0u;
    }
    uint8_t chunk[64];
    uint16_t total = 0u;
    for (;;) {
        const std::size_t n = rx_ring_.Read(chunk, sizeof(chunk));
        if (n == 0u) {
            break;
        }
        total = static_cast<uint16_t>(total + Feed(chunk, n));
    }
    return total;
}

void TopicBridge::DispatchTopic(uint16_t topic_id, const uint8_t *payload, uint8_t len) noexcept {
    for (uint8_t i = 0u; i < route_count_; ++i) {
        const Route &r = routes_[i];
        if (r.topic_id != topic_id) {
            continue;
        }
        if (r.cb != nullptr) {
            r.cb(topic_id, payload, len, r.ctx);
        }
        if (r.bus_pub != nullptr && len == r.expected_len) {
            (void)TopicBus::Publish(r.bus_pub, payload);
        }
    }
}

uint16_t TopicBridge::Feed(const uint8_t *data, std::size_t len) noexcept {
    if (!initialized_ || data == nullptr || len == 0u) {
        return 0u;
    }

    uint16_t ok_cnt = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        const uint8_t b = data[i];
        if (rx_len_ == 0u) {
            if (b == kSof0) {
                rx_buf_[rx_len_++] = b;
            }
            continue;
        }
        if (rx_len_ == 1u) {
            if (b == kSof1) {
                rx_buf_[rx_len_++] = b;
            } else if (b != kSof0) {
                rx_len_ = 0u;
            }
            continue;
        }

        if (rx_len_ >= kTopicBridgeMaxFrame) {
            rx_len_ = 0u;
        }
        rx_buf_[rx_len_++] = b;
        if (rx_len_ < 5u) {
            continue;
        }

        const uint8_t plen = rx_buf_[4];
        if (plen > kTopicBridgeMaxPayload) {
            rx_len_ = 0u;
            rx_errors_ += 1u;
            continue;
        }

        const uint16_t total = static_cast<uint16_t>(7u + plen);
        if (rx_len_ < total) {
            continue;
        }

        const uint16_t rx_crc = static_cast<uint16_t>(rx_buf_[5u + plen]) |
                                static_cast<uint16_t>(static_cast<uint16_t>(rx_buf_[6u + plen]) << 8);
        if (Crc16Mcrf4xx(rx_buf_, static_cast<std::size_t>(5u + plen)) == rx_crc) {
            const uint16_t tid = static_cast<uint16_t>(rx_buf_[2]) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(rx_buf_[3]) << 8);
            DispatchTopic(tid, &rx_buf_[5], plen);
            rx_frames_ += 1u;
            ok_cnt += 1u;
            if (daemon_ != nullptr) {
                Daemon::Feed(daemon_);
            }
        } else {
            rx_errors_ += 1u;
        }
        rx_len_ = 0u;
    }
    return ok_cnt;
}

} // namespace jf
