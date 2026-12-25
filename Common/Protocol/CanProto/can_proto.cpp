/**
 * @file can_proto.cpp
 * @brief 跨板经典 CAN 多帧分片重组协议实现。
 */

#include "can_proto.hpp"
#include <cstring>
#include "crc.hpp"

namespace jf {

namespace {

inline void StoreInc(volatile uint32_t &counter) noexcept {
    const uint32_t next = __atomic_load_n(&counter, __ATOMIC_RELAXED) + 1u;
    __atomic_store_n(&counter, next, __ATOMIC_RELEASE);
}

} // namespace

void CanProto::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *proto = static_cast<CanProto *>(ctx);
    if (proto == nullptr || frame == nullptr || frame->data == nullptr) {
        return;
    }
    if (proto->FeedFrame(frame->data, frame->len) && proto->daemon_ != nullptr) {
        Daemon::Feed(proto->daemon_);
    }
}

bsp_status_t CanProto::Init(const CanProtoConfig &cfg) noexcept {
    cfg_ = cfg;
    can_dev_ = nullptr;
    daemon_ = nullptr;
    tx_gen_ = 0u;
    rx_gen_ = 0u;
    rx_expected_len_ = 0u;
    rx_expected_crc_ = 0u;
    rx_offset_ = 0u;
    rx_next_idx_ = 0u;
    rx_active_ = false;
    std::memset(rx_buf_, 0, sizeof(rx_buf_));
    std::memset(latest_buf_, 0, sizeof(latest_buf_));
    latest_len_ = 0u;
    __atomic_store_n(&latest_seq_, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&rx_ok_count_, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&rx_err_count_, 0u, __ATOMIC_RELEASE);
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        daemon_ = Daemon::RegisterRaw(dcfg);
        if (daemon_ == nullptr) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg.bus;
    ccfg.tx_id = cfg.tx_id;
    ccfg.rx_id = cfg.rx_id;
    ccfg.rx_mask = (cfg.rx_id != 0u) ? 0x7FFu : 0u;
    ccfg.is_ext = false;
    ccfg.is_fd = false;
    ccfg.rx_cb = CanRxThunk;
    ccfg.ctx = this;

    can_dev_ = bsp_can_register(&ccfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t CanProto::Send(const uint8_t *payload, uint8_t len) noexcept {
    if (!initialized_ || payload == nullptr || len == 0u || len > kCanProtoMaxPayload) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint8_t gen = static_cast<uint8_t>(tx_gen_ & 0x0Fu);
    tx_gen_ = static_cast<uint8_t>((tx_gen_ + 1u) & 0x0Fu);
    const uint8_t crc = Crc8Dji(payload, len);

    /* 首帧含 3B 帧头与最多 5B 载荷。 */
    uint8_t frame[8]{};
    const uint8_t first_n = (len < 5u) ? len : 5u;
    frame[0] = static_cast<uint8_t>(gen << 4);
    frame[1] = len;
    frame[2] = crc;
    std::memcpy(&frame[3], payload, first_n);
    bsp_status_t st = bsp_can_send(can_dev_, frame, static_cast<uint8_t>(3u + first_n), 0u);
    if (st != BSP_OK) {
        return st;
    }

    uint8_t offset = first_n;
    uint8_t idx = 1u;
    while (offset < len) {
        const uint8_t rem = static_cast<uint8_t>(len - offset);
        const uint8_t chunk = (rem < 7u) ? rem : 7u;
        frame[0] = static_cast<uint8_t>((gen << 4) | (idx & 0x0Fu));
        std::memcpy(&frame[1], payload + offset, chunk);
        st = bsp_can_send(can_dev_, frame, static_cast<uint8_t>(1u + chunk), 0u);
        if (st != BSP_OK) {
            return st;
        }
        offset = static_cast<uint8_t>(offset + chunk);
        idx = static_cast<uint8_t>(idx + 1u);
    }

    return BSP_OK;
}

bool CanProto::FeedFrame(const uint8_t *data, uint8_t len) noexcept {
    if (data == nullptr || len == 0u || len > 8u) {
        return false;
    }

    const uint8_t gen = static_cast<uint8_t>(data[0] >> 4);
    const uint8_t idx = static_cast<uint8_t>(data[0] & 0x0Fu);

    if (idx == 0u) {
        if (len < 4u || data[1] == 0u || data[1] > kCanProtoMaxPayload) {
            rx_active_ = false;
            StoreInc(rx_err_count_);
            return false;
        }
        const uint8_t total_len = data[1];
        const uint8_t chunk = static_cast<uint8_t>(len - 3u);
        const uint8_t copy_n = (chunk < total_len) ? chunk : total_len;
        rx_gen_ = gen;
        rx_expected_len_ = total_len;
        rx_expected_crc_ = data[2];
        std::memcpy(rx_buf_, &data[3], copy_n);
        rx_offset_ = copy_n;
        rx_next_idx_ = 1u;
        rx_active_ = true;
    }

    if (idx != 0u) {
        if (!rx_active_ || gen != rx_gen_ || idx != rx_next_idx_ || len < 2u) {
            rx_active_ = false;
            StoreInc(rx_err_count_);
            return false;
        }
        const uint8_t rem = static_cast<uint8_t>(rx_expected_len_ - rx_offset_);
        const uint8_t chunk = static_cast<uint8_t>(len - 1u);
        const uint8_t copy_n = (chunk < rem) ? chunk : rem;
        std::memcpy(rx_buf_ + rx_offset_, &data[1], copy_n);
        rx_offset_ = static_cast<uint8_t>(rx_offset_ + copy_n);
        rx_next_idx_ = static_cast<uint8_t>(rx_next_idx_ + 1u);
    }

    if (rx_offset_ < rx_expected_len_) {
        return false;
    }

    rx_active_ = false;
    if (Crc8Dji(rx_buf_, rx_expected_len_) != rx_expected_crc_) {
        StoreInc(rx_err_count_);
        return false;
    }

    /* 奇数序号标记写入进行中，偶数序号表示完整快照可被任务无锁读取。 */
    const uint32_t seq = __atomic_load_n(&latest_seq_, __ATOMIC_RELAXED);
    __atomic_store_n(&latest_seq_, seq + 1u, __ATOMIC_RELEASE);
    std::memcpy(latest_buf_, rx_buf_, rx_expected_len_);
    latest_len_ = rx_expected_len_;
    __atomic_store_n(&latest_seq_, seq + 2u, __ATOMIC_RELEASE);

    StoreInc(rx_ok_count_);

    if (cfg_.rx_cb != nullptr) {
        cfg_.rx_cb(latest_buf_, latest_len_, cfg_.ctx);
    }
    return true;
}

uint8_t CanProto::ReadLatest(uint8_t *out, uint8_t cap) const noexcept {
    if (out == nullptr || cap == 0u) {
        return 0u;
    }
    for (;;) {
        const uint32_t seq1 = __atomic_load_n(&latest_seq_, __ATOMIC_ACQUIRE);
        if ((seq1 & 1u) != 0u) {
            continue;
        }
        const uint8_t len = latest_len_;
        if (len == 0u) {
            return 0u;
        }
        const uint8_t n = (len < cap) ? len : cap;
        std::memcpy(out, latest_buf_, n);
        const uint32_t seq2 = __atomic_load_n(&latest_seq_, __ATOMIC_ACQUIRE);
        if (seq1 == seq2) {
            return n;
        }
    }
}

bool CanProto::IsOnline() const noexcept {
    if (!initialized_) {
        return false;
    }
    return (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : (RxOkCount() > 0u);
}

uint32_t CanProto::RxOkCount() const noexcept {
    return __atomic_load_n(&rx_ok_count_, __ATOMIC_ACQUIRE);
}

uint32_t CanProto::RxErrCount() const noexcept {
    return __atomic_load_n(&rx_err_count_, __ATOMIC_ACQUIRE);
}

void CanProto::PackFast7(const uint8_t payload7[7], uint8_t out_frame8[8]) noexcept {
    if (payload7 == nullptr || out_frame8 == nullptr) {
        return;
    }
    std::memcpy(out_frame8, payload7, 7u);
    out_frame8[7] = Crc8Dji(payload7, 7u);
}

bool CanProto::UnpackFast7(const uint8_t frame8[8], uint8_t out_payload7[7]) noexcept {
    if (frame8 == nullptr || out_payload7 == nullptr) {
        return false;
    }
    if (Crc8Dji(frame8, 7u) != frame8[7]) {
        return false;
    }
    std::memcpy(out_payload7, frame8, 7u);
    return true;
}

} // namespace jf
