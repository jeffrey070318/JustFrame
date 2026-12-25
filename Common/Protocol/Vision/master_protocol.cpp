/**
 * @file master_protocol.cpp
 * @brief 上位机视觉二进制流式协议实现。
 */

#include "master_protocol.hpp"
#include <cstring>
#include "crc.hpp"

namespace jf {

void MasterParser::Init() noexcept {
    std::memset(buf_, 0, sizeof(buf_));
    len_ = 0u;
    ok_count_ = 0u;
    crc_err_count_ = 0u;
}

uint16_t MasterParser::Pack(uint8_t cmd_id, const uint8_t *payload, uint8_t payload_len,
                            uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || payload_len > kMasterProtoMaxPayload ||
        (payload_len > 0u && payload == nullptr)) {
        return 0u;
    }

    const uint16_t total = static_cast<uint16_t>(6u + payload_len);
    if (out_cap < total) {
        return 0u;
    }

    out_buf[0] = kMasterProtoSof0;
    out_buf[1] = kMasterProtoSof1;
    out_buf[2] = cmd_id;
    out_buf[3] = payload_len;
    if (payload_len > 0u) {
        std::memcpy(&out_buf[4], payload, payload_len);
    }

    const uint16_t crc = Crc16Mcrf4xx(out_buf, static_cast<std::size_t>(4u + payload_len));
    out_buf[4u + payload_len] = static_cast<uint8_t>(crc & 0xFFu);
    out_buf[5u + payload_len] = static_cast<uint8_t>(crc >> 8);
    return total;
}

bool MasterParser::FeedByte(uint8_t byte, MasterFrame &out_frame) noexcept {
    if (len_ == 0u) {
        if (byte == kMasterProtoSof0) {
            buf_[len_++] = byte;
        }
        return false;
    }

    if (len_ == 1u) {
        if (byte == kMasterProtoSof1) {
            buf_[len_++] = byte;
            return false;
        }
        if (byte != kMasterProtoSof0) {
            len_ = 0u;
        }
        return false;
    }

    if (len_ >= kMasterProtoMaxFrame) {
        len_ = 0u;
    }

    buf_[len_++] = byte;
    if (len_ < 4u) {
        return false;
    }

    const uint8_t payload_len = buf_[3];
    if (payload_len > kMasterProtoMaxPayload) {
        len_ = 0u;
        crc_err_count_ += 1u;
        return false;
    }

    const uint16_t total = static_cast<uint16_t>(6u + payload_len);
    if (len_ < total) {
        return false;
    }

    const uint16_t rx_crc =
        static_cast<uint16_t>(buf_[4u + payload_len]) |
        static_cast<uint16_t>(static_cast<uint16_t>(buf_[5u + payload_len]) << 8);
    const uint16_t calc = Crc16Mcrf4xx(buf_, static_cast<std::size_t>(4u + payload_len));
    len_ = 0u;

    if (rx_crc != calc) {
        crc_err_count_ += 1u;
        return false;
    }

    out_frame.cmd_id = buf_[2];
    out_frame.payload_len = payload_len;
    if (payload_len > 0u) {
        std::memcpy(out_frame.payload, &buf_[4], payload_len);
    }
    ok_count_ += 1u;
    return true;
}

} // namespace jf
