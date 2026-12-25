/**
 * @file seasky_protocol.cpp
 * @brief Seasky 视觉上位机变长浮点帧编解码实现。
 */

#include "seasky_protocol.hpp"
#include <cstring>
#include "crc.hpp"

namespace jf {

uint16_t SeaskyProtocol::Pack(uint16_t flag_id, const float *values, uint8_t count,
                              uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || count > kSeaskyMaxFloats || (count > 0u && values == nullptr)) {
        return 0u;
    }

    const uint16_t data_len = static_cast<uint16_t>(count * 4u);
    const uint16_t total = static_cast<uint16_t>(8u + data_len);
    if (out_cap < total) {
        return 0u;
    }

    out_buf[0] = kSeaskySof;
    out_buf[1] = static_cast<uint8_t>(data_len & 0xFFu);
    out_buf[2] = static_cast<uint8_t>(data_len >> 8);
    out_buf[3] = Crc8Dji(out_buf, 3u);
    out_buf[4] = static_cast<uint8_t>(flag_id & 0xFFu);
    out_buf[5] = static_cast<uint8_t>(flag_id >> 8);

    if (data_len > 0u) {
        std::memcpy(&out_buf[6], values, data_len);
    }

    const uint16_t crc16 = Crc16Mcrf4xx(out_buf, static_cast<std::size_t>(6u + data_len));
    out_buf[6u + data_len] = static_cast<uint8_t>(crc16 & 0xFFu);
    out_buf[7u + data_len] = static_cast<uint8_t>(crc16 >> 8);
    return total;
}

bool SeaskyProtocol::Unpack(const uint8_t *frame, std::size_t len, SeaskyFrame &out) noexcept {
    if (frame == nullptr || len < 8u || frame[0] != kSeaskySof) {
        return false;
    }

    if (Crc8Dji(frame, 3u) != frame[3]) {
        return false;
    }

    const uint16_t data_len = static_cast<uint16_t>(frame[1]) |
                              static_cast<uint16_t>(static_cast<uint16_t>(frame[2]) << 8);
    if ((data_len % 4u) != 0u) {
        return false;
    }

    const uint8_t count = static_cast<uint8_t>(data_len / 4u);
    const std::size_t total = 8u + static_cast<std::size_t>(data_len);
    if (count > kSeaskyMaxFloats || len < total) {
        return false;
    }

    const uint16_t rx_crc =
        static_cast<uint16_t>(frame[6u + data_len]) |
        static_cast<uint16_t>(static_cast<uint16_t>(frame[7u + data_len]) << 8);
    if (Crc16Mcrf4xx(frame, static_cast<std::size_t>(6u + data_len)) != rx_crc) {
        return false;
    }

    out.flag_id = static_cast<uint16_t>(frame[4]) |
                  static_cast<uint16_t>(static_cast<uint16_t>(frame[5]) << 8);
    out.float_count = count;
    if (data_len > 0u) {
        std::memcpy(out.data, &frame[6], data_len);
    }
    return true;
}

} // namespace jf
