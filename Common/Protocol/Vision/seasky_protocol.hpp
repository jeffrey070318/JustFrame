/**
 * @file seasky_protocol.hpp
 * @brief Seasky 视觉上位机变长浮点帧协议（0xA5 + 2B长度 + CRC8/DJI + 2B标志 + N*float + CRC16/MCRF4XX）。
 *
 * 长度、标志、浮点载荷与帧尾 CRC16 均为小端字节序；浮点数量有效范围 [0, kSeaskyMaxFloats]。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf {

inline constexpr uint8_t kSeaskySof = 0xA5u;
inline constexpr uint8_t kSeaskyMaxFloats = 16u;
inline constexpr std::size_t kSeaskyMaxFrameLen =
    8u + static_cast<std::size_t>(kSeaskyMaxFloats) * 4u;

struct SeaskyFrame {
    uint16_t flag_id{0u};
    uint8_t float_count{0u};
    float data[kSeaskyMaxFloats]{};
};

class SeaskyProtocol {
public:
    /* 打包变长浮点帧，返回总字节数（8 + 4 * count），失败返回 0。 */
    static uint16_t Pack(uint16_t flag_id, const float *values, uint8_t count,
                         uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 校验帧头 CRC8/DJI 与整帧 CRC16/MCRF4XX 并解包，成功返回 true。 */
    static bool Unpack(const uint8_t *frame, std::size_t len, SeaskyFrame &out) noexcept;
};

} // namespace jf
