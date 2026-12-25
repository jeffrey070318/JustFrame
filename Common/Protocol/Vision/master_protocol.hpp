/**
 * @file master_protocol.hpp
 * @brief 上位机视觉二进制流式协议（帧头 0xA5 0x00 + cmd_id + payload_len + 小端载荷 + CRC16/MCRF4XX）。
 *
 * 帧尾 CRC16/MCRF4XX 为小端字节序，覆盖帧头至载荷末尾全部字节（4 + payload_len 字节）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace jf {

inline constexpr uint8_t kMasterProtoSof0 = 0xA5u;
inline constexpr uint8_t kMasterProtoSof1 = 0x00u;
inline constexpr uint8_t kMasterProtoMaxPayload = 96u;
inline constexpr std::size_t kMasterProtoMaxFrame =
    static_cast<std::size_t>(kMasterProtoMaxPayload) + 6u;

struct MasterFrame {
    uint8_t cmd_id{0u};
    uint8_t payload_len{0u};
    uint8_t payload[kMasterProtoMaxPayload]{};
};

class MasterParser {
public:
    MasterParser() noexcept = default;

    /* 清空流式缓冲与收包统计计数。 */
    void Init() noexcept;

    /* 逐字节流式解析；校验通过并输出完整帧时返回 true。 */
    bool FeedByte(uint8_t byte, MasterFrame &out_frame) noexcept;

    uint32_t OkCount() const noexcept { return ok_count_; }
    uint32_t CrcErrCount() const noexcept { return crc_err_count_; }

    /* 打包标准帧（SOF + cmd_id + payload_len + payload + CRC16 LE），返回总字节数，失败返回 0。 */
    static uint16_t Pack(uint8_t cmd_id, const uint8_t *payload, uint8_t payload_len,
                         uint8_t *out_buf, std::size_t out_cap) noexcept;

    template <typename T>
    static uint16_t Pack(uint8_t cmd_id, const T &payload, uint8_t *out_buf,
                         std::size_t out_cap) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "MasterParser 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) <= kMasterProtoMaxPayload,
                      "MasterParser 载荷长度超过 kMasterProtoMaxPayload");
        return Pack(cmd_id, reinterpret_cast<const uint8_t *>(&payload),
                    static_cast<uint8_t>(sizeof(T)), out_buf, out_cap);
    }

private:
    uint8_t buf_[kMasterProtoMaxFrame]{};
    uint16_t len_{0u};
    uint32_t ok_count_{0u};
    uint32_t crc_err_count_{0u};
};

} // namespace jf
