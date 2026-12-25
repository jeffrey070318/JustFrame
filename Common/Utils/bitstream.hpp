/**
 * @file bitstream.hpp
 * @brief 大小端无关位流打包与解包工具（小端位序 LSB-first），服务各兵种协议定义。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace jf {

inline constexpr uint32_t BitstreamMask32(uint8_t width) noexcept {
    if (width == 0u) {
        return 0u;
    }
    if (width >= 32u) {
        return 0xFFFFFFFFu;
    }
    return (1u << width) - 1u;
}

inline constexpr int32_t BitstreamSignExtend(uint32_t raw, uint8_t width) noexcept {
    if (width == 0u) {
        return 0;
    }
    if (width >= 32u) {
        return static_cast<int32_t>(raw);
    }
    const uint32_t sign_bit = 1u << (width - 1u);
    if ((raw & sign_bit) != 0u) {
        raw |= (~0u << width);
    }
    return static_cast<int32_t>(raw);
}

inline constexpr uint64_t BitstreamBytesToU64(const uint8_t bytes[8]) noexcept {
    uint64_t v = 0u;
    for (uint8_t i = 0u; i < 8u; ++i) {
        v |= static_cast<uint64_t>(bytes[i]) << (8u * i);
    }
    return v;
}

inline void BitstreamU64ToBytes(uint64_t v, uint8_t bytes[8]) noexcept {
    for (uint8_t i = 0u; i < 8u; ++i) {
        bytes[i] = static_cast<uint8_t>(v >> (8u * i));
    }
}

/* 64 位快速路径（适用于 <= 8 字节经典 CAN 帧）。 */
class BitWriter64 {
public:
    constexpr BitWriter64() noexcept = default;

    void Put(uint32_t value, uint8_t width) noexcept {
        if (width == 0u || bit_pos_ >= 64u) {
            return;
        }
        const uint32_t masked = value & BitstreamMask32(width);
        word_ |= static_cast<uint64_t>(masked) << bit_pos_;
        bit_pos_ = static_cast<uint8_t>(bit_pos_ + width);
    }

    uint64_t Word() const noexcept { return word_; }
    uint8_t BitPos() const noexcept { return bit_pos_; }
    void ToBytes(uint8_t out[8]) const noexcept { BitstreamU64ToBytes(word_, out); }

private:
    uint64_t word_{0u};
    uint8_t bit_pos_{0u};
};

class BitReader64 {
public:
    constexpr explicit BitReader64(uint64_t word) noexcept : word_(word) {}
    explicit BitReader64(const uint8_t bytes[8]) noexcept : word_(BitstreamBytesToU64(bytes)) {}

    uint32_t GetU(uint8_t width) noexcept {
        if (width == 0u || bit_pos_ >= 64u) {
            return 0u;
        }
        const uint32_t v =
            static_cast<uint32_t>((word_ >> bit_pos_) & static_cast<uint64_t>(BitstreamMask32(width)));
        bit_pos_ = static_cast<uint8_t>(bit_pos_ + width);
        return v;
    }

    int32_t GetS(uint8_t width) noexcept {
        return BitstreamSignExtend(GetU(width), width);
    }

    uint8_t BitPos() const noexcept { return bit_pos_; }

private:
    uint64_t word_{0u};
    uint8_t bit_pos_{0u};
};

/* 任意长度字节缓冲路径（适用于 FDCAN / UART 等长帧）。 */
class BitWriterBuf {
public:
    explicit BitWriterBuf(uint8_t *buf) noexcept : buf_(buf) {}

    void Put(uint32_t value, uint8_t width) noexcept {
        const uint32_t masked = value & BitstreamMask32(width);
        for (uint8_t i = 0u; i < width; ++i) {
            const uint16_t bit_idx = static_cast<uint16_t>(bit_pos_ + i);
            const uint8_t mask = static_cast<uint8_t>(1u << (bit_idx & 7u));
            if ((masked & (1u << i)) != 0u) {
                buf_[bit_idx >> 3] |= mask;
            } else {
                buf_[bit_idx >> 3] &= static_cast<uint8_t>(~mask);
            }
        }
        bit_pos_ = static_cast<uint16_t>(bit_pos_ + width);
    }

    uint16_t BitPos() const noexcept { return bit_pos_; }

private:
    uint8_t *buf_{nullptr};
    uint16_t bit_pos_{0u};
};

class BitReaderBuf {
public:
    explicit BitReaderBuf(const uint8_t *buf) noexcept : buf_(buf) {}

    uint32_t GetU(uint8_t width) noexcept {
        uint32_t v = 0u;
        for (uint8_t i = 0u; i < width; ++i) {
            const uint16_t bit_idx = static_cast<uint16_t>(bit_pos_ + i);
            if ((buf_[bit_idx >> 3] & static_cast<uint8_t>(1u << (bit_idx & 7u))) != 0u) {
                v |= (1u << i);
            }
        }
        bit_pos_ = static_cast<uint16_t>(bit_pos_ + width);
        return v;
    }

    int32_t GetS(uint8_t width) noexcept {
        return BitstreamSignExtend(GetU(width), width);
    }

    uint16_t BitPos() const noexcept { return bit_pos_; }

private:
    const uint8_t *buf_{nullptr};
    uint16_t bit_pos_{0u};
};

} // namespace jf

/* 声明式帧生成辅助宏：sign 取 U（无符号）或 S（补码有符号）。 */
#define BITSTREAM_FIELD_DECL(name, type, width, sign)    type name{};
#define BITSTREAM_FIELD_BITS(name, type, width, sign)    +(width)
#define BITSTREAM_PUT64_U(w, val, width)                 (w).Put(static_cast<uint32_t>(val), (width))
#define BITSTREAM_PUT64_S(w, val, width)                 (w).Put(static_cast<uint32_t>(static_cast<int32_t>(val)), (width))
#define BITSTREAM_GET64_U(r, type, width)                static_cast<type>((r).GetU(width))
#define BITSTREAM_GET64_S(r, type, width)                static_cast<type>((r).GetS(width))
#define BITSTREAM_PACK64_ITEM(name, type, width, sign)   BITSTREAM_PUT64_##sign(_w, frame.name, (width));
#define BITSTREAM_UNPACK64_ITEM(name, type, width, sign) frame.name = BITSTREAM_GET64_##sign(_r, type, (width));

#define BITSTREAM_PUT_BUF_U(w, val, width)                 (w).Put(static_cast<uint32_t>(val), (width))
#define BITSTREAM_PUT_BUF_S(w, val, width)                 (w).Put(static_cast<uint32_t>(static_cast<int32_t>(val)), (width))
#define BITSTREAM_GET_BUF_U(r, type, width)                static_cast<type>((r).GetU(width))
#define BITSTREAM_GET_BUF_S(r, type, width)                static_cast<type>((r).GetS(width))
#define BITSTREAM_PACK_BUF_ITEM(name, type, width, sign)   BITSTREAM_PUT_BUF_##sign(_w, frame.name, (width));
#define BITSTREAM_UNPACK_BUF_ITEM(name, type, width, sign) frame.name = BITSTREAM_GET_BUF_##sign(_r, type, (width));

/* 生成 <= 64 bit 经典 CAN 帧结构体与 Pack/Unpack 静态方法，并在编译期检查位宽上限。 */
#define JF_BITSTREAM_DEFINE_FRAME64(Name, fields_macro)                                      \
    struct Name {                                                                            \
        fields_macro(BITSTREAM_FIELD_DECL)                                                   \
        static constexpr std::size_t kTotalBits = 0u fields_macro(BITSTREAM_FIELD_BITS);     \
        static constexpr std::size_t kByteLen = (kTotalBits + 7u) / 8u;                      \
        static_assert(kTotalBits <= 64u, #Name " 位流总宽度超过 64 bit");                    \
        static void Pack(const Name &frame, uint8_t out_bytes[8]) noexcept {                 \
            ::jf::BitWriter64 _w{};                                                          \
            fields_macro(BITSTREAM_PACK64_ITEM)                                              \
            _w.ToBytes(out_bytes);                                                           \
        }                                                                                    \
        static void Unpack(Name &frame, const uint8_t in_bytes[8]) noexcept {                \
            ::jf::BitReader64 _r(in_bytes);                                                  \
            fields_macro(BITSTREAM_UNPACK64_ITEM)                                            \
        }                                                                                    \
    }

/* 生成任意长度缓冲帧结构体与 Pack/Unpack 静态方法，并在编译期检查不超过 max_bytes。 */
#define JF_BITSTREAM_DEFINE_FRAME_BUF(Name, max_bytes, fields_macro)                         \
    struct Name {                                                                            \
        fields_macro(BITSTREAM_FIELD_DECL)                                                   \
        static constexpr std::size_t kTotalBits = 0u fields_macro(BITSTREAM_FIELD_BITS);     \
        static constexpr std::size_t kByteLen = (kTotalBits + 7u) / 8u;                      \
        static_assert(kByteLen <= (max_bytes), #Name " 位流长度超过目标帧上限");              \
        static void Pack(const Name &frame, uint8_t *out_bytes) noexcept {                   \
            std::memset(out_bytes, 0, kByteLen);                                             \
            ::jf::BitWriterBuf _w(out_bytes);                                                \
            fields_macro(BITSTREAM_PACK_BUF_ITEM)                                            \
        }                                                                                    \
        static void Unpack(Name &frame, const uint8_t *in_bytes) noexcept {                  \
            ::jf::BitReaderBuf _r(in_bytes);                                                 \
            fields_macro(BITSTREAM_UNPACK_BUF_ITEM)                                          \
        }                                                                                    \
    }
