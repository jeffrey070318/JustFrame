/**
 * @file bitstream.h
 * @brief 大小端无关位流打包与解包工具（小端位序 LSB-first），服务各兵种 protocol/ 协议定义。
 *
 * 提供 64 位整字快速路径（<= 8 字节经典 CAN 帧）与任意字节缓冲路径（FDCAN / UART 帧），
 * 并提供编译期位宽检查的声明式帧生成宏，避免双板协议手算偏移错位。
 */

#ifndef BITSTREAM_H
#define BITSTREAM_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint64_t word;
    uint8_t bit_pos;
} bit_writer64_t;

typedef struct
{
    uint64_t word;
    uint8_t bit_pos;
} bit_reader64_t;

typedef struct
{
    uint8_t *buf;
    uint16_t bit_pos;
} bit_writer_buf_t;

typedef struct
{
    const uint8_t *buf;
    uint16_t bit_pos;
} bit_reader_buf_t;

static inline uint32_t bitstream_mask32(uint8_t width)
{
    if (width == 0u)
        return 0u;
    if (width >= 32u)
        return 0xFFFFFFFFu;
    return (1u << width) - 1u;
}

static inline int32_t bitstream_sign_extend(uint32_t raw, uint8_t width)
{
    if (width == 0u)
        return 0;
    if (width >= 32u)
        return (int32_t)raw;
    const uint32_t sign_bit = 1u << (width - 1u);
    if ((raw & sign_bit) != 0u)
        raw |= (~0u << width);
    return (int32_t)raw;
}

static inline uint64_t bitstream_bytes_to_u64(const uint8_t bytes[8])
{
    uint64_t v = 0u;
    for (uint8_t i = 0u; i < 8u; ++i)
        v |= ((uint64_t)bytes[i]) << (8u * i);
    return v;
}

static inline void bitstream_u64_to_bytes(uint64_t v, uint8_t bytes[8])
{
    for (uint8_t i = 0u; i < 8u; ++i)
        bytes[i] = (uint8_t)(v >> (8u * i));
}

/* 64 位快速路径（适用于 <= 8 字节经典 CAN 帧）。 */
static inline void bit_writer64_put(bit_writer64_t *w, uint32_t value, uint8_t width)
{
    if (width == 0u || w->bit_pos >= 64u)
        return;
    const uint32_t masked = value & bitstream_mask32(width);
    w->word |= ((uint64_t)masked) << w->bit_pos;
    w->bit_pos = (uint8_t)(w->bit_pos + width);
}

static inline uint32_t bit_reader64_get_u(bit_reader64_t *r, uint8_t width)
{
    if (width == 0u || r->bit_pos >= 64u)
        return 0u;
    const uint32_t v = (uint32_t)((r->word >> r->bit_pos) & (uint64_t)bitstream_mask32(width));
    r->bit_pos = (uint8_t)(r->bit_pos + width);
    return v;
}

static inline int32_t bit_reader64_get_s(bit_reader64_t *r, uint8_t width)
{
    return bitstream_sign_extend(bit_reader64_get_u(r, width), width);
}

/* 任意长度字节缓冲路径（适用于 FDCAN / UART 等长帧）。 */
static inline void bit_writer_buf_put(bit_writer_buf_t *w, uint32_t value, uint8_t width)
{
    const uint32_t masked = value & bitstream_mask32(width);
    for (uint8_t i = 0u; i < width; ++i)
    {
        const uint16_t bit_idx = (uint16_t)(w->bit_pos + i);
        const uint8_t mask = (uint8_t)(1u << (bit_idx & 7u));
        if ((masked & (1u << i)) != 0u)
            w->buf[bit_idx >> 3] |= mask;
        else
            w->buf[bit_idx >> 3] &= (uint8_t)(~mask);
    }
    w->bit_pos = (uint16_t)(w->bit_pos + width);
}

static inline uint32_t bit_reader_buf_get_u(bit_reader_buf_t *r, uint8_t width)
{
    uint32_t v = 0u;
    for (uint8_t i = 0u; i < width; ++i)
    {
        const uint16_t bit_idx = (uint16_t)(r->bit_pos + i);
        if ((r->buf[bit_idx >> 3] & (uint8_t)(1u << (bit_idx & 7u))) != 0u)
            v |= (1u << i);
    }
    r->bit_pos = (uint16_t)(r->bit_pos + width);
    return v;
}

static inline int32_t bit_reader_buf_get_s(bit_reader_buf_t *r, uint8_t width)
{
    return bitstream_sign_extend(bit_reader_buf_get_u(r, width), width);
}

/* 声明式帧生成辅助宏：sign 取 U（无符号）或 S（补码有符号）。 */
#define BITSTREAM_FIELD_DECL(name, type, width, sign)    type name;
#define BITSTREAM_FIELD_BITS(name, type, width, sign)    +(width)
#define BITSTREAM_PUT64_U(w, val, width)                 bit_writer64_put((w), (uint32_t)(val), (width))
#define BITSTREAM_PUT64_S(w, val, width)                 bit_writer64_put((w), (uint32_t)(int32_t)(val), (width))
#define BITSTREAM_GET64_U(r, type, width)                ((type)bit_reader64_get_u((r), (width)))
#define BITSTREAM_GET64_S(r, type, width)                ((type)bit_reader64_get_s((r), (width)))
#define BITSTREAM_PACK64_ITEM(name, type, width, sign)   BITSTREAM_PUT64_##sign(&_w, frame->name, (width));
#define BITSTREAM_UNPACK64_ITEM(name, type, width, sign) frame->name = BITSTREAM_GET64_##sign(&_r, type, (width));

#define BITSTREAM_PUT_BUF_U(w, val, width)                 bit_writer_buf_put((w), (uint32_t)(val), (width))
#define BITSTREAM_PUT_BUF_S(w, val, width)                 bit_writer_buf_put((w), (uint32_t)(int32_t)(val), (width))
#define BITSTREAM_GET_BUF_U(r, type, width)                ((type)bit_reader_buf_get_u((r), (width)))
#define BITSTREAM_GET_BUF_S(r, type, width)                ((type)bit_reader_buf_get_s((r), (width)))
#define BITSTREAM_PACK_BUF_ITEM(name, type, width, sign)   BITSTREAM_PUT_BUF_##sign(&_w, frame->name, (width));
#define BITSTREAM_UNPACK_BUF_ITEM(name, type, width, sign) frame->name = BITSTREAM_GET_BUF_##sign(&_r, type, (width));

#ifdef __cplusplus
#define BITSTREAM_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define BITSTREAM_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

/* 生成 <= 64 bit 经典 CAN 帧结构体与 pack/unpack 内联函数，并在编译期检查位宽上限。 */
#define BITSTREAM_DEFINE_FRAME64(prefix, fields_macro)                                         \
    typedef struct                                                                             \
    {                                                                                          \
        fields_macro(BITSTREAM_FIELD_DECL)                                                     \
    } prefix##_t;                                                                              \
    enum                                                                                       \
    {                                                                                          \
        prefix##_total_bits = 0 fields_macro(BITSTREAM_FIELD_BITS),                            \
        prefix##_byte_len = (prefix##_total_bits + 7) / 8                                      \
    };                                                                                         \
    BITSTREAM_STATIC_ASSERT(prefix##_total_bits <= 64, #prefix " 位流总宽度超过 64 bit");       \
    static inline void prefix##_pack(const prefix##_t *frame, uint8_t out_bytes[8])            \
    {                                                                                          \
        bit_writer64_t _w = {0u, 0u};                                                          \
        fields_macro(BITSTREAM_PACK64_ITEM)                                                    \
        bitstream_u64_to_bytes(_w.word, out_bytes);                                            \
    }                                                                                          \
    static inline void prefix##_unpack(prefix##_t *frame, const uint8_t in_bytes[8])           \
    {                                                                                          \
        bit_reader64_t _r = {bitstream_bytes_to_u64(in_bytes), 0u};                            \
        fields_macro(BITSTREAM_UNPACK64_ITEM)                                                  \
    }

/* 生成任意长度缓冲帧结构体与 pack/unpack 内联函数，并在编译期检查不超过 max_bytes。 */
#define BITSTREAM_DEFINE_FRAME_BUF(prefix, max_bytes, fields_macro)                            \
    typedef struct                                                                             \
    {                                                                                          \
        fields_macro(BITSTREAM_FIELD_DECL)                                                     \
    } prefix##_t;                                                                              \
    enum                                                                                       \
    {                                                                                          \
        prefix##_total_bits = 0 fields_macro(BITSTREAM_FIELD_BITS),                            \
        prefix##_byte_len = (prefix##_total_bits + 7) / 8                                      \
    };                                                                                         \
    BITSTREAM_STATIC_ASSERT(prefix##_byte_len <= (max_bytes), #prefix " 位流长度超过目标帧上限"); \
    static inline void prefix##_pack(const prefix##_t *frame, uint8_t *out_bytes)              \
    {                                                                                          \
        memset(out_bytes, 0, (size_t)prefix##_byte_len);                                       \
        bit_writer_buf_t _w = {out_bytes, 0u};                                                 \
        fields_macro(BITSTREAM_PACK_BUF_ITEM)                                                  \
    }                                                                                          \
    static inline void prefix##_unpack(prefix##_t *frame, const uint8_t *in_bytes)             \
    {                                                                                          \
        bit_reader_buf_t _r = {in_bytes, 0u};                                                  \
        fields_macro(BITSTREAM_UNPACK_BUF_ITEM)                                                \
    }


#ifdef __cplusplus
}
#endif

#endif
