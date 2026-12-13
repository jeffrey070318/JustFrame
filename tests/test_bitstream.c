/**
 * @file test_bitstream.c
 * @brief 测试 bitstream 64 位快速路径与多字节缓冲路径的有符号/无符号打包解包边界。
 */

#include <assert.h>
#include <stdint.h>
#include "bitstream.h"

#define DEMO_CAN_FRAME_FIELDS(X)         \
    X(ch0,       int16_t,  11, S)        \
    X(ch1,       int16_t,  11, S)        \
    X(online,    uint8_t,   2, U)        \
    X(mode,      uint8_t,   4, U)        \
    X(yaw_rate,  int16_t,  16, S)        \
    X(flags,     uint32_t, 20, U)

BITSTREAM_DEFINE_FRAME64(demo_can_frame, DEMO_CAN_FRAME_FIELDS)

#define DEMO_FD_FRAME_FIELDS(X)          \
    X(seq,       uint32_t, 32, U)        \
    X(pitch_mdeg, int32_t, 21, S)        \
    X(roll_mdeg,  int32_t, 21, S)        \
    X(state,     uint8_t,   6, U)        \
    X(crc16,     uint16_t, 16, U)

BITSTREAM_DEFINE_FRAME_BUF(demo_fd_frame, 12u, DEMO_FD_FRAME_FIELDS)

int main(void)
{
    assert(demo_can_frame_total_bits == 64);
    assert(demo_can_frame_byte_len == 8);

    const demo_can_frame_t in64 = {
        .ch0 = -1024,
        .ch1 = 1023,
        .online = 3u,
        .mode = 13u,
        .yaw_rate = -32768,
        .flags = 0xABCDEu,
    };
    uint8_t raw8[8] = {0};
    demo_can_frame_t out64 = {0};
    demo_can_frame_pack(&in64, raw8);
    demo_can_frame_unpack(&out64, raw8);

    assert(out64.ch0 == in64.ch0);
    assert(out64.ch1 == in64.ch1);
    assert(out64.online == in64.online);
    assert(out64.mode == in64.mode);
    assert(out64.yaw_rate == in64.yaw_rate);
    assert(out64.flags == in64.flags);

    assert(demo_fd_frame_total_bits == 96);
    assert(demo_fd_frame_byte_len == 12);

    const demo_fd_frame_t in_fd = {
        .seq = 0xDEADBEEFu,
        .pitch_mdeg = -1048576,
        .roll_mdeg = 1048575,
        .state = 42u,
        .crc16 = 0x5A3Cu,
    };
    uint8_t raw12[12] = {0};
    demo_fd_frame_t out_fd = {0};
    demo_fd_frame_pack(&in_fd, raw12);
    demo_fd_frame_unpack(&out_fd, raw12);

    assert(out_fd.seq == in_fd.seq);
    assert(out_fd.pitch_mdeg == in_fd.pitch_mdeg);
    assert(out_fd.roll_mdeg == in_fd.roll_mdeg);
    assert(out_fd.state == in_fd.state);
    assert(out_fd.crc16 == in_fd.crc16);
    return 0;
}
