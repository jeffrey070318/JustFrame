/**
 * @file test_remote.c
 * @brief 测试 DBUS、SBUS 与 VT13 三路遥控协议解码、异常拦截与串口注入联动。
 */

#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "dbus.h"
#include "dji_crc.h"
#include "mock_bsp.h"
#include "sbus.h"
#include "vt13.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void write_bits_le(uint8_t *buf, uint16_t bit_offset, uint8_t width, uint32_t val)
{
    for (uint8_t i = 0u; i < width; ++i)
    {
        const uint16_t b = (uint16_t)(bit_offset + i);
        if ((val & (1u << i)) != 0u)
            buf[b >> 3] |= (uint8_t)(1u << (b & 7u));
        else
            buf[b >> 3] &= (uint8_t)(~(1u << (b & 7u)));
    }
}

static void test_dbus_driver(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    dbus_t rc;
    const dbus_cfg_t cfg = {
        .port = BSP_UART_5,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(dbus_init(&rc, &cfg) == BSP_OK);

    uint8_t raw[DBUS_FRAME_SIZE] = {0};
    write_bits_le(raw, 0u, 11u, (uint32_t)(DBUS_CH_OFFSET + 330));
    write_bits_le(raw, 11u, 11u, (uint32_t)(DBUS_CH_OFFSET - 220));
    write_bits_le(raw, 22u, 11u, (uint32_t)(DBUS_CH_OFFSET + 110));
    write_bits_le(raw, 33u, 11u, (uint32_t)(DBUS_CH_OFFSET - 440));
    write_bits_le(raw, 44u, 2u, DBUS_SW_UP);
    write_bits_le(raw, 46u, 2u, DBUS_SW_MID);
    raw[14] = 0x55u;
    raw[15] = 0xAAu;
    write_bits_le(raw, 128u, 11u, (uint32_t)(DBUS_CH_OFFSET + 500));

    mock_bsp_uart_inject(BSP_UART_5, raw, DBUS_FRAME_SIZE);

    dbus_state_t st;
    dbus_get_state(&rc, &st);
    assert(st.valid && st.online);
    assert(st.ch[0] == 330 && st.ch[1] == -220 && st.ch[2] == 110 && st.ch[3] == -440);
    assert(st.s1 == DBUS_SW_UP && st.s2 == DBUS_SW_MID);
    assert(st.wheel == 500 && st.key_bits == 0xAA55u);

    /* 非法开关值 (0) 必须被拒绝。 */
    write_bits_le(raw, 44u, 2u, 0u);
    assert(!dbus_parse_frame(&st, raw, DBUS_FRAME_SIZE, 10u));
}

static void test_sbus_driver(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    sbus_t rc;
    const sbus_cfg_t cfg = {
        .port = BSP_UART_5,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(sbus_init(&rc, &cfg) == BSP_OK);

    uint8_t raw[SBUS_FRAME_SIZE] = {0};
    raw[0] = SBUS_HEADER_BYTE;
    raw[24] = SBUS_FOOTER_BYTE;
    for (uint8_t i = 0u; i < SBUS_CHANNEL_NUM; ++i)
        write_bits_le(raw, (uint16_t)(8u + 11u * i), 11u, (uint32_t)(200u + 50u * i));

    mock_bsp_uart_inject(BSP_UART_5, raw, SBUS_FRAME_SIZE);

    sbus_state_t st;
    sbus_get_state(&rc, &st);
    assert(st.valid && st.online && !st.failsafe);
    assert(st.ch[0] == 200u && st.ch[15] == 950u);

    /* failsafe 置位时解析成功但 online 必须为 false。 */
    raw[23] = 0x08u;
    mock_bsp_uart_inject(BSP_UART_5, raw, SBUS_FRAME_SIZE);
    sbus_get_state(&rc, &st);
    assert(st.failsafe && !st.online);
}

static void test_vt13_streaming(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    vt13_t rc;
    const vt13_cfg_t cfg = {
        .port = BSP_UART_7,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(vt13_init(&rc, &cfg) == BSP_OK);

    uint8_t frame[VT13_FRAME_SIZE] = {0};
    frame[0] = VT13_HEADER_0;
    frame[1] = VT13_HEADER_1;
    write_bits_le(frame, 16u, 11u, (uint32_t)(VT13_CH_OFFSET + 660));
    write_bits_le(frame, 27u, 11u, (uint32_t)(VT13_CH_OFFSET - 660));
    write_bits_le(frame, 38u, 11u, (uint32_t)(VT13_CH_OFFSET + 100));
    write_bits_le(frame, 49u, 11u, (uint32_t)(VT13_CH_OFFSET - 100));
    write_bits_le(frame, 60u, 2u, VT13_SW_S);
    write_bits_le(frame, 62u, 1u, 1u); /* pause */
    write_bits_le(frame, 65u, 11u, (uint32_t)(VT13_CH_OFFSET + 250));
    write_bits_le(frame, 76u, 1u, 1u); /* trigger */
    write_bits_le(frame, 128u, 2u, 1u); /* mouse_l */
    write_bits_le(frame, 136u, 16u, 0x1234u);

    const uint16_t crc = dji_crc16_ccitt_false(frame, 19u);
    frame[19] = (uint8_t)(crc & 0xFFu);
    frame[20] = (uint8_t)(crc >> 8);

    /* 带 3 字节前置噪声，分两次拆包注入。 */
    uint8_t stream[24] = {0x11u, 0xA9u, 0x99u};
    memcpy(stream + 3u, frame, VT13_FRAME_SIZE);
    mock_bsp_uart_inject(BSP_UART_7, stream, 10u);
    mock_bsp_uart_inject(BSP_UART_7, stream + 10u, 14u);

    vt13_state_t st;
    vt13_get_state(&rc, &st);
    assert(st.valid && st.online);
    assert(st.ch[0] == 660 && st.ch[1] == -660 && st.ch[2] == 100 && st.ch[3] == -100);
    assert(st.mode_sw == VT13_SW_S && st.pause == 1u && st.trigger == 1u);
    assert(st.wheel == 250 && st.mouse_l == 1u && st.key_bits == 0x1234u);

    /* 破坏 CRC16 字节后不应更新帧计数。 */
    frame[20] ^= 0xFFu;
    assert(vt13_feed_bytes(&rc, frame, VT13_FRAME_SIZE, 20u) == 0u);
    assert(rc.state.rx_count == 1u);
}

int main(void)
{
    test_dbus_driver();
    test_sbus_driver();
    test_vt13_streaming();
    return 0;
}
