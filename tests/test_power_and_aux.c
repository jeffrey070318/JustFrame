/**
 * @file test_power_and_aux.c
 * @brief 测试超级电容、VOFA 波形协议与 WS2812 SPI 编码驱动。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "mock_bsp.h"
#include "supercap.h"
#include "vofa.h"
#include "ws2812.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

int main(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    /* 超级电容收发测试 */
    supercap_t cap;
    const supercap_cfg_t cap_cfg = {
        .bus = BSP_CAN_BUS_2,
        .tx_id = 0u,
        .rx_id = 0u,
        .daemon_timeout_ms = 200u,
        .daemon_group = 1u,
    };
    assert(supercap_init(&cap, &cap_cfg) == BSP_OK);

    const supercap_rx_frame_t fb = {
        .status_code = 0x81u, /* output_enabled=1, new_format=1 */
        .chassis_power_w = 55.25f,
        .chassis_power_limit_w = 80u,
        .cap_energy_raw = 200u,
    };
    uint8_t raw8[8];
    memcpy(raw8, &fb, 8u);
    mock_bsp_can_inject(BSP_CAN_BUS_2, SUPERCAP_DEFAULT_RX_ID, raw8, 8u);

    supercap_state_t st;
    supercap_get_state(&cap, &st);
    assert(st.valid && st.online && st.output_enabled && st.new_format);
    assert(fabsf(st.chassis_power_w - 55.25f) < 1e-3f);
    assert(st.chassis_power_limit_w == 80u);
    assert(fabsf(st.energy_ratio - 0.8f) < 1e-3f);

    const supercap_tx_frame_t ctrl = {
        .enable_dcdc = 1u,
        .referee_power_limit_w = 80u,
        .referee_energy_buffer_j = 60u,
        .active_charge_limit_ratio = 220u,
    };
    assert(supercap_send_ctrl(&cap, &ctrl) == BSP_OK);
    assert(mock_bsp_can_tx_count() == 1u);
    assert(mock_bsp_can_tx_at(0u)->id == SUPERCAP_DEFAULT_TX_ID);

    /* VOFA JustFloat & FireWater 编码测试 */
    const float ch[2] = {1.25f, -2.5f};
    uint8_t jf_buf[16];
    assert(vofa_pack_justfloat(ch, 2u, jf_buf, sizeof(jf_buf)) == 12u);
    assert(jf_buf[8] == 0x00u && jf_buf[9] == 0x00u && jf_buf[10] == 0x80u && jf_buf[11] == 0x7Fu);

    char fw_buf[64];
    const uint16_t fw_len = vofa_pack_firewater(ch, 2u, fw_buf, sizeof(fw_buf));
    assert(fw_len > 0u && strcmp(fw_buf, "1.2500,-2.5000\n") == 0);

    /* WS2812 SPI GRB 编码测试 */
    uint8_t led_raw[WS2812_BYTES_PER_LED];
    ws2812_encode_rgb(0x00u, 0xFFu, 0x00u, led_raw);
    assert(led_raw[0] == 0xCCu && led_raw[3] == 0xCCu); /* G = 0xFF */
    assert(led_raw[4] == 0x88u && led_raw[8] == 0x88u); /* R = 0, B = 0 */

    static uint8_t s_led_buf[WS2812_BUF_SIZE(2u)];
    ws2812_t led;
    const ws2812_cfg_t lcfg = {
        .spi_bus = BSP_SPI_6,
        .spi_mode = BSP_SPI_MODE_BLOCKING,
        .led_count = 2u,
        .tx_buf = s_led_buf,
        .tx_buf_size = sizeof(s_led_buf),
    };
    assert(ws2812_init(&led, &lcfg) == BSP_OK);
    assert(ws2812_set_pixel(&led, 0u, 255u, 0u, 0u) == BSP_OK);
    assert(ws2812_flush(&led) == BSP_OK);
    return 0;
}
