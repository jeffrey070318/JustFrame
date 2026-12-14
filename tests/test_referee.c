/**
 * @file test_referee.c
 * @brief 测试大疆官方 CRC8/CRC16 与裁判系统流式解包（噪声过滤、粘包拆包、长度校验与回调）。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "dji_crc.h"
#include "mock_bsp.h"
#include "referee.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static uint16_t build_referee_frame(uint8_t *out, uint16_t cmd_id, uint8_t seq,
                                    const void *payload, uint16_t payload_len)
{
    out[0] = REFEREE_SOF;
    out[1] = (uint8_t)(payload_len & 0xFFu);
    out[2] = (uint8_t)(payload_len >> 8);
    out[3] = seq;
    dji_crc8_append(out, REFEREE_HEADER_LEN);

    out[5] = (uint8_t)(cmd_id & 0xFFu);
    out[6] = (uint8_t)(cmd_id >> 8);
    if (payload_len > 0u)
        memcpy(out + REFEREE_DATA_OFFSET, payload, payload_len);

    const uint16_t total = (uint16_t)(REFEREE_DATA_OFFSET + payload_len + REFEREE_TAIL_LEN);
    dji_crc16_append(out, total);
    return total;
}

static void on_referee_frame(uint16_t cmd_id, const uint8_t *payload,
                             uint16_t payload_len, void *ctx)
{
    (void)payload;
    (void)payload_len;
    uint32_t *cb_hits = (uint32_t *)ctx;
    if (cmd_id == REFEREE_CMD_ROBOT_STATUS || cmd_id == REFEREE_CMD_POWER_HEAT)
        (*cb_hits)++;
}

int main(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    uint32_t cb_hits = 0u;
    referee_t ref;
    const referee_cfg_t cfg = {
        .port = BSP_UART_1,
        .daemon_timeout_ms = 200u,
        .daemon_group = 1u,
        .frame_cb = on_referee_frame,
        .ctx = &cb_hits,
    };
    assert(referee_init(&ref, &cfg) == BSP_OK);

    const referee_robot_status_t rstat = {
        .robot_id = 3u,
        .robot_level = 2u,
        .current_hp = 180u,
        .maximum_hp = 200u,
        .shooter_cooling_value = 40u,
        .shooter_heat_limit = 240u,
        .chassis_power_limit_w = 80u,
        .power_output_bits = 0x07u,
    };
    const referee_power_heat_t pheat = {
        .chassis_voltage_mv = 24000u,
        .chassis_current_ma = 2500u,
        .chassis_power_w = 60.5f,
        .buffer_energy_j = 55u,
        .shooter_17mm_1_heat = 120u,
        .shooter_17mm_2_heat = 0u,
        .shooter_42mm_heat = 0u,
    };

    uint8_t stream[128];
    uint16_t pos = 0u;
    /* 前置噪声字节（含伪帧头 0xA5）。 */
    stream[pos++] = 0x00u;
    stream[pos++] = 0xA5u;
    stream[pos++] = 0xFFu;
    pos = (uint16_t)(pos + build_referee_frame(stream + pos, REFEREE_CMD_ROBOT_STATUS, 1u,
                                               &rstat, (uint16_t)sizeof(rstat)));
    pos = (uint16_t)(pos + build_referee_frame(stream + pos, REFEREE_CMD_POWER_HEAT, 2u,
                                               &pheat, (uint16_t)sizeof(pheat)));

    /* 分两段拆包注入，模拟串口 DMA 分片。 */
    mock_bsp_uart_inject(BSP_UART_1, stream, 12u);
    mock_bsp_uart_inject(BSP_UART_1, stream + 12u, (uint16_t)(pos - 12u));

    referee_state_t st;
    referee_get_state(&ref, &st);
    assert(st.online && st.rx_frame_count == 2u && cb_hits == 2u);
    assert(st.robot_status_seq == 1u && st.power_heat_seq == 1u);
    assert(st.robot_status.robot_id == 3u && st.robot_status.chassis_power_limit_w == 80u);
    assert(fabsf(st.power_heat.chassis_power_w - 60.5f) < 1e-3f);
    assert(st.power_heat.buffer_energy_j == 55u);

    /* 破坏 CRC16 的帧必须被丢弃。 */
    uint8_t bad_frame[32];
    const uint16_t bad_len = build_referee_frame(bad_frame, REFEREE_CMD_ROBOT_STATUS, 3u,
                                                 &rstat, (uint16_t)sizeof(rstat));
    bad_frame[bad_len - 1u] ^= 0x55u;
    assert(referee_feed_bytes(&ref, bad_frame, bad_len, 50u) == 0u);
    assert(ref.state.rx_frame_count == 2u);

    /* 长度不符的 0x0201 帧通过 CRC 但不得覆盖旧 robot_status。 */
    const uint8_t short_payload[4] = {9u, 9u, 9u, 9u};
    const uint16_t short_len = build_referee_frame(bad_frame, REFEREE_CMD_ROBOT_STATUS, 4u,
                                                   short_payload, 4u);
    assert(referee_feed_bytes(&ref, bad_frame, short_len, 60u) == 1u);
    referee_get_state(&ref, &st);
    assert(st.robot_status.robot_id == 3u);
    assert(st.robot_status_seq == 1u);
    return 0;
}
