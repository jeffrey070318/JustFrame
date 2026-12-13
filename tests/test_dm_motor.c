/**
 * @file test_dm_motor.c
 * @brief 测试达妙电机多量程实例共存、MIT 限幅编解码、控制命令与单帧毛刺拦截。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "dm_motor.h"
#include "mock_bsp.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void build_dm_fb(const dm_motor_limits_t *lim, uint8_t id, uint8_t state,
                        float pos, float vel, float tor, uint8_t t_mos, uint8_t t_rot,
                        uint8_t out[8])
{
    const uint32_t p = (uint32_t)((pos + lim->pos_max_rad) * 65535.0f / (2.0f * lim->pos_max_rad));
    const uint32_t v = (uint32_t)((vel + lim->vel_max_rad_s) * 4095.0f / (2.0f * lim->vel_max_rad_s));
    const uint32_t t = (uint32_t)((tor + lim->torque_max_nm) * 4095.0f / (2.0f * lim->torque_max_nm));

    out[0] = (uint8_t)((state << 4) | (id & 0x0Fu));
    out[1] = (uint8_t)(p >> 8);
    out[2] = (uint8_t)(p & 0xFFu);
    out[3] = (uint8_t)(v >> 4);
    out[4] = (uint8_t)(((v & 0x0Fu) << 4) | ((t >> 8) & 0x0Fu));
    out[5] = (uint8_t)(t & 0xFFu);
    out[6] = t_mos;
    out[7] = t_rot;
}

int main(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);

    /* 同总线同时挂载不同量程的 DM8009 与 DM4310。 */
    dm_motor_t dm8009;
    const dm_motor_cfg_t cfg_8009 = {
        .bus = BSP_CAN_BUS_1,
        .tx_id = 0x01u,
        .rx_id = 0x11u,
        .mode = DM_MODE_MIT,
        .limits = DM_MOTOR_LIMITS_8009,
        .torque_limit_nm = 18.0f,
        .reverse = false,
        .daemon_timeout_ms = 40u,
        .daemon_group = 1u,
    };
    assert(dm_motor_init(&dm8009, &cfg_8009) == BSP_OK);

    dm_motor_t dm4310;
    const dm_motor_cfg_t cfg_4310 = {
        .bus = BSP_CAN_BUS_1,
        .tx_id = 0x02u,
        .rx_id = 0x12u,
        .mode = DM_MODE_MIT,
        .limits = DM_MOTOR_LIMITS_4310,
        .torque_limit_nm = 6.0f,
        .reverse = true,
        .daemon_timeout_ms = 40u,
        .daemon_group = 2u,
    };
    assert(dm_motor_init(&dm4310, &cfg_4310) == BSP_OK);

    /* 使能与清错指令校验。 */
    assert(dm_motor_enable(&dm8009) == BSP_OK);
    assert(dm_motor_clear_error(&dm4310) == BSP_OK);
    assert(mock_bsp_can_tx_count() == 2u);
    assert(mock_bsp_can_tx_at(0u)->id == 0x01u && mock_bsp_can_tx_at(0u)->data[7] == 0xFCu);
    assert(mock_bsp_can_tx_at(1u)->id == 0x02u && mock_bsp_can_tx_at(1u)->data[7] == 0xFBu);

    /* 超限力矩发送应限幅至 torque_limit_nm 且不翻转符号；NaN 必须被拒绝。 */
    mock_bsp_can_clear_tx();
    assert(dm_motor_send_torque(&dm8009, NAN) == BSP_ERR_INVALID_ARG);
    assert(mock_bsp_can_tx_count() == 0u);

    assert(dm_motor_send_torque(&dm8009, 50.0f) == BSP_OK);
    const mock_can_tx_record_t *tx_t = mock_bsp_can_tx_at(0u);
    const uint32_t tor_raw = (((uint32_t)(tx_t->data[6] & 0x0Fu)) << 8) | tx_t->data[7];
    const float tor_decoded = ((float)tor_raw * 60.0f / 4095.0f) - 30.0f;
    assert(fabsf(tor_decoded - 18.0f) < 0.05f);

    /* 正常反馈与单帧毛刺拦截测试。 */
    uint8_t fb[8];
    mock_bsp_dwt_set_us(10000u);
    build_dm_fb(&cfg_8009.limits, 1u, DM_STATE_ENABLED, 0.5f, 1.0f, 2.5f, 41u, 48u, fb);
    mock_bsp_can_inject(BSP_CAN_BUS_1, 0x11u, fb, 8u);

    dm_motor_state_t st;
    dm_motor_get_state(&dm8009, &st);
    assert(st.valid && st.online && st.err_state == DM_STATE_ENABLED);
    assert(fabsf(st.pos_rad - 0.5f) < 0.01f);
    assert(fabsf(st.torque_nm - 2.5f) < 0.05f);

    /* 2 ms 后突跳 3.0 rad：单帧应被拦截，保持旧位置 0.5 rad 且 glitch_count == 1。 */
    mock_bsp_dwt_advance_ms(2u);
    build_dm_fb(&cfg_8009.limits, 1u, DM_STATE_ENABLED, 3.5f, 1.0f, 2.5f, 42u, 49u, fb);
    mock_bsp_can_inject(BSP_CAN_BUS_1, 0x11u, fb, 8u);
    dm_motor_get_state(&dm8009, &st);
    assert(st.glitch_count == 1u);
    assert(fabsf(st.pos_rad - 0.5f) < 0.01f);

    /* 连续第二帧确认 3.5 rad：重同步成功。 */
    mock_bsp_dwt_advance_ms(2u);
    mock_bsp_can_inject(BSP_CAN_BUS_1, 0x11u, fb, 8u);
    dm_motor_get_state(&dm8009, &st);
    assert(fabsf(st.pos_rad - 3.5f) < 0.01f);

    /* DM4310 反转实例反馈符号验证。 */
    build_dm_fb(&cfg_4310.limits, 2u, DM_STATE_ENABLED, 2.0f, 3.0f, 4.0f, 30u, 35u, fb);
    mock_bsp_can_inject(BSP_CAN_BUS_1, 0x12u, fb, 8u);
    dm_motor_get_state(&dm4310, &st);
    assert(fabsf(st.pos_rad + 2.0f) < 0.01f);
    assert(fabsf(st.vel_rad_s + 3.0f) < 0.05f);
    assert(fabsf(st.torque_nm + 4.0f) < 0.05f);
    return 0;
}
