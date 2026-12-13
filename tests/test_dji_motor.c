/**
 * @file test_dji_motor.c
 * @brief 测试 DJI 电机反馈解码、多圈累计、反转减速比、冲突拦截与合帧发送。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "bsp_dwt.h"
#include "daemon.h"
#include "dji_motor.h"
#include "mock_bsp.h"

static uint32_t mock_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void pack_dji_fb(uint8_t out[8], uint16_t ecd, int16_t rpm, int16_t curr, uint8_t temp)
{
    out[0] = (uint8_t)(ecd >> 8);
    out[1] = (uint8_t)(ecd & 0xFFu);
    out[2] = (uint8_t)((uint16_t)rpm >> 8);
    out[3] = (uint8_t)((uint16_t)rpm & 0xFFu);
    out[4] = (uint8_t)((uint16_t)curr >> 8);
    out[5] = (uint8_t)((uint16_t)curr & 0xFFu);
    out[6] = temp;
    out[7] = 0u;
}

int main(void)
{
    mock_bsp_reset();
    daemon_init(mock_clock_ms);
    dji_motor_reset_registry();

    dji_motor_t m1;
    const dji_motor_cfg_t cfg1 = {
        .bus = BSP_CAN_BUS_2,
        .motor_id = 1u,
        .type = DJI_MOTOR_M3508,
        .gear_ratio = 19.0f,
        .reverse = false,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(dji_motor_init(&m1, &cfg1) == BSP_OK);
    assert(m1.rx_id == 0x201u && m1.tx_group_id == 0x200u && m1.tx_slot == 0u);

    /* 同总线同 ID 重复注册必须拒绝。 */
    dji_motor_t dup;
    assert(dji_motor_init(&dup, &cfg1) == BSP_ERR_INVALID_ARG);

    /* 同组第 2 号反转电机。 */
    dji_motor_t m2;
    const dji_motor_cfg_t cfg2 = {
        .bus = BSP_CAN_BUS_2,
        .motor_id = 2u,
        .type = DJI_MOTOR_M3508,
        .gear_ratio = 1.0f,
        .reverse = true,
        .daemon_timeout_ms = 50u,
        .daemon_group = 1u,
    };
    assert(dji_motor_init(&m2, &cfg2) == BSP_OK);

    /* 注入跨零正转与反转两帧，检验多圈累计、单位换算与 daemon 喂狗。 */
    uint8_t fb[8];
    pack_dji_fb(fb, 8000u, 1900, 8192, 35u);
    mock_bsp_can_inject(BSP_CAN_BUS_2, 0x201u, fb, 8u);

    mock_bsp_dwt_advance_ms(5u);
    pack_dji_fb(fb, 100u, 1900, 8192, 36u);
    mock_bsp_can_inject(BSP_CAN_BUS_2, 0x201u, fb, 8u);

    dji_motor_state_t st1;
    dji_motor_get_state(&m1, &st1);
    assert(st1.valid && st1.online);
    assert(st1.total_rounds == 1);
    assert(st1.temp_c == 36u);
    assert(fabsf(st1.current_a - 10.0f) < 0.01f);
    assert(fabsf(st1.vel_rad_s - (100.0f * 6.2831853f / 60.0f)) < 0.02f);

    /* 喂 m2 一帧使其在线并开启使能。 */
    pack_dji_fb(fb, 4096u, 600, 4096, 30u);
    mock_bsp_can_inject(BSP_CAN_BUS_2, 0x202u, fb, 8u);
    dji_motor_state_t st2;
    dji_motor_get_state(&m2, &st2);
    assert(st2.online && st2.vel_rad_s < 0.0f && st2.current_a < 0.0f);

    /* 未使能时合帧必须强制发 0。 */
    assert(dji_motor_set_current_a(&m1, 5.0f) == BSP_OK);
    assert(dji_motor_flush_all() == BSP_OK);
    assert(mock_bsp_can_tx_count() == 1u);
    const mock_can_tx_record_t *tx0 = mock_bsp_can_tx_at(0u);
    assert(tx0->id == 0x200u && tx0->data[0] == 0u && tx0->data[1] == 0u);

    /* 使能后 m1 发 +10 A (+8192)，m2 反向发 +5 A (-4096)。 */
    mock_bsp_can_clear_tx();
    dji_motor_set_enable(&m1, true);
    dji_motor_set_enable(&m2, true);
    assert(dji_motor_set_current_a(&m1, 10.0f) == BSP_OK);
    assert(dji_motor_set_current_a(&m2, 5.0f) == BSP_OK);
    assert(dji_motor_flush_all() == BSP_OK);
    assert(mock_bsp_can_tx_count() == 1u);

    const mock_can_tx_record_t *tx1 = mock_bsp_can_tx_at(0u);
    const int16_t slot0 = (int16_t)(((uint16_t)tx1->data[0] << 8) | tx1->data[1]);
    const int16_t slot1 = (int16_t)(((uint16_t)tx1->data[2] << 8) | tx1->data[3]);
    assert(slot0 == 8192);
    assert(slot1 == -4096);

    /* 超时掉线后，即便 enabled=true 也必须自动卸力发 0。 */
    mock_bsp_dwt_advance_ms(60u);
    daemon_poll();
    mock_bsp_can_clear_tx();
    assert(dji_motor_flush_all() == BSP_OK);
    const mock_can_tx_record_t *tx2 = mock_bsp_can_tx_at(0u);
    assert(tx2->data[0] == 0u && tx2->data[1] == 0u && tx2->data[2] == 0u && tx2->data[3] == 0u);

    /* GM6020 电压模式不支持安培电流接口。 */
    dji_motor_t g6020;
    const dji_motor_cfg_t cfg_g = {
        .bus = BSP_CAN_BUS_1,
        .motor_id = 1u,
        .type = DJI_MOTOR_GM6020_VOLT,
        .gear_ratio = 1.0f,
    };
    assert(dji_motor_init(&g6020, &cfg_g) == BSP_OK);
    assert(g6020.rx_id == 0x205u && g6020.tx_group_id == 0x1FFu);
    assert(dji_motor_set_current_a(&g6020, 1.0f) == BSP_ERR_UNSUPPORTED);
    return 0;
}
