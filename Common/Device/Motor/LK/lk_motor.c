/**
 * @file lk_motor.c
 * @brief 瓴控科技（LK / MF9025）CAN 电机驱动实现。
 */

#include "lk_motor.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define LK_CMD_MOTOR_OFF   0x80u
#define LK_CMD_MOTOR_ON    0x88u
#define LK_CMD_READ_STATE2 0x9Cu
#define LK_CMD_TORQUE_CTRL 0xA1u

static void lk_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    lk_motor_t *m = (lk_motor_t *)ctx;
    if (m == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;
    if (lk_motor_parse_frame(m, frame->data) && m->daemon != NULL)
        daemon_feed(m->daemon);
}

bsp_status_t lk_motor_init(lk_motor_t *m, const lk_motor_cfg_t *cfg)
{
    if (m == NULL || cfg == NULL || cfg->motor_id == 0u || cfg->motor_id > 32u)
        return BSP_ERR_INVALID_ARG;

    memset(m, 0, sizeof(*m));
    m->cfg = *cfg;
    if (m->cfg.iq_scale_a <= 0.0f)
        m->cfg.iq_scale_a = 33.0f;
    if (m->cfg.encoder_counts <= 0.0f)
        m->cfg.encoder_counts = 65536.0f;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {
            .timeout_ms = cfg->daemon_timeout_ms,
            .group = cfg->daemon_group,
        };
        m->daemon = daemon_register(&dcfg);
        if (m->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const uint32_t can_id = 0x140u + cfg->motor_id;
    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = can_id,
        .rx_id = can_id,
        .rx_mask = 0x7FFu,
        .rx_cb = lk_can_rx_cb,
        .ctx = m,
    };
    m->can_dev = bsp_can_register(&ccfg);
    if (m->can_dev == NULL)
        return BSP_ERR_IO;

    m->initialized = true;
    return BSP_OK;
}

bsp_status_t lk_motor_enable(lk_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {LK_CMD_MOTOR_ON, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(m->can_dev, tx, 8u, 0u);
}

bsp_status_t lk_motor_disable(lk_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {LK_CMD_MOTOR_OFF, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(m->can_dev, tx, 8u, 0u);
}

bsp_status_t lk_motor_set_torque_raw(lk_motor_t *m, int16_t iq_ctrl)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const int16_t cmd = m->cfg.reverse ? (int16_t)(-iq_ctrl) : iq_ctrl;
    const uint8_t tx[8] = {
        LK_CMD_TORQUE_CTRL, 0u, 0u, 0u,
        (uint8_t)((uint16_t)cmd & 0xFFu), (uint8_t)((uint16_t)cmd >> 8), 0u, 0u,
    };
    return bsp_can_send(m->can_dev, tx, 8u, 0u);
}

bsp_status_t lk_motor_set_current_a(lk_motor_t *m, float current_a)
{
    if (m == NULL || !m->initialized || !isfinite(current_a))
        return BSP_ERR_INVALID_ARG;
    const float raw_f = math_clamp((current_a / m->cfg.iq_scale_a) * 2048.0f, -2000.0f, 2000.0f);
    return lk_motor_set_torque_raw(m, (int16_t)lrintf(raw_f));
}

bsp_status_t lk_motor_send_multi4(bsp_can_bus_t bus, const int16_t iq_ctrl[4])
{
    if (iq_ctrl == NULL)
        return BSP_ERR_INVALID_ARG;
    uint8_t tx[8];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        tx[i * 2u] = (uint8_t)((uint16_t)iq_ctrl[i] & 0xFFu);
        tx[i * 2u + 1u] = (uint8_t)((uint16_t)iq_ctrl[i] >> 8);
    }
    return bsp_can_send_raw(bus, 0x280u, tx, 8u);
}

bool lk_motor_parse_frame(lk_motor_t *m, const uint8_t data[8])
{
    if (m == NULL || data == NULL)
        return false;
    const uint8_t cmd = data[0];
    if (cmd != LK_CMD_TORQUE_CTRL && cmd != LK_CMD_READ_STATE2 && cmd != 0xA2u && cmd != 0xA4u)
        return false;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    const int16_t iq = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    const int16_t spd_dps = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
    const uint16_t ecd = (uint16_t)data[6] | ((uint16_t)data[7] << 8);

    if (m->has_ecd)
    {
        const int32_t diff = (int32_t)ecd - (int32_t)m->last_ecd;
        const int32_t half = (int32_t)(0.5f * m->cfg.encoder_counts);
        if (diff < -half)
            m->state.rounds += 1;
        else if (diff > half)
            m->state.rounds -= 1;
    }
    m->last_ecd = ecd;
    m->has_ecd = true;

    m->state.temp_c = (int8_t)data[1];
    m->state.iq_raw = iq;
    m->state.current_a = sign * ((float)iq / 2048.0f) * m->cfg.iq_scale_a;
    m->state.vel_rad_s = sign * (float)spd_dps * MATH_DEG_TO_RAD;
    m->state.ecd_raw = ecd;
    m->state.angle_rad = ((float)ecd / m->cfg.encoder_counts) * MATH_TWO_PI;
    m->state.total_angle_rad = sign * ((float)m->state.rounds * MATH_TWO_PI + m->state.angle_rad);
    m->state.rx_count += 1u;
    return true;
}

void lk_motor_get_state(const lk_motor_t *m, lk_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;
    *out = m->state;
    out->online = (m->daemon != NULL) ? daemon_is_online(m->daemon) : (out->rx_count > 0u);
}
