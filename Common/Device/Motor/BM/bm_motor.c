/**
 * @file bm_motor.c
 * @brief 本末科技直驱轮毂电机 CAN 驱动实现。
 */

#include "bm_motor.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

static void bm_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    bm_motor_t *m = (bm_motor_t *)ctx;
    if (m == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;
    if (bm_motor_parse_frame(m, frame->data) && m->daemon != NULL)
        daemon_feed(m->daemon);
}

bsp_status_t bm_motor_init(bm_motor_t *m, const bm_motor_cfg_t *cfg)
{
    if (m == NULL || cfg == NULL || cfg->motor_id == 0u || cfg->motor_id > 8u)
        return BSP_ERR_INVALID_ARG;

    memset(m, 0, sizeof(*m));
    m->cfg = *cfg;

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

    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = (cfg->motor_id <= 4u) ? 0x32u : 0x33u,
        .rx_id = 0x96u + cfg->motor_id,
        .rx_mask = 0x7FFu,
        .rx_cb = bm_can_rx_cb,
        .ctx = m,
    };
    m->can_dev = bsp_can_register(&ccfg);
    if (m->can_dev == NULL)
        return BSP_ERR_IO;

    m->initialized = true;
    return BSP_OK;
}

bsp_status_t bm_motor_set_modes(bsp_can_bus_t bus, const uint8_t modes[8])
{
    if (modes == NULL)
        return BSP_ERR_INVALID_ARG;
    return bsp_can_send_raw(bus, 0x105u, modes, 8u);
}

bsp_status_t bm_motor_send_group(bsp_can_bus_t bus, uint8_t group, const int16_t cmds[4])
{
    if (cmds == NULL || group > 1u)
        return BSP_ERR_INVALID_ARG;
    uint8_t tx[8];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        tx[i * 2u] = (uint8_t)((uint16_t)cmds[i] >> 8);
        tx[i * 2u + 1u] = (uint8_t)((uint16_t)cmds[i] & 0xFFu);
    }
    return bsp_can_send_raw(bus, (group == 0u) ? 0x32u : 0x33u, tx, 8u);
}

bool bm_motor_parse_frame(bm_motor_t *m, const uint8_t data[8])
{
    if (m == NULL || data == NULL)
        return false;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    /* M1502D 标准反馈：大端 0.1 rpm、电流(32767->55A)、15位位置(0..32767)、故障码与模式。 */
    const int16_t rpm_x10 = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    const int16_t cur_raw = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    const uint16_t ecd = (uint16_t)(((uint16_t)data[4] << 8) | data[5]);

    if (m->has_ecd)
    {
        const int32_t diff = (int32_t)ecd - (int32_t)m->last_ecd;
        if (diff < -16384)
            m->state.rounds += 1;
        else if (diff > 16384)
            m->state.rounds -= 1;
    }
    m->last_ecd = ecd;
    m->has_ecd = true;

    m->state.vel_rad_s = sign * ((float)rpm_x10 * 0.1f) * (MATH_TWO_PI / 60.0f);
    m->state.current_a = sign * ((float)cur_raw / 32767.0f) * 55.0f;
    m->state.angle_rad = ((float)ecd / 32768.0f) * MATH_TWO_PI;
    m->state.total_angle_rad = sign * ((float)m->state.rounds * MATH_TWO_PI + m->state.angle_rad);
    m->state.fault_code = data[6];
    m->state.mode = data[7];
    m->state.rx_count += 1u;
    return true;
}

void bm_motor_get_state(const bm_motor_t *m, bm_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;
    *out = m->state;
    out->online = (m->daemon != NULL) ? daemon_is_online(m->daemon) : (out->rx_count > 0u);
}
