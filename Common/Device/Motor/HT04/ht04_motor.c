/**
 * @file ht04_motor.c
 * @brief 海泰机电 HT04 关节电机 CAN MIT 驱动实现。
 */

#include "ht04_motor.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define HT04_P_MIN  (-95.5f)
#define HT04_P_MAX  (95.5f)
#define HT04_V_MIN  (-45.0f)
#define HT04_V_MAX  (45.0f)
#define HT04_KP_MIN (0.0f)
#define HT04_KP_MAX (500.0f)
#define HT04_KD_MIN (0.0f)
#define HT04_KD_MAX (5.0f)
#define HT04_T_MIN  (-18.0f)
#define HT04_T_MAX  (18.0f)

static uint16_t ht_float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    const float clamped = math_clamp(x, x_min, x_max);
    const float max_u = (float)((1u << bits) - 1u);
    return (uint16_t)lrintf(((clamped - x_min) / (x_max - x_min)) * max_u);
}

static float ht_uint_to_float(uint16_t u, float x_min, float x_max, uint8_t bits)
{
    const float max_u = (float)((1u << bits) - 1u);
    return x_min + ((float)u / max_u) * (x_max - x_min);
}

static void ht04_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    ht04_motor_t *m = (ht04_motor_t *)ctx;
    if (m == NULL || frame == NULL || frame->len < 6u || frame->data == NULL)
        return;
    if (ht04_parse_frame(m, frame->data) && m->daemon != NULL)
        daemon_feed(m->daemon);
}

bsp_status_t ht04_init(ht04_motor_t *m, const ht04_cfg_t *cfg)
{
    if (m == NULL || cfg == NULL)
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
        .tx_id = cfg->tx_id,
        .rx_id = cfg->rx_id,
        .rx_mask = 0x7FFu,
        .rx_cb = ht04_can_rx_cb,
        .ctx = m,
    };
    m->can_dev = bsp_can_register(&ccfg);
    if (m->can_dev == NULL)
        return BSP_ERR_IO;

    m->initialized = true;
    return BSP_OK;
}

static bsp_status_t ht04_send_cmd_byte(ht04_motor_t *m, uint8_t tail)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, tail};
    return bsp_can_send(m->can_dev, tx, 8u, 0u);
}

bsp_status_t ht04_enable(ht04_motor_t *m) { return ht04_send_cmd_byte(m, 0xFCu); }
bsp_status_t ht04_disable(ht04_motor_t *m) { return ht04_send_cmd_byte(m, 0xFDu); }
bsp_status_t ht04_set_zero(ht04_motor_t *m) { return ht04_send_cmd_byte(m, 0xFEu); }

bsp_status_t ht04_send_mit(ht04_motor_t *m, float pos_rad, float vel_rad_s,
                           float kp, float kd, float torque_nm)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    const float s = m->cfg.reverse ? -1.0f : 1.0f;
    const uint16_t p = ht_float_to_uint(s * pos_rad, HT04_P_MIN, HT04_P_MAX, 16u);
    const uint16_t v = ht_float_to_uint(s * vel_rad_s, HT04_V_MIN, HT04_V_MAX, 12u);
    const uint16_t kp_u = ht_float_to_uint(kp, HT04_KP_MIN, HT04_KP_MAX, 12u);
    const uint16_t kd_u = ht_float_to_uint(kd, HT04_KD_MIN, HT04_KD_MAX, 12u);
    const uint16_t t = ht_float_to_uint(s * torque_nm, HT04_T_MIN, HT04_T_MAX, 12u);

    const uint8_t tx[8] = {
        (uint8_t)(p >> 8),
        (uint8_t)(p & 0xFFu),
        (uint8_t)(v >> 4),
        (uint8_t)(((v & 0x0Fu) << 4) | (kp_u >> 8)),
        (uint8_t)(kp_u & 0xFFu),
        (uint8_t)(kd_u >> 4),
        (uint8_t)(((kd_u & 0x0Fu) << 4) | (t >> 8)),
        (uint8_t)(t & 0xFFu),
    };
    return bsp_can_send(m->can_dev, tx, 8u, 0u);
}

bool ht04_parse_frame(ht04_motor_t *m, const uint8_t data[6])
{
    if (m == NULL || data == NULL)
        return false;

    const float s = m->cfg.reverse ? -1.0f : 1.0f;
    const uint16_t p_u = ((uint16_t)data[1] << 8) | data[2];
    const uint16_t v_u = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    const uint16_t t_u = (((uint16_t)data[4] & 0x0Fu) << 8) | data[5];

    m->state.motor_id = data[0];
    m->state.pos_rad = s * ht_uint_to_float(p_u, HT04_P_MIN, HT04_P_MAX, 16u);
    m->state.vel_rad_s = s * ht_uint_to_float(v_u, HT04_V_MIN, HT04_V_MAX, 12u);
    m->state.torque_nm = s * ht_uint_to_float(t_u, HT04_T_MIN, HT04_T_MAX, 12u);
    m->state.rx_count += 1u;
    return true;
}

void ht04_get_state(const ht04_motor_t *m, ht04_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;
    *out = m->state;
    out->online = (m->daemon != NULL) ? daemon_is_online(m->daemon) : (out->rx_count > 0u);
}
