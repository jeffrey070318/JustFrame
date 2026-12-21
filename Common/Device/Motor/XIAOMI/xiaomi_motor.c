/**
 * @file xiaomi_motor.c
 * @brief 小米 CyberGear 微电机 CAN 扩展帧驱动实现。
 */

#include "xiaomi_motor.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define XIAOMI_P_MIN  (-12.5f)
#define XIAOMI_P_MAX  (12.5f)
#define XIAOMI_V_MIN  (-30.0f)
#define XIAOMI_V_MAX  (30.0f)
#define XIAOMI_KP_MIN (0.0f)
#define XIAOMI_KP_MAX (500.0f)
#define XIAOMI_KD_MIN (0.0f)
#define XIAOMI_KD_MAX (5.0f)
#define XIAOMI_T_MIN  (-12.0f)
#define XIAOMI_T_MAX  (12.0f)

static uint16_t float_to_u16(float x, float x_min, float x_max)
{
    const float clamped = math_clamp(x, x_min, x_max);
    return (uint16_t)lrintf(((clamped - x_min) / (x_max - x_min)) * 65535.0f);
}

static float u16_to_float(uint16_t u, float x_min, float x_max)
{
    return x_min + ((float)u / 65535.0f) * (x_max - x_min);
}

uint32_t xiaomi_motor_make_ext_id(uint8_t comm_type, uint16_t data2, uint8_t target_id)
{
    return (((uint32_t)(comm_type & 0x1Fu)) << 24) |
           (((uint32_t)data2) << 8) |
           (uint32_t)target_id;
}

static void xiaomi_motor_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    xiaomi_motor_t *m = (xiaomi_motor_t *)ctx;
    if (m == NULL || frame == NULL || !frame->is_ext || frame->len < 8u || frame->data == NULL)
        return;
    if (xiaomi_motor_parse_frame(m, frame->id, frame->data) && m->daemon != NULL)
        daemon_feed(m->daemon);
}

bsp_status_t xiaomi_motor_init(xiaomi_motor_t *m, const xiaomi_motor_cfg_t *cfg)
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

    /* 反馈帧 type=2，bit[15:8]=motor_id，bit[7:0]=master_id。 */
    const uint32_t rx_id = ((uint32_t)0x02u << 24) |
                           ((uint32_t)cfg->motor_id << 8) |
                           (uint32_t)cfg->master_id;
    const uint32_t rx_mask = 0x1F00FFFFu;

    const bsp_can_dev_cfg_t en_cfg = {
        .bus = cfg->bus,
        .tx_id = xiaomi_motor_make_ext_id(3u, cfg->master_id, cfg->motor_id),
        .rx_id = rx_id,
        .rx_mask = rx_mask,
        .is_ext = true,
        .is_fd = false,
        .rx_cb = xiaomi_motor_can_rx_cb,
        .ctx = m,
    };
    const bsp_can_dev_cfg_t dis_cfg = {
        .bus = cfg->bus,
        .tx_id = xiaomi_motor_make_ext_id(4u, cfg->master_id, cfg->motor_id),
        .is_ext = true,
    };
    const bsp_can_dev_cfg_t zero_cfg = {
        .bus = cfg->bus,
        .tx_id = xiaomi_motor_make_ext_id(6u, cfg->master_id, cfg->motor_id),
        .is_ext = true,
    };
    m->can_enable_dev = bsp_can_register(&en_cfg);
    m->can_disable_dev = bsp_can_register(&dis_cfg);
    m->can_zero_dev = bsp_can_register(&zero_cfg);
    if (m->can_enable_dev == NULL || m->can_disable_dev == NULL || m->can_zero_dev == NULL)
        return BSP_ERR_IO;

    m->initialized = true;
    return BSP_OK;
}

bsp_status_t xiaomi_motor_enable(xiaomi_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {0};
    return bsp_can_send(m->can_enable_dev, tx, 8u, 0u);
}

bsp_status_t xiaomi_motor_disable(xiaomi_motor_t *m, bool clear_fault)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {clear_fault ? 1u : 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(m->can_disable_dev, tx, 8u, 0u);
}

bsp_status_t xiaomi_motor_set_zero(xiaomi_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const uint8_t tx[8] = {1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(m->can_zero_dev, tx, 8u, 0u);
}

void xiaomi_motor_pack_mit(uint8_t motor_id, float pos_rad, float vel_rad_s,
                        float kp, float kd, float torque_nm,
                        uint32_t *ext_id_out, uint8_t data_out[8])
{
    const uint16_t t_u16 = float_to_u16(torque_nm, XIAOMI_T_MIN, XIAOMI_T_MAX);
    const uint16_t p_u16 = float_to_u16(pos_rad, XIAOMI_P_MIN, XIAOMI_P_MAX);
    const uint16_t v_u16 = float_to_u16(vel_rad_s, XIAOMI_V_MIN, XIAOMI_V_MAX);
    const uint16_t kp_u16 = float_to_u16(kp, XIAOMI_KP_MIN, XIAOMI_KP_MAX);
    const uint16_t kd_u16 = float_to_u16(kd, XIAOMI_KD_MIN, XIAOMI_KD_MAX);

    if (ext_id_out != NULL)
        *ext_id_out = xiaomi_motor_make_ext_id(1u, t_u16, motor_id);
    if (data_out != NULL)
    {
        data_out[0] = (uint8_t)(p_u16 >> 8);
        data_out[1] = (uint8_t)(p_u16 & 0xFFu);
        data_out[2] = (uint8_t)(v_u16 >> 8);
        data_out[3] = (uint8_t)(v_u16 & 0xFFu);
        data_out[4] = (uint8_t)(kp_u16 >> 8);
        data_out[5] = (uint8_t)(kp_u16 & 0xFFu);
        data_out[6] = (uint8_t)(kd_u16 >> 8);
        data_out[7] = (uint8_t)(kd_u16 & 0xFFu);
    }
}

bsp_status_t xiaomi_motor_send_mit(xiaomi_motor_t *m, float pos_rad, float vel_rad_s,
                                float kp, float kd, float torque_nm)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    uint32_t ext_id = 0u;
    uint8_t tx[8];
    xiaomi_motor_pack_mit(m->cfg.motor_id, pos_rad, vel_rad_s, kp, kd, torque_nm, &ext_id, tx);
    return bsp_can_send_ext_raw(m->cfg.bus, ext_id, tx, 8u);
}

bool xiaomi_motor_parse_frame(xiaomi_motor_t *m, uint32_t ext_id, const uint8_t data[8])
{
    if (m == NULL || data == NULL)
        return false;
    const uint8_t type = (uint8_t)((ext_id >> 24) & 0x1Fu);
    if (type != 2u)
        return false;

    const uint16_t p_raw = ((uint16_t)data[0] << 8) | data[1];
    const uint16_t v_raw = ((uint16_t)data[2] << 8) | data[3];
    const uint16_t t_raw = ((uint16_t)data[4] << 8) | data[5];
    const uint16_t temp_raw = ((uint16_t)data[6] << 8) | data[7];

    m->state.pos_rad = u16_to_float(p_raw, XIAOMI_P_MIN, XIAOMI_P_MAX);
    m->state.vel_rad_s = u16_to_float(v_raw, XIAOMI_V_MIN, XIAOMI_V_MAX);
    m->state.torque_nm = u16_to_float(t_raw, XIAOMI_T_MIN, XIAOMI_T_MAX);
    m->state.temp_c = (float)temp_raw * 0.1f;
    m->state.fault_bits = (uint8_t)((ext_id >> 16) & 0x3Fu);
    m->state.mode = (uint8_t)((ext_id >> 22) & 0x03u);
    m->state.rx_count += 1u;
    return true;
}

void xiaomi_motor_get_state(const xiaomi_motor_t *m, xiaomi_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;
    *out = m->state;
    out->online = (m->daemon != NULL) ? daemon_is_online(m->daemon) : (out->rx_count > 0u);
}
