/**
 * @file lz_motor.c
 * @brief 灵足时代（RobStride RS00~RS06）一体化关节电机双协议 CAN 驱动实现。
 */

#include "lz_motor.h"
#include "bsp_dwt.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define LZ_LOCK()   taskENTER_CRITICAL()
#define LZ_UNLOCK() taskEXIT_CRITICAL()
#else
#define LZ_LOCK()   ((void)0)
#define LZ_UNLOCK() ((void)0)
#endif

static uint16_t lz_float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    const float clamped = math_clamp(x, x_min, x_max);
    const uint32_t span = (1u << bits) - 1u;
    return (uint16_t)lrintf(((clamped - x_min) / (x_max - x_min)) * (float)span);
}

static float lz_uint_to_float(uint16_t x, float x_min, float x_max, uint8_t bits)
{
    const uint32_t span = (1u << bits) - 1u;
    return x_min + ((float)(x & span) / (float)span) * (x_max - x_min);
}

lz_motor_limits_t lz_motor_default_limits(lz_motor_model_t model)
{
    switch (model)
    {
    case LZ_MODEL_RS00:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 33.0f, .t_max = 14.0f, .kp_max = 500.0f, .kd_max = 5.0f};
    case LZ_MODEL_RS01:
        return (lz_motor_limits_t){.p_max = 12.5f, .v_max = 44.0f, .t_max = 17.0f, .kp_max = 500.0f, .kd_max = 5.0f};
    case LZ_MODEL_RS02:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 44.0f, .t_max = 17.0f, .kp_max = 500.0f, .kd_max = 5.0f};
    case LZ_MODEL_RS03:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 20.0f, .t_max = 60.0f, .kp_max = 5000.0f, .kd_max = 100.0f};
    case LZ_MODEL_RS04:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 15.0f, .t_max = 120.0f, .kp_max = 5000.0f, .kd_max = 100.0f};
    case LZ_MODEL_RS05:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 50.0f, .t_max = 5.5f, .kp_max = 500.0f, .kd_max = 5.0f};
    case LZ_MODEL_RS06:
        return (lz_motor_limits_t){.p_max = 12.57f, .v_max = 50.0f, .t_max = 36.0f, .kp_max = 5000.0f, .kd_max = 100.0f};
    default:
        return (lz_motor_limits_t){.p_max = 12.5f, .v_max = 44.0f, .t_max = 17.0f, .kp_max = 500.0f, .kd_max = 5.0f};
    }
}

uint32_t lz_motor_make_ext_id(uint8_t comm_type, uint16_t data2, uint8_t target_id)
{
    return (((uint32_t)(comm_type & 0x1Fu)) << 24) |
           (((uint32_t)data2) << 8) |
           (uint32_t)target_id;
}

uint8_t lz_motor_map_mit_faults(uint16_t fault16)
{
    uint8_t f8 = 0u;
    if ((fault16 & (1u << 14)) != 0u) f8 |= LZ_FAULT_OVERLOAD;
    if ((fault16 & (1u << 7)) != 0u)  f8 |= LZ_FAULT_UNCALIBRATED;
    if ((fault16 & (1u << 3)) != 0u)  f8 |= LZ_FAULT_ENCODER;
    if ((fault16 & (1u << 2)) != 0u)  f8 |= LZ_FAULT_UNDERVOLT;
    if ((fault16 & (1u << 1)) != 0u)  f8 |= LZ_FAULT_DRIVER;
    if ((fault16 & (1u << 0)) != 0u)  f8 |= LZ_FAULT_OVERTEMP;
    return f8;
}

static bool limits_valid(const lz_motor_limits_t *l)
{
    return (l->p_max > 0.0f) && (l->v_max > 0.0f) && (l->t_max > 0.0f) &&
           (l->kp_max > 0.0f) && (l->kd_max > 0.0f);
}

static bsp_status_t lz_send_private(const lz_motor_t *m, uint8_t comm_type,
                                    uint16_t data2, const uint8_t data[8])
{
    const uint32_t ext_id = lz_motor_make_ext_id(comm_type, data2, m->cfg.motor_id);
    return bsp_can_send_ext_raw(m->cfg.bus, ext_id, data, 8u);
}

static void lz_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    lz_motor_t *m = (lz_motor_t *)ctx;
    if (m == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (lz_motor_parse_frame(m, frame->id, frame->is_ext, frame->data, now_ms) && m->daemon != NULL)
        daemon_feed(m->daemon);
}

bsp_status_t lz_motor_init(lz_motor_t *m, const lz_motor_cfg_t *cfg)
{
    if (m == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    if (cfg->proto != LZ_PROTO_PRIVATE && cfg->proto != LZ_PROTO_MIT)
        return BSP_ERR_INVALID_ARG;
    if (cfg->proto == LZ_PROTO_MIT && cfg->motor_id > 0x7Fu)
        return BSP_ERR_INVALID_ARG;

    memset(m, 0, sizeof(*m));
    m->cfg = *cfg;
    if (m->cfg.master_id == 0u)
        m->cfg.master_id = 0xFDu;

    m->limits = limits_valid(&cfg->limits) ? cfg->limits : lz_motor_default_limits(cfg->model);
    if (!limits_valid(&m->limits))
        return BSP_ERR_INVALID_ARG;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {.timeout_ms = cfg->daemon_timeout_ms, .group = cfg->daemon_group};
        m->daemon = daemon_register(&dcfg);
        if (m->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bool is_private = (cfg->proto == LZ_PROTO_PRIVATE);
    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = is_private ? lz_motor_make_ext_id(LZ_TYPE_ENABLE, m->cfg.master_id, m->cfg.motor_id)
                            : (uint32_t)m->cfg.motor_id,
        .rx_id = is_private ? (((uint32_t)m->cfg.motor_id) << 8) : (uint32_t)m->cfg.master_id,
        .rx_mask = is_private ? 0x0000FF00u : 0x00FFu,
        .is_ext = is_private,
        .is_fd = false,
        .rx_cb = lz_can_rx_cb,
        .ctx = m,
    };
    m->can_rx_dev = bsp_can_register(&ccfg);
    if (m->can_rx_dev == NULL)
        return BSP_ERR_IO;

    m->initialized = true;
    return BSP_OK;
}

bsp_status_t lz_motor_enable(lz_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFCu};
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint8_t tx[8] = {0};
    return lz_send_private(m, LZ_TYPE_ENABLE, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_disable(lz_motor_t *m, bool clear_error)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFDu};
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint8_t tx[8] = {clear_error ? 1u : 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return lz_send_private(m, LZ_TYPE_STOP, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_zero(lz_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFEu};
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint8_t tx[8] = {1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return lz_send_private(m, LZ_TYPE_SET_ZERO, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_send_motion(lz_motor_t *m, float torque_nm, float pos_rad,
                                   float vel_rad_s, float kp, float kd)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    const float raw_pos = sign * pos_rad + m->cfg.zero_offset_rad;
    const float raw_vel = sign * vel_rad_s;
    const float raw_tau = sign * torque_nm;
    const lz_motor_limits_t *l = &m->limits;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        const uint16_t p_u = lz_float_to_uint(raw_pos, -l->p_max, l->p_max, 16u);
        const uint16_t v_u = lz_float_to_uint(raw_vel, -l->v_max, l->v_max, 12u);
        const uint16_t kp_u = lz_float_to_uint(kp, 0.0f, l->kp_max, 12u);
        const uint16_t kd_u = lz_float_to_uint(kd, 0.0f, l->kd_max, 12u);
        const uint16_t t_u = lz_float_to_uint(raw_tau, -l->t_max, l->t_max, 12u);

        const uint8_t tx[8] = {
            (uint8_t)(p_u >> 8),
            (uint8_t)(p_u & 0xFFu),
            (uint8_t)(v_u >> 4),
            (uint8_t)(((v_u & 0x0Fu) << 4) | (kp_u >> 8)),
            (uint8_t)(kp_u & 0xFFu),
            (uint8_t)(kd_u >> 4),
            (uint8_t)(((kd_u & 0x0Fu) << 4) | (t_u >> 8)),
            (uint8_t)(t_u & 0xFFu),
        };
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint16_t t_u = lz_float_to_uint(raw_tau, -l->t_max, l->t_max, 16u);
    const uint16_t p_u = lz_float_to_uint(raw_pos, -l->p_max, l->p_max, 16u);
    const uint16_t v_u = lz_float_to_uint(raw_vel, -l->v_max, l->v_max, 16u);
    const uint16_t kp_u = lz_float_to_uint(kp, 0.0f, l->kp_max, 16u);
    const uint16_t kd_u = lz_float_to_uint(kd, 0.0f, l->kd_max, 16u);

    const uint8_t tx[8] = {
        (uint8_t)(p_u >> 8), (uint8_t)(p_u & 0xFFu),
        (uint8_t)(v_u >> 8), (uint8_t)(v_u & 0xFFu),
        (uint8_t)(kp_u >> 8), (uint8_t)(kp_u & 0xFFu),
        (uint8_t)(kd_u >> 8), (uint8_t)(kd_u & 0xFFu),
    };
    return lz_send_private(m, LZ_TYPE_MOTION_CTRL, t_u, tx);
}

bsp_status_t lz_motor_write_param_u8(lz_motor_t *m, uint16_t index, uint8_t value)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;

    const uint8_t tx[8] = {
        (uint8_t)(index & 0xFFu), (uint8_t)(index >> 8), 0u, 0u,
        value, 0u, 0u, 0u,
    };
    return lz_send_private(m, LZ_TYPE_SET_PARAM, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_write_param_f32(lz_motor_t *m, uint16_t index, float value)
{
    if (m == NULL || !m->initialized || !isfinite(value))
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;

    uint8_t tx[8] = {(uint8_t)(index & 0xFFu), (uint8_t)(index >> 8), 0u, 0u, 0u, 0u, 0u, 0u};
    memcpy(&tx[4], &value, 4u);
    return lz_send_private(m, LZ_TYPE_SET_PARAM, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_read_param(lz_motor_t *m, uint16_t index)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;

    const uint8_t tx[8] = {(uint8_t)(index & 0xFFu), (uint8_t)(index >> 8), 0u, 0u, 0u, 0u, 0u, 0u};
    return lz_send_private(m, LZ_TYPE_GET_PARAM, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_run_mode(lz_motor_t *m, lz_motor_run_mode_t mode)
{
    return lz_motor_write_param_u8(m, LZ_PARAM_RUN_MODE, (uint8_t)mode);
}

bsp_status_t lz_motor_send_pos_pp(lz_motor_t *m, float pos_rad,
                                   float max_vel_rad_s, float acc_rad_s2)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    if (max_vel_rad_s > 0.0f)
    {
        const bsp_status_t st = lz_motor_write_param_f32(m, LZ_PARAM_PP_VEL_MAX, max_vel_rad_s);
        if (st != BSP_OK)
            return st;
    }
    if (acc_rad_s2 > 0.0f)
    {
        const bsp_status_t st = lz_motor_write_param_f32(m, LZ_PARAM_PP_ACC_SET, acc_rad_s2);
        if (st != BSP_OK)
            return st;
    }
    return lz_motor_write_param_f32(m, LZ_PARAM_LOC_REF, sign * pos_rad + m->cfg.zero_offset_rad);
}

bsp_status_t lz_motor_send_pos_csp(lz_motor_t *m, float pos_rad, float limit_vel_rad_s)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    const float raw_pos = sign * pos_rad + m->cfg.zero_offset_rad;
    const float lim_v = fabsf(limit_vel_rad_s);

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        uint8_t tx[8];
        memcpy(&tx[0], &raw_pos, 4u);
        memcpy(&tx[4], &lim_v, 4u);
        return bsp_can_send_raw(m->cfg.bus, (uint32_t)((1u << 8) | m->cfg.motor_id), tx, 8u);
    }

    if (lim_v > 0.0f)
    {
        const bsp_status_t st = lz_motor_write_param_f32(m, LZ_PARAM_LIMIT_SPD, lim_v);
        if (st != BSP_OK)
            return st;
    }
    return lz_motor_write_param_f32(m, LZ_PARAM_LOC_REF, raw_pos);
}

bsp_status_t lz_motor_send_speed(lz_motor_t *m, float vel_rad_s, float limit_cur_a)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    const float raw_vel = sign * vel_rad_s;
    const float lim_c = fabsf(limit_cur_a);

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        uint8_t tx[8];
        memcpy(&tx[0], &raw_vel, 4u);
        memcpy(&tx[4], &lim_c, 4u);
        return bsp_can_send_raw(m->cfg.bus, (uint32_t)((2u << 8) | m->cfg.motor_id), tx, 8u);
    }

    if (lim_c > 0.0f)
    {
        const bsp_status_t st = lz_motor_write_param_f32(m, LZ_PARAM_LIMIT_CUR, lim_c);
        if (st != BSP_OK)
            return st;
    }
    return lz_motor_write_param_f32(m, LZ_PARAM_SPD_REF, raw_vel);
}

bsp_status_t lz_motor_send_current(lz_motor_t *m, float iq_a)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    return lz_motor_write_param_f32(m, LZ_PARAM_IQ_REF, sign * iq_a);
}

bsp_status_t lz_motor_get_device_id(lz_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0};
    return lz_send_private(m, LZ_TYPE_GET_ID, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_can_id(lz_motor_t *m, uint8_t new_id)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        if (new_id > 0x7Fu)
            return BSP_ERR_INVALID_ARG;
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, new_id, 0x01u};
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint8_t tx[8] = {0};
    const uint16_t data2 = (uint16_t)(((uint16_t)new_id << 8) | m->cfg.master_id);
    return lz_send_private(m, LZ_TYPE_SET_CAN_ID, data2, tx);
}

bsp_status_t lz_motor_save_params(lz_motor_t *m)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u};
    return lz_send_private(m, LZ_TYPE_DATA_SAVE, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_baudrate(lz_motor_t *m, lz_motor_baud_t baud)
{
    if (m == NULL || !m->initialized || baud < LZ_BAUD_1M || baud > LZ_BAUD_125K)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, (uint8_t)baud, 0x08u};
    return lz_send_private(m, LZ_TYPE_SET_BAUDRATE, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_active_report(lz_motor_t *m, bool enable)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_PRIVATE)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, enable ? 1u : 0u, 0x08u};
    return lz_send_private(m, LZ_TYPE_ACTIVE_REPORT, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_set_protocol(lz_motor_t *m, lz_motor_proto_t target_proto)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, (uint8_t)target_proto, 0xFDu};
        return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
    }

    const uint8_t tx[8] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, (uint8_t)target_proto, 0x08u};
    return lz_send_private(m, LZ_TYPE_SET_PROTOCOL, m->cfg.master_id, tx);
}

bsp_status_t lz_motor_mit_clear_or_check_error(lz_motor_t *m, uint8_t cmd)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_MIT)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd, 0xFBu};
    return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
}

bsp_status_t lz_motor_mit_set_type(lz_motor_t *m, lz_motor_mit_type_t type)
{
    if (m == NULL || !m->initialized)
        return BSP_ERR_INVALID_ARG;
    if (m->cfg.proto != LZ_PROTO_MIT)
        return BSP_ERR_UNSUPPORTED;
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, (uint8_t)type, 0xFCu};
    return bsp_can_send_raw(m->cfg.bus, m->cfg.motor_id, tx, 8u);
}

static void lz_apply_param_resp(lz_motor_t *m, const uint8_t data[8])
{
    const uint16_t idx = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    float fval = 0.0f;
    memcpy(&fval, &data[4], 4u);

    m->params.last_index = idx;
    m->params.param_rx_count += 1u;

    switch (idx)
    {
    case LZ_PARAM_RUN_MODE:      m->params.run_mode = data[4]; break;
    case LZ_PARAM_IQ_REF:        m->params.iq_ref = fval; break;
    case LZ_PARAM_SPD_REF:       m->params.spd_ref = fval; break;
    case LZ_PARAM_LIMIT_TORQUE:  m->params.limit_torque = fval; break;
    case LZ_PARAM_CUR_KP:        m->params.cur_kp = fval; break;
    case LZ_PARAM_CUR_KI:        m->params.cur_ki = fval; break;
    case LZ_PARAM_CUR_FILT_GAIN: m->params.cur_filt_gain = fval; break;
    case LZ_PARAM_LOC_REF:       m->params.loc_ref = fval; break;
    case LZ_PARAM_LIMIT_SPD:     m->params.limit_spd = fval; break;
    case LZ_PARAM_LIMIT_CUR:     m->params.limit_cur = fval; break;
    case LZ_PARAM_MECH_POS:      m->params.mech_pos = fval; break;
    case LZ_PARAM_IQF:           m->params.iqf = fval; break;
    case LZ_PARAM_MECH_VEL:      m->params.mech_vel = fval; break;
    case LZ_PARAM_VBUS:          m->params.vbus = fval; break;
    case LZ_PARAM_ROTATION:
        m->params.rotation = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
        break;
    default:
        break;
    }
}

bool lz_motor_parse_frame(lz_motor_t *m, uint32_t can_id, bool is_ext,
                           const uint8_t data[8], uint32_t now_ms)
{
    if (m == NULL || data == NULL)
        return false;

    const float sign = m->cfg.reverse ? -1.0f : 1.0f;
    const lz_motor_limits_t *l = &m->limits;

    if (m->cfg.proto == LZ_PROTO_MIT)
    {
        if (is_ext || (can_id & 0xFFu) != m->cfg.master_id)
            return false;
        if (data[0] != m->cfg.motor_id)
            return false;

        LZ_LOCK();
        /* data[3..7] 全 0 为 MIT 故障应答帧，data[1..2] 为 16 位小端故障码。 */
        if (data[3] == 0u && data[4] == 0u && data[5] == 0u && data[6] == 0u && data[7] == 0u)
        {
            const uint16_t fault16 = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
            m->state.fault_bits = lz_motor_map_mit_faults(fault16);
        }
        else
        {
            const uint16_t p_u = ((uint16_t)data[1] << 8) | data[2];
            const uint16_t v_u = ((uint16_t)data[3] << 4) | (data[4] >> 4);
            const uint16_t t_u = (((uint16_t)data[4] & 0x0Fu) << 8) | data[5];
            const uint16_t tp_u = ((uint16_t)data[6] << 8) | data[7];

            m->state.pos_rad = sign * (lz_uint_to_float(p_u, -l->p_max, l->p_max, 16u) - m->cfg.zero_offset_rad);
            m->state.vel_rad_s = sign * lz_uint_to_float(v_u, -l->v_max, l->v_max, 12u);
            m->state.torque_nm = sign * lz_uint_to_float(t_u, -l->t_max, l->t_max, 12u);
            m->state.temp_c = (float)tp_u * 0.1f;
        }
        m->state.rx_count += 1u;
        m->state.last_rx_ms = now_ms;
        LZ_UNLOCK();
        return true;
    }

    if (!is_ext || (uint8_t)((can_id >> 8) & 0xFFu) != m->cfg.motor_id)
        return false;

    const uint8_t comm_type = (uint8_t)((can_id >> 24) & 0x1Fu);

    LZ_LOCK();
    if (comm_type == LZ_TYPE_FEEDBACK)
    {
        const uint16_t p_u = ((uint16_t)data[0] << 8) | data[1];
        const uint16_t v_u = ((uint16_t)data[2] << 8) | data[3];
        const uint16_t t_u = ((uint16_t)data[4] << 8) | data[5];
        const uint16_t tp_u = ((uint16_t)data[6] << 8) | data[7];

        m->state.pos_rad = sign * (lz_uint_to_float(p_u, -l->p_max, l->p_max, 16u) - m->cfg.zero_offset_rad);
        m->state.vel_rad_s = sign * lz_uint_to_float(v_u, -l->v_max, l->v_max, 16u);
        m->state.torque_nm = sign * lz_uint_to_float(t_u, -l->t_max, l->t_max, 16u);
        m->state.temp_c = (float)tp_u * 0.1f;
        m->state.fault_bits = (uint8_t)((can_id >> 16) & 0x3Fu);
        m->state.pattern = (uint8_t)((can_id >> 22) & 0x03u);
    }
    else if (comm_type == LZ_TYPE_GET_PARAM)
    {
        lz_apply_param_resp(m, data);
    }
    else if (comm_type == LZ_TYPE_ERROR_FEEDBACK)
    {
        m->state.fault_bits = (uint8_t)(data[0] & 0x3Fu);
    }
    else if (comm_type == LZ_TYPE_GET_ID && (can_id & 0xFFu) == 0xFEu)
    {
        memcpy(&m->state.unique_id, data, 8u);
    }
    else
    {
        LZ_UNLOCK();
        return false;
    }

    m->state.rx_count += 1u;
    m->state.last_rx_ms = now_ms;
    LZ_UNLOCK();
    return true;
}

void lz_motor_get_state(const lz_motor_t *m, lz_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;

    LZ_LOCK();
    *out = m->state;
    LZ_UNLOCK();

    out->online = (m->daemon != NULL) ? daemon_is_online(m->daemon) : (out->rx_count > 0u);
}

void lz_motor_get_params(const lz_motor_t *m, lz_motor_params_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m == NULL)
        return;

    LZ_LOCK();
    *out = m->params;
    LZ_UNLOCK();
}
