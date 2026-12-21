/**
 * @file dm_motor.c
 * @brief 达妙 DM 系列 CAN 电机纯驱动实现（实例独立量程、MIT/位置速度编码与单帧毛刺拦截）。
 */

#include "dm_motor.h"
#include "bsp_dwt.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DM_LOCK()   taskENTER_CRITICAL()
#define DM_UNLOCK() taskEXIT_CRITICAL()
#else
#define DM_LOCK()   ((void)0)
#define DM_UNLOCK() ((void)0)
#endif

#define DM_CMD_CLEAR_ERROR 0xFBu
#define DM_CMD_ENABLE      0xFCu
#define DM_CMD_DISABLE     0xFDu
#define DM_CMD_SAVE_ZERO   0xFEu

#define DM_GLITCH_WINDOW_MS  50u
#define DM_GLITCH_MARGIN_RAD 1.50f

static uint32_t dm_float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (!isfinite(x))
        x = 0.0f;
    if (x < x_min)
        x = x_min;
    if (x > x_max)
        x = x_max;

    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    return (uint32_t)((x - x_min) * (float)max_int / span);
}

static float dm_uint_to_float(uint32_t x_int, float x_min, float x_max, uint8_t bits)
{
    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    return ((float)x_int * span / (float)max_int) + x_min;
}

static uint16_t dm_ctrl_can_id(const dm_motor_t *dev)
{
    return (uint16_t)(dev->cfg.tx_id + (uint16_t)dev->cfg.mode);
}

static bsp_status_t dm_send_special_cmd(dm_motor_t *dev, uint8_t cmd_byte)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    const uint8_t frame[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd_byte};
    return bsp_can_send_raw(dev->cfg.bus, dm_ctrl_can_id(dev), frame, 8u);
}

static void dm_can_rx_callback(const bsp_can_frame_t *frame, void *ctx)
{
    dm_motor_t *dev = (dm_motor_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (dm_motor_parse_frame(dev, frame->data, now_ms) && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bool dm_motor_cfg_valid(const dm_motor_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX ||
        cfg->tx_id > 0x7FFu || cfg->rx_id > 0x7FFu ||
        (uint32_t)cfg->tx_id + (uint32_t)cfg->mode > 0x7FFu)
        return false;

    const dm_motor_limits_t *lim = &cfg->limits;
    if (!isfinite(lim->pos_max_rad) || lim->pos_max_rad <= 0.0f ||
        !isfinite(lim->vel_max_rad_s) || lim->vel_max_rad_s <= 0.0f ||
        !isfinite(lim->torque_max_nm) || lim->torque_max_nm <= 0.0f ||
        !isfinite(lim->kp_max) || lim->kp_max < 0.0f ||
        !isfinite(lim->kd_max) || lim->kd_max < 0.0f)
        return false;

    if (!isfinite(cfg->torque_limit_nm) || cfg->torque_limit_nm < 0.0f ||
        cfg->torque_limit_nm > lim->torque_max_nm || !isfinite(cfg->zero_offset_rad))
        return false;

    return true;
}

bsp_status_t dm_motor_init(dm_motor_t *dev, const dm_motor_cfg_t *cfg)
{
    if (dev == NULL || !dm_motor_cfg_valid(cfg))
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.limits.kp_max == 0.0f)
        dev->cfg.limits.kp_max = 500.0f;
    if (dev->cfg.limits.kd_max == 0.0f)
        dev->cfg.limits.kd_max = 5.0f;
    if (dev->cfg.torque_limit_nm == 0.0f)
        dev->cfg.torque_limit_nm = dev->cfg.limits.torque_max_nm;
    dev->state.err_state = DM_STATE_UNKNOWN;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {
            .timeout_ms = cfg->daemon_timeout_ms,
            .init_grace_ms = 0u,
            .group = cfg->daemon_group,
            .repeat_offline_cb = false,
            .offline_cb = NULL,
            .ctx = NULL,
        };
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_can_dev_cfg_t can_cfg = {
        .bus = cfg->bus,
        .tx_id = dm_ctrl_can_id(dev),
        .rx_id = cfg->rx_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = dm_can_rx_callback,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&can_cfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bool dm_motor_parse_frame(dm_motor_t *dev, const uint8_t data[8], uint32_t now_ms)
{
    if (dev == NULL || data == NULL)
        return false;

    const dm_motor_limits_t *lim = &dev->cfg.limits;
    const uint8_t id = (uint8_t)(data[0] & 0x0Fu);
    const dm_motor_state_code_t err_state = (dm_motor_state_code_t)(data[0] >> 4);
    const uint32_t p_int = ((uint32_t)data[1] << 8) | (uint32_t)data[2];
    const uint32_t v_int = ((uint32_t)data[3] << 4) | ((uint32_t)data[4] >> 4);
    const uint32_t t_int = (((uint32_t)data[4] & 0x0Fu) << 8) | (uint32_t)data[5];

    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const float raw_pos = sign * dm_uint_to_float(p_int, -lim->pos_max_rad, lim->pos_max_rad, 16u);
    const float pos = raw_pos - dev->cfg.zero_offset_rad;
    const float vel = sign * dm_uint_to_float(v_int, -lim->vel_max_rad_s, lim->vel_max_rad_s, 12u);
    const float tor = sign * dm_uint_to_float(t_int, -lim->torque_max_nm, lim->torque_max_nm, 12u);
    const float t_mos = (float)data[6];
    const float t_rotor = (float)data[7];

    if (!isfinite(pos + vel + tor))
        return false;

    /* 拦截单帧 CAN 错位或欠压毛刺引发的非物理位置跳变（排除 ±pos_max 跨圈回绕）；连续两帧则重同步。 */
    if (dev->state.valid)
    {
        const uint32_t dt_ms = (uint32_t)(now_ms - dev->state.last_rx_ms);
        if (dt_ms > 0u && dt_ms <= DM_GLITCH_WINDOW_MS)
        {
            const float wrap_span = 2.0f * lim->pos_max_rad;
            const float step = fabsf(remainderf(raw_pos - dev->state.raw_pos_rad, wrap_span));
            const float max_step = DM_GLITCH_MARGIN_RAD + lim->vel_max_rad_s * (float)dt_ms * 0.001f;
            if (step > max_step && !dev->glitch_pending)
            {
                dev->glitch_pending = true;
                dev->state.err_state = err_state;
                dev->state.mos_temp_c = t_mos;
                dev->state.rotor_temp_c = t_rotor;
                dev->state.glitch_count++;
                dev->state.last_rx_ms = now_ms;
                return true;
            }
        }
    }

    dev->glitch_pending = false;
    dev->state.motor_id = id;
    dev->state.err_state = err_state;
    dev->state.raw_pos_rad = raw_pos;
    dev->state.pos_rad = pos;
    dev->state.vel_rad_s = vel;
    dev->state.torque_nm = tor;
    dev->state.mos_temp_c = t_mos;
    dev->state.rotor_temp_c = t_rotor;
    dev->state.rx_count++;
    dev->state.last_rx_ms = now_ms;
    dev->state.valid = true;
    return true;
}

void dm_motor_get_state(const dm_motor_t *dev, dm_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    out->err_state = DM_STATE_UNKNOWN;
    if (dev == NULL)
        return;

    DM_LOCK();
    *out = dev->state;
    DM_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}

bsp_status_t dm_motor_set_zero_offset(dm_motor_t *dev, float zero_offset_rad)
{
    if (dev == NULL || !dev->initialized || !isfinite(zero_offset_rad))
        return BSP_ERR_INVALID_ARG;

    DM_LOCK();
    dev->cfg.zero_offset_rad = zero_offset_rad;
    if (dev->state.valid)
        dev->state.pos_rad = dev->state.raw_pos_rad - zero_offset_rad;
    DM_UNLOCK();
    return BSP_OK;
}

bsp_status_t dm_motor_enable(dm_motor_t *dev)
{
    return dm_send_special_cmd(dev, DM_CMD_ENABLE);
}

bsp_status_t dm_motor_disable(dm_motor_t *dev)
{
    return dm_send_special_cmd(dev, DM_CMD_DISABLE);
}

bsp_status_t dm_motor_clear_error(dm_motor_t *dev)
{
    return dm_send_special_cmd(dev, DM_CMD_CLEAR_ERROR);
}

bsp_status_t dm_motor_save_zero(dm_motor_t *dev)
{
    return dm_send_special_cmd(dev, DM_CMD_SAVE_ZERO);
}

bool dm_motor_pack_mit(const dm_motor_limits_t *limits, float pos_rad, float vel_rad_s,
                       float kp, float kd, float torque_nm, uint8_t out_data[8])
{
    if (limits == NULL || out_data == NULL ||
        limits->pos_max_rad <= 0.0f || limits->vel_max_rad_s <= 0.0f ||
        limits->torque_max_nm <= 0.0f || limits->kp_max <= 0.0f || limits->kd_max <= 0.0f)
        return false;

    const uint32_t p = dm_float_to_uint(pos_rad, -limits->pos_max_rad, limits->pos_max_rad, 16u);
    const uint32_t v = dm_float_to_uint(vel_rad_s, -limits->vel_max_rad_s, limits->vel_max_rad_s, 12u);
    const uint32_t kp_u = dm_float_to_uint(kp, 0.0f, limits->kp_max, 12u);
    const uint32_t kd_u = dm_float_to_uint(kd, 0.0f, limits->kd_max, 12u);
    const uint32_t t = dm_float_to_uint(torque_nm, -limits->torque_max_nm, limits->torque_max_nm, 12u);

    out_data[0] = (uint8_t)(p >> 8);
    out_data[1] = (uint8_t)(p & 0xFFu);
    out_data[2] = (uint8_t)(v >> 4);
    out_data[3] = (uint8_t)(((v & 0x0Fu) << 4) | (kp_u >> 8));
    out_data[4] = (uint8_t)(kp_u & 0xFFu);
    out_data[5] = (uint8_t)(kd_u >> 4);
    out_data[6] = (uint8_t)(((kd_u & 0x0Fu) << 4) | (t >> 8));
    out_data[7] = (uint8_t)(t & 0xFFu);
    return true;
}

bsp_status_t dm_motor_send_mit(dm_motor_t *dev, float pos_rad, float vel_rad_s,
                               float kp, float kd, float torque_nm)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;
    if (!isfinite(pos_rad) || !isfinite(vel_rad_s) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(torque_nm))
        return BSP_ERR_INVALID_ARG;

    if (torque_nm > dev->cfg.torque_limit_nm)
        torque_nm = dev->cfg.torque_limit_nm;
    if (torque_nm < -dev->cfg.torque_limit_nm)
        torque_nm = -dev->cfg.torque_limit_nm;

    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    uint8_t frame[8];
    if (!dm_motor_pack_mit(&dev->cfg.limits, sign * (pos_rad + dev->cfg.zero_offset_rad),
                           sign * vel_rad_s, kp, kd, sign * torque_nm, frame))
        return BSP_ERR_INVALID_ARG;

    return bsp_can_send_raw(dev->cfg.bus, (uint16_t)(dev->cfg.tx_id + (uint16_t)DM_MODE_MIT),
                            frame, 8u);
}

bsp_status_t dm_motor_send_torque(dm_motor_t *dev, float torque_nm)
{
    return dm_motor_send_mit(dev, 0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}

bsp_status_t dm_motor_send_pos_vel(dm_motor_t *dev, float pos_rad, float vel_rad_s)
{
    if (dev == NULL || !dev->initialized || !isfinite(pos_rad) || !isfinite(vel_rad_s))
        return BSP_ERR_INVALID_ARG;

    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const float p = sign * (pos_rad + dev->cfg.zero_offset_rad);
    const float v = fabsf(vel_rad_s);
    uint8_t frame[8];
    memcpy(&frame[0], &p, 4u);
    memcpy(&frame[4], &v, 4u);

    return bsp_can_send_raw(dev->cfg.bus, (uint16_t)(dev->cfg.tx_id + (uint16_t)DM_MODE_POS_VEL),
                            frame, 8u);
}

bsp_status_t dm_motor_send_vel(dm_motor_t *dev, float vel_rad_s)
{
    if (dev == NULL || !dev->initialized || !isfinite(vel_rad_s))
        return BSP_ERR_INVALID_ARG;

    const float v = (dev->cfg.reverse ? -1.0f : 1.0f) * vel_rad_s;
    uint8_t frame[4];
    memcpy(frame, &v, 4u);

    return bsp_can_send_raw(dev->cfg.bus, (uint16_t)(dev->cfg.tx_id + (uint16_t)DM_MODE_VEL),
                            frame, 4u);
}
