/**
 * @file jyme02_can.c
 * @brief 维特 JY-ME02-CAN 绝对值磁编码器实现。
 */

#include "jyme02_can.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

static void jyme02_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    jyme02_t *dev = (jyme02_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;
    if (jyme02_parse_frame(dev, frame->data) && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t jyme02_init(jyme02_t *dev, const jyme02_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {.timeout_ms = cfg->daemon_timeout_ms, .group = cfg->daemon_group};
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = cfg->rx_id,
        .rx_id = (cfg->rx_id != 0u) ? cfg->rx_id : 0x50u,
        .rx_mask = 0x7FFu,
        .rx_cb = jyme02_rx_cb,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&ccfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bool jyme02_parse_frame(jyme02_t *dev, const uint8_t data[8])
{
    if (dev == NULL || data == NULL || data[0] != 0x55u || data[1] != 0x55u)
        return false;

    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const uint16_t ang_raw = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
    const int16_t spd_raw = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
    const int16_t turns = (int16_t)((uint16_t)data[6] | ((uint16_t)data[7] << 8));

    const float ang = ((float)ang_raw / 32768.0f) * MATH_TWO_PI;
    dev->state.angle_rad = sign * ang;
    dev->state.vel_rad_s = sign * ((float)spd_raw / 32768.0f) * (2000.0f * MATH_DEG_TO_RAD);
    dev->state.turns = turns;
    dev->state.total_angle_rad = sign * ((float)turns * MATH_TWO_PI + ang);
    dev->state.rx_count += 1u;
    return true;
}

void jyme02_get_state(const jyme02_t *dev, jyme02_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;
    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->rx_count > 0u);
}
