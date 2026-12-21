/**
 * @file optical_flow.c
 * @brief 优象光流（UPixels）全功能驱动实现。
 */

#include "optical_flow.h"
#include "crc.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

static void optical_flow_process_frame(optical_flow_t *dev, const uint8_t f[OPTICAL_FLOW_FRAME_LEN])
{
    const int16_t fx = (int16_t)((uint16_t)f[2] | ((uint16_t)f[3] << 8));
    const int16_t fy = (int16_t)((uint16_t)f[4] | ((uint16_t)f[5] << 8));
    const uint16_t dt_us = (uint16_t)f[6] | ((uint16_t)f[7] << 8);
    const uint16_t tof_mm = (uint16_t)f[8] | ((uint16_t)f[9] << 8);
    const uint8_t tof_valid = f[10];
    const uint8_t quality = f[11];

    dev->state.raw_flow_x = fx;
    dev->state.raw_flow_y = fy;
    dev->state.integration_us = dt_us;
    dev->state.raw_tof_mm = tof_mm;
    dev->state.tof_valid = tof_valid;
    dev->state.quality = quality;

    const float dt_s = (dt_us > 0u) ? ((float)dt_us * 1e-6f) : 0.02f;

    /* ToF 斜距倾角投影修正：h = d_tof * cos(roll) * cos(pitch)。 */
    float height_m = dev->cfg.fixed_height_m;
    if (dev->cfg.use_tof_height && tof_valid != 0u && tof_mm > 0u)
    {
        const float tilt_cos = fmaxf(0.2f, cosf(dev->imu_roll_rad) * cosf(dev->imu_pitch_rad));
        height_m = ((float)tof_mm * 1e-3f) * tilt_cos;
    }
    dev->state.height_m = height_m;

    if (quality < dev->cfg.min_quality)
    {
        /* 坏帧时用上一帧机体系速度外推，降低短时丢纹理造成的里程跳变。 */
        dev->state.bad_frames += 1u;
        float vx_w = 0.0f;
        float vy_w = 0.0f;
        (void)math_rotate_2d(dev->state.vx_body_m_s, dev->state.vy_body_m_s, dev->imu_yaw_rad, &vx_w, &vy_w);
        dev->state.pos_x_m += vx_w * dt_s;
        dev->state.pos_y_m += vy_w * dt_s;
        return;
    }

    /* 扣除机身俯仰/横滚角速度产生的伪光流分量。 */
    const float ang_x = (float)fx * dev->cfg.scale_x - dev->imu_gy_rad_s * dt_s;
    const float ang_y = (float)fy * dev->cfg.scale_y - dev->imu_gx_rad_s * dt_s;

    float dx_body = ang_x * height_m;
    float dy_body = ang_y * height_m;
    if (fabsf(dx_body) < dev->cfg.deadband_m)
        dx_body = 0.0f;
    if (fabsf(dy_body) < dev->cfg.deadband_m)
        dy_body = 0.0f;

    dev->state.vx_body_m_s = dx_body / dt_s;
    dev->state.vy_body_m_s = dy_body / dt_s;

    float dx_w = 0.0f;
    float dy_w = 0.0f;
    (void)math_rotate_2d(dx_body, dy_body, dev->imu_yaw_rad, &dx_w, &dy_w);
    dev->state.pos_x_m += dx_w;
    dev->state.pos_y_m += dy_w;
    dev->state.ok_frames += 1u;
}

uint16_t optical_flow_feed_bytes(optical_flow_t *dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t ok_cnt = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len == 0u && data[i] != 0xFEu)
            continue;
        if (dev->rx_len == 1u && data[i] != 0x0Au)
        {
            dev->rx_len = (data[i] == 0xFEu) ? 1u : 0u;
            continue;
        }

        dev->rx_buf[dev->rx_len++] = data[i];
        if (dev->rx_len < OPTICAL_FLOW_FRAME_LEN)
            continue;

        if (dev->rx_buf[0] == 0xFEu && dev->rx_buf[1] == 0x0Au &&
            dev->rx_buf[13] == 0x55u &&
            checksum_xor8(&dev->rx_buf[2], 10u) == dev->rx_buf[12])
        {
            optical_flow_process_frame(dev, dev->rx_buf);
            dev->rx_len = 0u;
            ok_cnt += 1u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < OPTICAL_FLOW_FRAME_LEN && dev->rx_buf[shift] != 0xFEu)
            shift += 1u;
        const uint8_t rem = (uint8_t)(OPTICAL_FLOW_FRAME_LEN - shift);
        if (rem > 0u)
            memmove(dev->rx_buf, &dev->rx_buf[shift], rem);
        dev->rx_len = rem;
    }

    return ok_cnt;
}

static void of_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    optical_flow_t *dev = (optical_flow_t *)ctx;
    if (dev == NULL || data == NULL)
        return;
    if (optical_flow_feed_bytes(dev, data, len) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t optical_flow_init(optical_flow_t *dev, const optical_flow_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.scale_x == 0.0f)
        dev->cfg.scale_x = 1e-4f;
    if (dev->cfg.scale_y == 0.0f)
        dev->cfg.scale_y = 1e-4f;
    if (dev->cfg.deadband_m == 0.0f)
        dev->cfg.deadband_m = 1e-4f;
    if (dev->cfg.min_quality == 0u)
        dev->cfg.min_quality = 10u;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {.timeout_ms = cfg->daemon_timeout_ms, .group = cfg->daemon_group};
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    if (cfg->port != 0u)
    {
        const bsp_uart_cfg_t ucfg = {
            .port = cfg->port,
            .baudrate = (cfg->baudrate > 0u) ? cfg->baudrate : 19200u,
            .data_bits = 8u,
            .parity = BSP_UART_PARITY_NONE,
            .stop_bits = BSP_UART_STOPBITS_1,
            .rx_cb = of_uart_rx_cb,
            .ctx = dev,
        };
        dev->uart = bsp_uart_open(&ucfg);
        if (dev->uart == NULL)
            return BSP_ERR_IO;
    }

    dev->initialized = true;
    return BSP_OK;
}

void optical_flow_reset_odom(optical_flow_t *dev, float x_m, float y_m)
{
    if (dev == NULL)
        return;
    dev->state.pos_x_m = isfinite(x_m) ? x_m : 0.0f;
    dev->state.pos_y_m = isfinite(y_m) ? y_m : 0.0f;
}

void optical_flow_set_imu(optical_flow_t *dev, float roll_rad, float pitch_rad, float yaw_rad,
                          float gx_rad_s, float gy_rad_s)
{
    if (dev == NULL)
        return;
    dev->imu_roll_rad = roll_rad;
    dev->imu_pitch_rad = pitch_rad;
    dev->imu_yaw_rad = yaw_rad;
    dev->imu_gx_rad_s = gx_rad_s;
    dev->imu_gy_rad_s = gy_rad_s;
}

void optical_flow_get_state(const optical_flow_t *dev, optical_flow_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;
    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->ok_frames > 0u);
}
