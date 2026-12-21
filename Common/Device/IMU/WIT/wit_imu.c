/**
 * @file wit_imu.c
 * @brief 维特 WT901 / HWT101 串口 IMU 11 字节 0x55 流式解包实现。
 */

#include "wit_imu.h"
#include "crc.h"
#include "math_utils.h"
#include <string.h>

static int16_t wit_le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static bool wit_decode_packet(wit_imu_t *dev, const uint8_t f[WIT_FRAME_LEN])
{
    if (f[0] != 0x55u || checksum_sum8(f, 10u) != f[10])
        return false;

    const int16_t d0 = wit_le16(&f[2]);
    const int16_t d1 = wit_le16(&f[4]);
    const int16_t d2 = wit_le16(&f[6]);
    const int16_t d3 = wit_le16(&f[8]);

    if (f[1] == 0x51u)
    {
        dev->state.accel_m_s2[0] = ((float)d0 / 32768.0f) * 16.0f * 9.80665f;
        dev->state.accel_m_s2[1] = ((float)d1 / 32768.0f) * 16.0f * 9.80665f;
        dev->state.accel_m_s2[2] = ((float)d2 / 32768.0f) * 16.0f * 9.80665f;
        dev->state.temp_c = (float)d3 * 0.01f;
    }
    else if (f[1] == 0x52u)
    {
        dev->state.gyro_rad_s[0] = ((float)d0 / 32768.0f) * 2000.0f * MATH_DEG_TO_RAD;
        dev->state.gyro_rad_s[1] = ((float)d1 / 32768.0f) * 2000.0f * MATH_DEG_TO_RAD;
        dev->state.gyro_rad_s[2] = ((float)d2 / 32768.0f) * 2000.0f * MATH_DEG_TO_RAD;
    }
    else if (f[1] == 0x53u)
    {
        dev->state.euler_rad[0] = ((float)d0 / 32768.0f) * MATH_PI;
        dev->state.euler_rad[1] = ((float)d1 / 32768.0f) * MATH_PI;
        dev->state.euler_rad[2] = ((float)d2 / 32768.0f) * MATH_PI;
    }
    else if (f[1] == 0x59u)
    {
        dev->state.quat[0] = (float)d0 / 32768.0f;
        dev->state.quat[1] = (float)d1 / 32768.0f;
        dev->state.quat[2] = (float)d2 / 32768.0f;
        dev->state.quat[3] = (float)d3 / 32768.0f;
    }
    else
    {
        return false;
    }

    dev->state.rx_count += 1u;
    return true;
}

uint16_t wit_imu_feed_bytes(wit_imu_t *dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t ok_cnt = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len == 0u && data[i] != 0x55u)
            continue;

        dev->rx_buf[dev->rx_len++] = data[i];
        if (dev->rx_len < WIT_FRAME_LEN)
            continue;

        if (wit_decode_packet(dev, dev->rx_buf))
        {
            dev->rx_len = 0u;
            ok_cnt += 1u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < WIT_FRAME_LEN && dev->rx_buf[shift] != 0x55u)
            shift += 1u;
        const uint8_t rem = (uint8_t)(WIT_FRAME_LEN - shift);
        if (rem > 0u)
            memmove(dev->rx_buf, &dev->rx_buf[shift], rem);
        dev->rx_len = rem;
    }
    return ok_cnt;
}

static void wit_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    wit_imu_t *dev = (wit_imu_t *)ctx;
    if (dev == NULL || data == NULL)
        return;
    if (wit_imu_feed_bytes(dev, data, len) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t wit_imu_init(wit_imu_t *dev, const wit_imu_cfg_t *cfg)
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

    if (cfg->port != 0u)
    {
        const bsp_uart_cfg_t ucfg = {
            .port = cfg->port,
            .baudrate = (cfg->baudrate > 0u) ? cfg->baudrate : 115200u,
            .data_bits = 8u,
            .parity = BSP_UART_PARITY_NONE,
            .stop_bits = BSP_UART_STOPBITS_1,
            .rx_cb = wit_rx_cb,
            .ctx = dev,
        };
        dev->uart = bsp_uart_open(&ucfg);
        if (dev->uart == NULL)
            return BSP_ERR_IO;
    }

    dev->initialized = true;
    return BSP_OK;
}

void wit_imu_get_state(const wit_imu_t *dev, wit_imu_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;
    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->rx_count > 0u);
}
