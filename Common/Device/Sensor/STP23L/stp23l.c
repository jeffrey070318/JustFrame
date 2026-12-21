/**
 * @file stp23l.c
 * @brief 乐动 STP-23L 激光 ToF 测距串口流式解析实现。
 */

#include "stp23l.h"
#include "crc.h"
#include <string.h>

static void stp23l_decode_points(stp23l_t *dev, const uint8_t *payload, uint16_t plen)
{
    /* 每个测距点 15 字节（前 2 字节小端距离 mm，第 2..3 字节环境噪声，第 10 字节置信度）；
     * 标准 0x02 测量帧共 12 点 = 180 字节载荷 + 4B 时间戳。 */
    const uint16_t point_cnt = (plen >= 180u) ? 12u : (uint16_t)(plen / 15u);
    uint32_t dist_sum = 0u;
    uint32_t noise_sum = 0u;
    uint8_t valid_cnt = 0u;

    for (uint16_t i = 0u; i < point_cnt; ++i)
    {
        const uint8_t *pt = &payload[i * 15u];
        const uint16_t d_mm = (uint16_t)pt[0] | ((uint16_t)pt[1] << 8);
        const uint16_t noise = (uint16_t)pt[2] | ((uint16_t)pt[3] << 8);
        const uint8_t conf = pt[10];
        if (d_mm > 0u && conf > 0u)
        {
            dist_sum += d_mm;
            noise_sum += noise;
            valid_cnt += 1u;
        }
    }

    dev->state.valid_points = valid_cnt;
    if (valid_cnt > 0u)
    {
        dev->state.dist_mm = (uint16_t)(dist_sum / valid_cnt);
        dev->state.noise = (uint16_t)(noise_sum / valid_cnt);
        dev->state.valid = true;
    }
    else
    {
        dev->state.valid = false;
    }
    dev->state.rx_count += 1u;
}

uint16_t stp23l_feed_bytes(stp23l_t *dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t ok_cnt = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        const uint8_t b = data[i];
        if (dev->rx_len < 4u)
        {
            if (b == 0xAAu)
                dev->rx_buf[dev->rx_len++] = b;
            else
                dev->rx_len = 0u;
            continue;
        }

        if (dev->rx_len >= STP23L_MAX_FRAME_LEN)
            dev->rx_len = 0u;
        dev->rx_buf[dev->rx_len++] = b;

        /* 帧格式：4B(0xAA) + dev_addr(1) + cmd(1) + offset(2) + data_len(2) + payload(N) + sum8(1)。 */
        if (dev->rx_len < 10u)
            continue;

        const uint16_t dlen = (uint16_t)dev->rx_buf[8] | ((uint16_t)dev->rx_buf[9] << 8);
        const uint32_t total = 10u + (uint32_t)dlen + 1u;
        if (total > STP23L_MAX_FRAME_LEN)
        {
            dev->rx_len = 0u;
            continue;
        }
        if (dev->rx_len < total)
            continue;

        const uint8_t cs = checksum_sum8(&dev->rx_buf[4], (size_t)(6u + dlen));
        if (cs == dev->rx_buf[10u + dlen] && dev->rx_buf[5] == 0x02u)
        {
            stp23l_decode_points(dev, &dev->rx_buf[10], dlen);
            ok_cnt += 1u;
        }
        dev->rx_len = 0u;
    }

    return ok_cnt;
}

static void stp23l_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    stp23l_t *dev = (stp23l_t *)ctx;
    if (dev == NULL || data == NULL)
        return;
    if (stp23l_feed_bytes(dev, data, len) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t stp23l_init(stp23l_t *dev, const stp23l_cfg_t *cfg)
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
            .baudrate = (cfg->baudrate > 0u) ? cfg->baudrate : 230400u,
            .data_bits = 8u,
            .parity = BSP_UART_PARITY_NONE,
            .stop_bits = BSP_UART_STOPBITS_1,
            .rx_cb = stp23l_rx_cb,
            .ctx = dev,
        };
        dev->uart = bsp_uart_open(&ucfg);
        if (dev->uart == NULL)
            return BSP_ERR_IO;
    }

    dev->initialized = true;
    return BSP_OK;
}

void stp23l_get_state(const stp23l_t *dev, stp23l_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;
    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->rx_count > 0u);
}
