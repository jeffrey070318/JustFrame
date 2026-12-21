/**
 * @file maix_vision.c
 * @brief MaixVision 9 字节定长视觉串口帧流式解析实现。
 */

#include "maix_vision.h"
#include "bsp_dwt.h"
#include "crc.h"
#include <string.h>

#define MAIX_SOF 0xAAu
#define MAIX_EOF 0x55u

void maix_vision_pack(bool target_valid, int16_t x_mm, int16_t err_mm, uint8_t score,
                      uint8_t out_frame[MAIX_VISION_FRAME_LEN])
{
    if (out_frame == NULL)
        return;
    out_frame[0] = MAIX_SOF;
    out_frame[1] = target_valid ? 1u : 0u;
    out_frame[2] = (uint8_t)((uint16_t)x_mm & 0xFFu);
    out_frame[3] = (uint8_t)((uint16_t)x_mm >> 8);
    out_frame[4] = (uint8_t)((uint16_t)err_mm & 0xFFu);
    out_frame[5] = (uint8_t)((uint16_t)err_mm >> 8);
    out_frame[6] = score;
    out_frame[7] = checksum_sum8(&out_frame[1], 6u);
    out_frame[8] = MAIX_EOF;
}

uint16_t maix_vision_feed_bytes(maix_vision_t *dev, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t ok_frames = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len == 0u && data[i] != MAIX_SOF)
            continue;

        dev->rx_buf[dev->rx_len++] = data[i];
        if (dev->rx_len < MAIX_VISION_FRAME_LEN)
            continue;

        if (dev->rx_buf[0] == MAIX_SOF &&
            dev->rx_buf[8] == MAIX_EOF &&
            checksum_sum8(&dev->rx_buf[1], 6u) == dev->rx_buf[7])
        {
            dev->state.target_valid = (dev->rx_buf[1] != 0u);
            dev->state.x_mm = (int16_t)((uint16_t)dev->rx_buf[2] | ((uint16_t)dev->rx_buf[3] << 8));
            dev->state.err_mm = (int16_t)((uint16_t)dev->rx_buf[4] | ((uint16_t)dev->rx_buf[5] << 8));
            dev->state.score = dev->rx_buf[6];
            dev->state.rx_count += 1u;
            dev->state.last_rx_ms = now_ms;
            dev->rx_len = 0u;
            ok_frames += 1u;
            continue;
        }

        /* 滑窗重同步至下一个 0xAA 帧头。 */
        uint8_t shift = 1u;
        while (shift < MAIX_VISION_FRAME_LEN && dev->rx_buf[shift] != MAIX_SOF)
            shift += 1u;
        const uint8_t rem = (uint8_t)(MAIX_VISION_FRAME_LEN - shift);
        if (rem > 0u)
            memmove(dev->rx_buf, &dev->rx_buf[shift], rem);
        dev->rx_len = rem;
    }

    return ok_frames;
}

static void maix_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    maix_vision_t *dev = (maix_vision_t *)ctx;
    if (dev == NULL || data == NULL)
        return;
    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (maix_vision_feed_bytes(dev, data, len, now_ms) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t maix_vision_init(maix_vision_t *dev, const maix_vision_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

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

    if (cfg->port != 0u)
    {
        const bsp_uart_cfg_t ucfg = {
            .port = cfg->port,
            .baudrate = (cfg->baudrate > 0u) ? cfg->baudrate : 115200u,
            .data_bits = 8u,
            .parity = BSP_UART_PARITY_NONE,
            .stop_bits = BSP_UART_STOPBITS_1,
            .rx_buf = NULL,
            .rx_buf_size = 64u,
            .rx_cb = maix_uart_rx_cb,
            .ctx = dev,
        };
        dev->uart = bsp_uart_open(&ucfg);
        if (dev->uart == NULL)
            return BSP_ERR_IO;
    }

    dev->initialized = true;
    return BSP_OK;
}

void maix_vision_get_state(const maix_vision_t *dev, maix_vision_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;
    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->rx_count > 0u);
}
