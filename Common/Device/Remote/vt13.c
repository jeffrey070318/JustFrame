/**
 * @file vt13.c
 * @brief VT13 图传遥控 21 字节流式同步、CRC16-CCITT-FALSE 校验与位解码实现。
 */

#include "vt13.h"
#include "bsp_dwt.h"
#include "dji_crc.h"
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define VT13_LOCK()   taskENTER_CRITICAL()
#define VT13_UNLOCK() taskEXIT_CRITICAL()
#else
#define VT13_LOCK()   ((void)0)
#define VT13_UNLOCK() ((void)0)
#endif

#define VT13_STREAM_GAP_MS 100u

static uint16_t vt13_read_bits(const uint8_t *data, uint16_t bit_offset, uint8_t bit_count)
{
    uint16_t v = 0u;
    for (uint8_t i = 0u; i < bit_count; ++i)
    {
        const uint16_t b = (uint16_t)(bit_offset + i);
        if ((data[b >> 3] & (uint8_t)(1u << (b & 7u))) != 0u)
            v |= (uint16_t)(1u << i);
    }
    return v;
}

static bool vt13_decode_frame(const uint8_t raw[VT13_FRAME_SIZE], vt13_state_t *out, uint32_t now_ms)
{
    const uint16_t expected_crc = dji_crc16_ccitt_false(raw, 19u);
    const uint16_t actual_crc = (uint16_t)raw[19] | ((uint16_t)raw[20] << 8);
    if (expected_crc != actual_crc)
        return false;

    int16_t ch[4];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const uint16_t v = vt13_read_bits(raw, (uint16_t)(16u + 11u * i), 11u);
        if (v < VT13_CH_MIN || v > VT13_CH_MAX)
            return false;
        ch[i] = (int16_t)((int32_t)v - VT13_CH_OFFSET);
    }

    const uint16_t wheel_raw = vt13_read_bits(raw, 65u, 11u);
    if (wheel_raw < VT13_CH_MIN || wheel_raw > VT13_CH_MAX)
        return false;

    const uint8_t mode_sw = (uint8_t)vt13_read_bits(raw, 60u, 2u);
    const uint8_t mouse_l = (uint8_t)vt13_read_bits(raw, 128u, 2u);
    const uint8_t mouse_r = (uint8_t)vt13_read_bits(raw, 130u, 2u);
    const uint8_t mouse_m = (uint8_t)vt13_read_bits(raw, 132u, 2u);
    if (mode_sw > VT13_SW_S || mouse_l > 1u || mouse_r > 1u || mouse_m > 1u)
        return false;

    out->ch[0] = ch[0];
    out->ch[1] = ch[1];
    out->ch[2] = ch[2];
    out->ch[3] = ch[3];
    out->wheel = (int16_t)((int32_t)wheel_raw - VT13_CH_OFFSET);
    out->mode_sw = mode_sw;
    out->pause = (uint8_t)vt13_read_bits(raw, 62u, 1u);
    out->fn_1 = (uint8_t)vt13_read_bits(raw, 63u, 1u);
    out->fn_2 = (uint8_t)vt13_read_bits(raw, 64u, 1u);
    out->trigger = (uint8_t)vt13_read_bits(raw, 76u, 1u);
    out->mouse_x = (int16_t)vt13_read_bits(raw, 80u, 16u);
    out->mouse_y = (int16_t)vt13_read_bits(raw, 96u, 16u);
    out->mouse_z = (int16_t)vt13_read_bits(raw, 112u, 16u);
    out->mouse_l = mouse_l;
    out->mouse_r = mouse_r;
    out->mouse_m = mouse_m;
    out->key_bits = vt13_read_bits(raw, 136u, 16u);
    out->rx_count++;
    out->last_rx_ms = now_ms;
    out->valid = true;
    return true;
}

uint16_t vt13_feed_bytes(vt13_t *dev, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    if (dev->rx_len > 0u && (uint32_t)(now_ms - dev->last_byte_ms) > VT13_STREAM_GAP_MS)
        dev->rx_len = 0u;
    dev->last_byte_ms = now_ms;

    uint16_t valid_frames = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        dev->rx_ring[dev->rx_len++] = data[i];

        while (dev->rx_len > 0u &&
               (dev->rx_ring[0] != VT13_HEADER_0 ||
                (dev->rx_len >= 2u && dev->rx_ring[1] != VT13_HEADER_1)))
        {
            dev->rx_len--;
            memmove(dev->rx_ring, dev->rx_ring + 1u, dev->rx_len);
        }

        if (dev->rx_len < VT13_FRAME_SIZE)
            continue;

        if (vt13_decode_frame(dev->rx_ring, &dev->state, now_ms))
        {
            valid_frames++;
            dev->rx_len = 0u;
        }
        else
        {
            dev->rx_len--;
            memmove(dev->rx_ring, dev->rx_ring + 1u, dev->rx_len);
        }
    }

    return valid_frames;
}

static void vt13_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    vt13_t *dev = (vt13_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (vt13_feed_bytes(dev, data, len, now_ms) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t vt13_init(vt13_t *dev, const vt13_cfg_t *cfg)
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

    const bsp_uart_cfg_t ucfg = {
        .port = cfg->port,
        .baudrate = 921600u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 64u,
        .rx_cb = vt13_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void vt13_get_state(const vt13_t *dev, vt13_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    VT13_LOCK();
    *out = dev->state;
    VT13_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
