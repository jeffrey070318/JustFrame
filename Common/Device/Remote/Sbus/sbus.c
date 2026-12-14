/**
 * @file sbus.c
 * @brief SBUS 25 字节帧纯解码与 bsp_uart 适配实现。
 */

#include "sbus.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define SBUS_LOCK()   taskENTER_CRITICAL()
#define SBUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define SBUS_LOCK()   ((void)0)
#define SBUS_UNLOCK() ((void)0)
#endif

static uint16_t sbus_read_ch11(const uint8_t *raw, uint8_t ch_idx)
{
    const uint16_t bit_index = (uint16_t)ch_idx * 11u;
    const uint8_t byte_index = (uint8_t)(1u + (bit_index / 8u));
    const uint8_t bit_offset = (uint8_t)(bit_index % 8u);

    uint32_t v = ((uint32_t)raw[byte_index] >> bit_offset) |
                 ((uint32_t)raw[byte_index + 1u] << (8u - bit_offset));
    if (bit_offset > 5u)
        v |= ((uint32_t)raw[byte_index + 2u] << (16u - bit_offset));

    return (uint16_t)(v & 0x07FFu);
}

static void sbus_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    sbus_t *dev = (sbus_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (sbus_parse_frame(&dev->state, data, len, now_ms) &&
        !dev->state.failsafe && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bool sbus_parse_frame(sbus_state_t *out, const uint8_t *raw, uint16_t len, uint32_t now_ms)
{
    if (out == NULL || raw == NULL || len != SBUS_FRAME_SIZE)
        return false;
    if (raw[0] != SBUS_HEADER_BYTE || raw[24] != SBUS_FOOTER_BYTE)
        return false;

    for (uint8_t i = 0u; i < SBUS_CHANNEL_NUM; ++i)
        out->ch[i] = sbus_read_ch11(raw, i);

    out->frame_lost = (raw[23] & 0x04u) != 0u;
    out->failsafe = (raw[23] & 0x08u) != 0u;
    out->rx_count++;
    out->last_rx_ms = now_ms;
    out->valid = true;
    return true;
}

bsp_status_t sbus_init(sbus_t *dev, const sbus_cfg_t *cfg)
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
        .baudrate = 100000u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_EVEN,
        .stop_bits = BSP_UART_STOPBITS_2,
        .rx_buf = NULL,
        .rx_buf_size = SBUS_FRAME_SIZE,
        .rx_cb = sbus_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void sbus_get_state(const sbus_t *dev, sbus_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    SBUS_LOCK();
    *out = dev->state;
    SBUS_UNLOCK();

    out->online = !out->failsafe &&
                  ((dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid);
}
