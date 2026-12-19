/**
 * @file hc05.c
 * @brief HC05 蓝牙串口定界透传驱动实现。
 */

#include "hc05.h"
#include "bsp_dwt.h"
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define HC05_LOCK()   taskENTER_CRITICAL()
#define HC05_UNLOCK() taskEXIT_CRITICAL()
#else
#define HC05_LOCK()   ((void)0)
#define HC05_UNLOCK() ((void)0)
#endif

uint16_t hc05_pack_frame(const uint8_t *payload, uint8_t payload_len,
                         uint8_t *out_frame, size_t out_cap)
{
    const size_t total = (size_t)payload_len + HC05_FRAME_OVERHEAD;
    if (payload == NULL || out_frame == NULL || payload_len == 0u ||
        payload_len > HC05_MAX_PAYLOAD_LEN || out_cap < total)
        return 0u;

    out_frame[0] = HC05_FRAME_HEAD;
    memcpy(&out_frame[1], payload, payload_len);
    out_frame[payload_len + 1u] = HC05_FRAME_END;
    return (uint16_t)total;
}

bool hc05_parse_frame(const uint8_t *raw, uint16_t len,
                      uint8_t expected_payload_len, uint8_t *out_payload)
{
    if (raw == NULL || out_payload == NULL || expected_payload_len == 0u ||
        expected_payload_len > HC05_MAX_PAYLOAD_LEN)
        return false;

    const uint16_t expected_len = (uint16_t)expected_payload_len + HC05_FRAME_OVERHEAD;
    if (len != expected_len || raw[0] != HC05_FRAME_HEAD ||
        raw[expected_len - 1u] != HC05_FRAME_END)
        return false;

    memcpy(out_payload, &raw[1], expected_payload_len);
    return true;
}

/* 串口 DMA/IDLE 中断上下文：仅做定长帧校验与状态写入，禁止阻塞与动态分配。 */
static void hc05_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    hc05_t *dev = (hc05_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    uint8_t parsed[HC05_MAX_PAYLOAD_LEN];
    if (!hc05_parse_frame(data, len, dev->cfg.payload_len, parsed))
        return;

    memcpy(dev->state.recv_data, parsed, dev->cfg.payload_len);
    dev->state.payload_len = dev->cfg.payload_len;
    dev->state.rx_count++;
    dev->state.last_rx_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    dev->state.valid = true;

    if (dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t hc05_init(hc05_t *dev, const hc05_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->payload_len > HC05_MAX_PAYLOAD_LEN)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.payload_len == 0u)
        dev->cfg.payload_len = HC05_DEFAULT_PAYLOAD_LEN;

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

    const uint16_t frame_len = (uint16_t)dev->cfg.payload_len + HC05_FRAME_OVERHEAD;
    const bsp_uart_cfg_t ucfg = {
        .port = dev->cfg.port,
        .baudrate = dev->cfg.baudrate,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = frame_len,
        .rx_cb = hc05_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t hc05_send(hc05_t *dev, const uint8_t *data, uint8_t len)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;
    if (data == NULL || len == 0u || len > dev->cfg.payload_len)
        return BSP_ERR_INVALID_ARG;
    if (dev->cfg.tx_mode != BSP_UART_TX_BLOCKING && !bsp_uart_is_tx_ready(dev->uart))
        return BSP_ERR_BUSY;

    const uint16_t frame_len = hc05_pack_frame(data, len, dev->tx_buf, sizeof(dev->tx_buf));
    if (frame_len == 0u)
        return BSP_ERR_INVALID_ARG;

    return bsp_uart_send(dev->uart, dev->tx_buf, frame_len, dev->cfg.tx_mode);
}

void hc05_get_state(const hc05_t *dev, hc05_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    HC05_LOCK();
    *out = dev->state;
    HC05_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
