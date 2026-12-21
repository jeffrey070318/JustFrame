/**
 * @file topic_bridge.c
 * @brief 跨板串口多 Topic 透明同步协议实现。
 */

#include "topic_bridge.h"
#include "crc.h"
#include <string.h>

#define TB_SOF_0 0x5Au
#define TB_SOF_1 0xA5u

bool topic_bridge_init(topic_bridge_t *br, topic_bridge_tx_fn_t tx_fn, void *tx_ctx)
{
    if (br == NULL)
        return false;
    memset(br, 0, sizeof(*br));
    br->tx_fn = tx_fn;
    br->tx_ctx = tx_ctx;
    br->initialized = true;
    return true;
}

static bsp_status_t tb_uart_tx(const uint8_t *data, uint16_t len, void *ctx)
{
    topic_bridge_t *br = (topic_bridge_t *)ctx;
    if (br == NULL || br->uart == NULL)
        return BSP_ERR_INVALID_ARG;
    return bsp_uart_send(br->uart, data, len, br->uart_tx_mode);
}

static void tb_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)topic_bridge_feed((topic_bridge_t *)ctx, data, len);
}

bsp_status_t topic_bridge_init_uart(topic_bridge_t *br, bsp_uart_port_t port,
                                    uint32_t baudrate, bsp_uart_tx_mode_t tx_mode)
{
    if (br == NULL || port == 0u)
        return BSP_ERR_INVALID_ARG;
    if (!topic_bridge_init(br, tb_uart_tx, br))
        return BSP_ERR_INVALID_ARG;

    br->uart_tx_mode = tx_mode;
    const bsp_uart_cfg_t ucfg = {
        .port = port,
        .baudrate = (baudrate > 0u) ? baudrate : 921600u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_cb = tb_uart_rx_cb,
        .ctx = br,
    };
    br->uart = bsp_uart_open(&ucfg);
    if (br->uart == NULL)
    {
        br->initialized = false;
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

bool topic_bridge_subscribe(topic_bridge_t *br, uint16_t topic_id,
                            topic_bridge_rx_cb_t cb, void *ctx)
{
    if (br == NULL || !br->initialized || cb == NULL || br->route_count >= TOPIC_BRIDGE_MAX_ROUTES)
        return false;

    topic_bridge_route_t *r = &br->routes[br->route_count++];
    r->topic_id = topic_id;
    r->cb = cb;
    r->ctx = ctx;
    return true;
}

bsp_status_t topic_bridge_publish(topic_bridge_t *br, uint16_t topic_id,
                                  const void *payload, uint8_t len)
{
    if (br == NULL || !br->initialized || br->tx_fn == NULL ||
        len > TOPIC_BRIDGE_MAX_PAYLOAD || (len > 0u && payload == NULL))
        return BSP_ERR_INVALID_ARG;

    uint8_t frame[TOPIC_BRIDGE_MAX_FRAME];
    frame[0] = TB_SOF_0;
    frame[1] = TB_SOF_1;
    frame[2] = (uint8_t)(topic_id & 0xFFu);
    frame[3] = (uint8_t)(topic_id >> 8);
    frame[4] = len;
    if (len > 0u)
        memcpy(&frame[5], payload, len);

    const uint16_t crc = crc16_mcrf4xx(frame, (size_t)(5u + len));
    frame[5u + len] = (uint8_t)(crc & 0xFFu);
    frame[6u + len] = (uint8_t)(crc >> 8);

    const bsp_status_t st = br->tx_fn(frame, (uint16_t)(7u + len), br->tx_ctx);
    if (st == BSP_OK)
        br->tx_frames += 1u;
    return st;
}

static void dispatch_topic(topic_bridge_t *br, uint16_t topic_id, const uint8_t *payload, uint8_t len)
{
    for (uint8_t i = 0u; i < br->route_count; ++i)
    {
        if (br->routes[i].topic_id == topic_id && br->routes[i].cb != NULL)
            br->routes[i].cb(topic_id, payload, len, br->routes[i].ctx);
    }
}

uint16_t topic_bridge_feed(topic_bridge_t *br, const uint8_t *data, size_t len)
{
    if (br == NULL || !br->initialized || data == NULL || len == 0u)
        return 0u;

    uint16_t ok_cnt = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        const uint8_t b = data[i];
        if (br->rx_len == 0u)
        {
            if (b == TB_SOF_0)
                br->rx_buf[br->rx_len++] = b;
            continue;
        }
        if (br->rx_len == 1u)
        {
            if (b == TB_SOF_1)
                br->rx_buf[br->rx_len++] = b;
            else if (b != TB_SOF_0)
                br->rx_len = 0u;
            continue;
        }

        if (br->rx_len >= TOPIC_BRIDGE_MAX_FRAME)
            br->rx_len = 0u;
        br->rx_buf[br->rx_len++] = b;
        if (br->rx_len < 5u)
            continue;

        const uint8_t plen = br->rx_buf[4];
        if (plen > TOPIC_BRIDGE_MAX_PAYLOAD)
        {
            br->rx_len = 0u;
            br->rx_errors += 1u;
            continue;
        }

        const uint16_t total = (uint16_t)(7u + plen);
        if (br->rx_len < total)
            continue;

        const uint16_t rx_crc = (uint16_t)br->rx_buf[5u + plen] |
                                ((uint16_t)br->rx_buf[6u + plen] << 8);
        if (crc16_mcrf4xx(br->rx_buf, (size_t)(5u + plen)) == rx_crc)
        {
            const uint16_t tid = (uint16_t)br->rx_buf[2] | ((uint16_t)br->rx_buf[3] << 8);
            dispatch_topic(br, tid, &br->rx_buf[5], plen);
            br->rx_frames += 1u;
            ok_cnt += 1u;
        }
        else
        {
            br->rx_errors += 1u;
        }
        br->rx_len = 0u;
    }

    return ok_cnt;
}
