/**
 * @file tjc_hmi.c
 * @brief 淘晶驰串口屏指令发送与 0x65 触摸事件流式解包实现。
 */

#include "tjc_hmi.h"
#include <stdio.h>
#include <string.h>

void tjc_hmi_init(tjc_hmi_t *hmi, bsp_uart_dev_t *uart, tjc_touch_cb_t touch_cb, void *ctx)
{
    if (hmi == NULL)
        return;
    memset(hmi, 0, sizeof(*hmi));
    hmi->uart = uart;
    hmi->touch_cb = touch_cb;
    hmi->ctx = ctx;
}

uint16_t tjc_hmi_pack_cmd(const char *cmd, uint8_t *out_buf, size_t out_cap)
{
    if (cmd == NULL || out_buf == NULL)
        return 0u;
    const size_t n = strlen(cmd);
    if (out_cap < (n + 3u))
        return 0u;
    memcpy(out_buf, cmd, n);
    out_buf[n] = 0xFFu;
    out_buf[n + 1u] = 0xFFu;
    out_buf[n + 2u] = 0xFFu;
    return (uint16_t)(n + 3u);
}

bsp_status_t tjc_hmi_send_cmd(tjc_hmi_t *hmi, const char *cmd)
{
    if (hmi == NULL || hmi->uart == NULL || cmd == NULL)
        return BSP_ERR_INVALID_ARG;
    uint8_t buf[128];
    const uint16_t len = tjc_hmi_pack_cmd(cmd, buf, sizeof(buf));
    if (len == 0u)
        return BSP_ERR_NO_MEM;
    return bsp_uart_send(hmi->uart, buf, len, BSP_UART_TX_BLOCKING);
}

bsp_status_t tjc_hmi_set_text(tjc_hmi_t *hmi, const char *obj_name, const char *text)
{
    if (obj_name == NULL || text == NULL)
        return BSP_ERR_INVALID_ARG;
    char cmd[120];
    (void)snprintf(cmd, sizeof(cmd), "%s.txt=\"%s\"", obj_name, text);
    return tjc_hmi_send_cmd(hmi, cmd);
}

bsp_status_t tjc_hmi_set_val(tjc_hmi_t *hmi, const char *obj_name, int32_t val)
{
    if (obj_name == NULL)
        return BSP_ERR_INVALID_ARG;
    char cmd[64];
    (void)snprintf(cmd, sizeof(cmd), "%s.val=%ld", obj_name, (long)val);
    return tjc_hmi_send_cmd(hmi, cmd);
}

bsp_status_t tjc_hmi_add_wave(tjc_hmi_t *hmi, uint8_t comp_id, uint8_t ch, uint8_t val)
{
    char cmd[48];
    (void)snprintf(cmd, sizeof(cmd), "add %u,%u,%u", (unsigned)comp_id, (unsigned)ch, (unsigned)val);
    return tjc_hmi_send_cmd(hmi, cmd);
}

uint16_t tjc_hmi_feed_bytes(tjc_hmi_t *hmi, const uint8_t *data, size_t len)
{
    if (hmi == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t events = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (hmi->rx_len == 0u && data[i] != 0x65u)
            continue;
        hmi->rx_buf[hmi->rx_len++] = data[i];
        if (hmi->rx_len < 7u)
            continue;

        if (hmi->rx_buf[0] == 0x65u &&
            hmi->rx_buf[4] == 0xFFu && hmi->rx_buf[5] == 0xFFu && hmi->rx_buf[6] == 0xFFu)
        {
            const tjc_touch_event_t evt = {
                .page_id = hmi->rx_buf[1],
                .comp_id = hmi->rx_buf[2],
                .event = hmi->rx_buf[3],
            };
            hmi->touch_count += 1u;
            events += 1u;
            if (hmi->touch_cb != NULL)
                hmi->touch_cb(&evt, hmi->ctx);
            hmi->rx_len = 0u;
            continue;
        }

        uint8_t shift = 1u;
        while (shift < 7u && hmi->rx_buf[shift] != 0x65u)
            shift += 1u;
        const uint8_t rem = (uint8_t)(7u - shift);
        if (rem > 0u)
            memmove(hmi->rx_buf, &hmi->rx_buf[shift], rem);
        hmi->rx_len = rem;
    }
    return events;
}
