/**
 * @file dbus.c
 * @brief 大疆 DBUS 18 字节帧纯解码与 bsp_uart 适配实现。
 */

#include "dbus.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DBUS_LOCK()   taskENTER_CRITICAL()
#define DBUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define DBUS_LOCK()   ((void)0)
#define DBUS_UNLOCK() ((void)0)
#endif

static bool dbus_sw_valid(uint8_t sw)
{
    return sw == DBUS_SW_UP || sw == DBUS_SW_DOWN || sw == DBUS_SW_MID;
}

static void dbus_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    dbus_t *dev = (dbus_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (dbus_parse_frame(&dev->state, data, len, now_ms) && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bool dbus_parse_frame(dbus_state_t *out, const uint8_t *raw, uint16_t len, uint32_t now_ms)
{
    if (out == NULL || raw == NULL || len != DBUS_FRAME_SIZE)
        return false;

    const int16_t ch0 = (int16_t)((((uint16_t)raw[0] | ((uint16_t)raw[1] << 8)) & 0x07FFu) - DBUS_CH_OFFSET);
    const int16_t ch1 = (int16_t)(((((uint16_t)raw[1] >> 3) | ((uint16_t)raw[2] << 5)) & 0x07FFu) - DBUS_CH_OFFSET);
    const int16_t ch2 = (int16_t)(((((uint16_t)raw[2] >> 6) | ((uint16_t)raw[3] << 2) |
                                   ((uint16_t)raw[4] << 10)) & 0x07FFu) - DBUS_CH_OFFSET);
    const int16_t ch3 = (int16_t)(((((uint16_t)raw[4] >> 1) | ((uint16_t)raw[5] << 7)) & 0x07FFu) - DBUS_CH_OFFSET);
    const uint8_t s1 = (uint8_t)((raw[5] >> 4) & 0x03u);
    const uint8_t s2 = (uint8_t)((raw[5] >> 6) & 0x03u);
    const int16_t wheel = (int16_t)((((uint16_t)raw[16] | ((uint16_t)raw[17] << 8)) & 0x07FFu) - DBUS_CH_OFFSET);

    if (abs(ch0) > DBUS_CH_RANGE || abs(ch1) > DBUS_CH_RANGE ||
        abs(ch2) > DBUS_CH_RANGE || abs(ch3) > DBUS_CH_RANGE ||
        abs(wheel) > DBUS_CH_RANGE || !dbus_sw_valid(s1) || !dbus_sw_valid(s2))
        return false;

    out->ch[0] = ch0;
    out->ch[1] = ch1;
    out->ch[2] = ch2;
    out->ch[3] = ch3;
    out->wheel = wheel;
    out->s1 = s1;
    out->s2 = s2;
    out->mouse_x = (int16_t)((uint16_t)raw[6] | ((uint16_t)raw[7] << 8));
    out->mouse_y = (int16_t)((uint16_t)raw[8] | ((uint16_t)raw[9] << 8));
    out->mouse_z = (int16_t)((uint16_t)raw[10] | ((uint16_t)raw[11] << 8));
    out->mouse_l = raw[12];
    out->mouse_r = raw[13];
    out->key_bits = (uint16_t)raw[14] | ((uint16_t)raw[15] << 8);
    out->rx_count++;
    out->last_rx_ms = now_ms;
    out->valid = true;
    return true;
}

bsp_status_t dbus_init(dbus_t *dev, const dbus_cfg_t *cfg)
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
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = DBUS_FRAME_SIZE,
        .rx_cb = dbus_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void dbus_get_state(const dbus_t *dev, dbus_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    DBUS_LOCK();
    *out = dev->state;
    DBUS_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
