/**
 * @file supercap.c
 * @brief RM2025 超级电容 CAN 收发实现。
 */

#include "supercap.h"
#include "bsp_dwt.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define SUPERCAP_LOCK()   taskENTER_CRITICAL()
#define SUPERCAP_UNLOCK() taskEXIT_CRITICAL()
#else
#define SUPERCAP_LOCK()   ((void)0)
#define SUPERCAP_UNLOCK() ((void)0)
#endif

static void supercap_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    supercap_t *dev = (supercap_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (supercap_parse_frame(&dev->state, frame->data, now_ms) && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bool supercap_parse_frame(supercap_state_t *out, const uint8_t data[8], uint32_t now_ms)
{
    if (out == NULL || data == NULL)
        return false;

    supercap_rx_frame_t raw;
    memcpy(&raw, data, sizeof(raw));
    if (!isfinite(raw.chassis_power_w))
        return false;

    out->output_enabled = (raw.status_code & 0x01u) != 0u;
    out->new_format = (raw.status_code & 0x80u) != 0u;
    out->limit_factor = (supercap_limit_factor_t)((raw.status_code >> 2) & 0x03u);
    out->err_level = (supercap_err_level_t)((raw.status_code >> 4) & 0x03u);
    out->chassis_power_w = raw.chassis_power_w;
    out->chassis_power_limit_w = raw.chassis_power_limit_w;
    out->energy_ratio = (float)raw.cap_energy_raw / SUPERCAP_ENERGY_FULL_RAW;
    out->rx_count++;
    out->last_rx_ms = now_ms;
    out->valid = true;
    return true;
}

bsp_status_t supercap_init(supercap_t *dev, const supercap_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.tx_id == 0u)
        dev->cfg.tx_id = SUPERCAP_DEFAULT_TX_ID;
    if (dev->cfg.rx_id == 0u)
        dev->cfg.rx_id = SUPERCAP_DEFAULT_RX_ID;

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

    const bsp_can_dev_cfg_t can_cfg = {
        .bus = dev->cfg.bus,
        .tx_id = dev->cfg.tx_id,
        .rx_id = dev->cfg.rx_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = supercap_can_rx_cb,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&can_cfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void supercap_get_state(const supercap_t *dev, supercap_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    SUPERCAP_LOCK();
    *out = dev->state;
    SUPERCAP_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}

bsp_status_t supercap_send_ctrl(supercap_t *dev, const supercap_tx_frame_t *ctrl)
{
    if (dev == NULL || !dev->initialized || ctrl == NULL)
        return BSP_ERR_INVALID_ARG;

    uint8_t frame[8];
    memcpy(frame, ctrl, sizeof(frame));
    return bsp_can_send(dev->can_dev, frame, 8u, 0u);
}

bool supercap_parse_xrobot_frame(const uint8_t data[8], supercap_xrobot_state_t *out)
{
    if (data == NULL || out == NULL)
        return false;
    out->power_limit_w = data[0];
    const uint16_t cp = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
    const uint16_t rp = (uint16_t)data[3] | ((uint16_t)data[4] << 8);
    const uint16_t om = (uint16_t)data[5] | ((uint16_t)data[6] << 8);
    out->chassis_power_w = ((float)cp - 16384.0f) / 64.0f;
    out->referee_power_w = ((float)rp - 16384.0f) / 64.0f;
    out->output_max_w = (float)om;
    out->cap_ratio = (float)data[7] / 255.0f;
    return true;
}
