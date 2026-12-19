/**
 * @file bsp_usb.c
 * @brief MSPM0G3507 USB CDC 空实现（MSPM0G3507 无片上 USB 外设，统一返回不支持状态）。
 */

#include "bsp_usb.h"

bsp_status_t bsp_usb_init(const bsp_usb_cfg_t *cfg)
{
    (void)cfg;
    return BSP_ERR_UNSUPPORTED;
}

bool bsp_usb_is_ready(void)
{
    return false;
}

bool bsp_usb_is_tx_busy(void)
{
    return false;
}

bsp_status_t bsp_usb_transmit(const uint8_t *data, uint16_t len)
{
    (void)data;
    (void)len;
    return BSP_ERR_UNSUPPORTED;
}
