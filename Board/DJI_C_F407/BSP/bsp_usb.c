/**
 * @file bsp_usb.c
 * @brief DJI_C_F407 USB FS CDC 适配实现，通过弱钩子对接 usbd_cdc_if.c 收发回调。
 */

#include "bsp_usb.h"
#include <stddef.h>
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;
static bsp_usb_cfg_t s_usb_cfg;

bsp_status_t bsp_usb_init(const bsp_usb_cfg_t *cfg)
{
    if (cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_usb_cfg = *cfg;
    __set_PRIMASK(primask);
    return BSP_OK;
}

bool bsp_usb_is_ready(void)
{
    return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) &&
           (hUsbDeviceFS.pClassData != NULL);
}

bool bsp_usb_is_tx_busy(void)
{
    if (!bsp_usb_is_ready())
        return false;
    const USBD_CDC_HandleTypeDef *hcdc = (const USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hcdc->TxState != 0u;
}

bsp_status_t bsp_usb_transmit(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (!bsp_usb_is_ready())
        return BSP_ERR_NOT_READY;
    return CDC_Transmit_FS((uint8_t *)data, len) == USBD_OK ? BSP_OK : BSP_ERR_BUSY;
}

void jf_board_usb_rx_cb(const uint8_t *buf, uint32_t len)
{
    if (s_usb_cfg.rx_cb != NULL && buf != NULL && len > 0u)
        s_usb_cfg.rx_cb(buf, (uint16_t)len, s_usb_cfg.ctx);
}

void jf_board_usb_tx_done_cb(void)
{
    if (s_usb_cfg.tx_done_cb != NULL)
        s_usb_cfg.tx_done_cb(s_usb_cfg.ctx);
}
