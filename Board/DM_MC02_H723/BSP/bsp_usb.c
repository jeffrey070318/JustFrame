/**
 * @file bsp_usb.c
 * @brief DM_MC02_H723 USB CDC 适配实现；未启用 USB CDC 栈时提供安全降级实现。
 */

#include "bsp_usb.h"
#include <stddef.h>

#if defined(BOARD_ENABLE_USB_CDC) && BOARD_ENABLE_USB_CDC
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;
static bsp_usb_cfg_t s_usb_cfg;
static bool s_usb_started;

static void usb_rx_bridge(const uint8_t *buf, uint32_t len)
{
    if (s_usb_cfg.rx_cb != NULL && buf != NULL && len > 0u)
        s_usb_cfg.rx_cb(buf, (uint16_t)len, s_usb_cfg.ctx);
}

static void usb_tx_bridge(void)
{
    if (s_usb_cfg.tx_done_cb != NULL)
        s_usb_cfg.tx_done_cb(s_usb_cfg.ctx);
}

bsp_status_t bsp_usb_init(const bsp_usb_cfg_t *cfg)
{
    if (cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_usb_cfg = *cfg;
    const bool need_start = !s_usb_started;
    s_usb_started = true;
    __set_PRIMASK(primask);

    if (need_start)
        MX_USB_DEVICE_Init();

    return BSP_OK;
}

void jf_board_usb_rx_cb(const uint8_t *buf, uint32_t len)
{
    usb_rx_bridge(buf, len);
}

void jf_board_usb_tx_done_cb(void)
{
    usb_tx_bridge();
}

bool bsp_usb_is_ready(void)
{
    return (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) &&
           (hUsbDeviceHS.pClassData != NULL);
}

bool bsp_usb_is_tx_busy(void)
{
    if (!bsp_usb_is_ready())
        return false;
    const USBD_CDC_HandleTypeDef *hcdc = (const USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    return hcdc->TxState != 0u;
}

bsp_status_t bsp_usb_transmit(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;
    if (!bsp_usb_is_ready())
        return BSP_ERR_NOT_READY;
    return CDC_Transmit_HS((uint8_t *)data, len) == USBD_OK ? BSP_OK : BSP_ERR_BUSY;
}

#else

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

#endif
