/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @brief          : DM_MC02_H723 USB HS CDC 虚拟串口实现，通过弱回调桥接 bsp_usb.c
  ******************************************************************************
  */
/* USER CODE END Header */

#include "usbd_cdc_if.h"

#include <string.h>

uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

static uint8_t s_line_coding[7] = {0x00u, 0xC2u, 0x01u, 0x00u, 0x00u, 0x00u, 0x08u};

extern USBD_HandleTypeDef hUsbDeviceHS;

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t *Buf, uint32_t *Len);
static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum);

__weak void jf_board_usb_rx_cb(const uint8_t *buf, uint32_t len)
{
    (void)buf;
    (void)len;
}

__weak void jf_board_usb_tx_done_cb(void)
{
}

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS = {
    CDC_Init_HS,
    CDC_DeInit_HS,
    CDC_Control_HS,
    CDC_Receive_HS,
    CDC_TransmitCplt_HS,
};

static int8_t CDC_Init_HS(void)
{
    USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0u);
    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
    return (int8_t)USBD_OK;
}

static int8_t CDC_DeInit_HS(void)
{
    return (int8_t)USBD_OK;
}

static int8_t CDC_Control_HS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    switch (cmd)
    {
    case CDC_SET_LINE_CODING:
        if (length != sizeof(s_line_coding))
            return (int8_t)USBD_FAIL;
        memcpy(s_line_coding, pbuf, sizeof(s_line_coding));
        break;

    case CDC_GET_LINE_CODING:
        if (length != sizeof(s_line_coding))
            return (int8_t)USBD_FAIL;
        memcpy(pbuf, s_line_coding, sizeof(s_line_coding));
        break;

    default:
        break;
    }
    return (int8_t)USBD_OK;
}

static int8_t CDC_Receive_HS(uint8_t *Buf, uint32_t *Len)
{
    if (Buf != NULL && Len != NULL && *Len > 0u)
        jf_board_usb_rx_cb(Buf, *Len);

    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, Buf);
    USBD_CDC_ReceivePacket(&hUsbDeviceHS);
    return (int8_t)USBD_OK;
}

uint8_t CDC_Transmit_HS(uint8_t *Buf, uint16_t Len)
{
    if (Buf == NULL || Len == 0u ||
        hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED ||
        hUsbDeviceHS.pClassData == NULL)
        return (uint8_t)USBD_FAIL;

    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    if (hcdc->TxState != 0u)
        return (uint8_t)USBD_BUSY;

    USBD_CDC_SetTxBuffer(&hUsbDeviceHS, Buf, Len);
    return USBD_CDC_TransmitPacket(&hUsbDeviceHS);
}

static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
    UNUSED(Buf);
    UNUSED(Len);
    UNUSED(epnum);
    jf_board_usb_tx_done_cb();
    return (int8_t)USBD_OK;
}
