/**
 * @file bsp_usb.h
 * @brief 平台无关 USB CDC 虚拟串口薄封装接口，屏蔽全速/高速设备栈句柄差异。
 */

#ifndef BSP_USB_H
#define BSP_USB_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 回调在 USB 中断上下文执行，禁止阻塞；data 仅在回调期间有效。 */
typedef void (*bsp_usb_rx_cb_t)(const uint8_t *data, uint16_t len, void *ctx);
typedef void (*bsp_usb_tx_done_cb_t)(void *ctx);

typedef struct
{
    bsp_usb_rx_cb_t rx_cb;
    bsp_usb_tx_done_cb_t tx_done_cb;
    void *ctx;
} bsp_usb_cfg_t;

bsp_status_t bsp_usb_init(const bsp_usb_cfg_t *cfg);
bool bsp_usb_is_ready(void);
bool bsp_usb_is_tx_busy(void);

/* 异步提交发送，发送完成前调用方不得覆写 data。 */
bsp_status_t bsp_usb_transmit(const uint8_t *data, uint16_t len);


#ifdef __cplusplus
}
#endif

#endif
