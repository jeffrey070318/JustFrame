/**
 * @file tjc_hmi.h
 * @brief 淘晶驰（TJC）串口屏指令帧发送与 0x65 触摸事件流式解包驱动（0xFF 0xFF 0xFF 结尾）。
 */

#ifndef TJC_HMI_H
#define TJC_HMI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t page_id;
    uint8_t comp_id;
    uint8_t event; /* 1=按下, 0=抬起 */
} tjc_touch_event_t;

typedef void (*tjc_touch_cb_t)(const tjc_touch_event_t *evt, void *ctx);

typedef struct
{
    bsp_uart_dev_t *uart;
    tjc_touch_cb_t touch_cb;
    void *ctx;
    uint8_t rx_buf[16];
    uint8_t rx_len;
    uint32_t touch_count;
} tjc_hmi_t;

void tjc_hmi_init(tjc_hmi_t *hmi, bsp_uart_dev_t *uart, tjc_touch_cb_t touch_cb, void *ctx);

/* 打包带 0xFF 0xFF 0xFF 结束符的 ASCII 指令帧，返回总字节数。 */
uint16_t tjc_hmi_pack_cmd(const char *cmd, uint8_t *out_buf, size_t out_cap);
bsp_status_t tjc_hmi_send_cmd(tjc_hmi_t *hmi, const char *cmd);
bsp_status_t tjc_hmi_set_text(tjc_hmi_t *hmi, const char *obj_name, const char *text);
bsp_status_t tjc_hmi_set_val(tjc_hmi_t *hmi, const char *obj_name, int32_t val);
bsp_status_t tjc_hmi_add_wave(tjc_hmi_t *hmi, uint8_t comp_id, uint8_t ch, uint8_t val);

/* 流式喂入串口字节，解析 7 字节 0x65 page comp event FF FF FF 触摸事件，返回解析事件数。 */
uint16_t tjc_hmi_feed_bytes(tjc_hmi_t *hmi, const uint8_t *data, size_t len);


#ifdef __cplusplus
}
#endif

#endif
