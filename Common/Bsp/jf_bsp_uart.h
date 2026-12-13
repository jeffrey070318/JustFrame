/**
 * @file jf_bsp_uart.h
 * @brief 平台无关串口收发与运行期参数覆写接口，隔离 HAL 句柄与 DMA/Cache 细节。
 */

#ifndef JF_BSP_UART_H
#define JF_BSP_UART_H

#include <stdbool.h>
#include <stdint.h>
#include "jf_bsp_status.h"

/* 逻辑串口编号（1 对应 USART1/UART1，依此类推）；当前板卡未引出的端口打开时返回 NULL。 */
typedef enum
{
    JF_UART_1 = 1,
    JF_UART_2 = 2,
    JF_UART_3 = 3,
    JF_UART_4 = 4,
    JF_UART_5 = 5,
    JF_UART_6 = 6,
    JF_UART_7 = 7,
    JF_UART_8 = 8,
    JF_UART_9 = 9,
    JF_UART_10 = 10,
    JF_UART_MAX
} jf_uart_port_t;

typedef enum
{
    JF_UART_PARITY_KEEP = 0,
    JF_UART_PARITY_NONE,
    JF_UART_PARITY_EVEN,
    JF_UART_PARITY_ODD
} jf_uart_parity_t;

typedef enum
{
    JF_UART_STOPBITS_KEEP = 0,
    JF_UART_STOPBITS_1,
    JF_UART_STOPBITS_2
} jf_uart_stopbits_t;

typedef enum
{
    JF_UART_TX_BLOCKING = 0,
    JF_UART_TX_IT,
    JF_UART_TX_DMA
} jf_uart_tx_mode_t;

/* 不透明串口设备句柄，每个物理串口独占一个实例。 */
typedef struct jf_uart_dev jf_uart_dev_t;

/* 接收空闲/满帧回调；在串口/DMA 中断上下文执行，禁止阻塞，data 仅在回调内有效。 */
typedef void (*jf_uart_rx_cb_t)(const uint8_t *data, uint16_t len, void *ctx);

/* 串口打开配置：baudrate=0 / *_KEEP 表示保留 .ioc 默认值；data_bits 按有效数据位填写（如 8E1 填 8 + EVEN）。 */
typedef struct
{
    jf_uart_port_t port;
    uint32_t baudrate;
    uint8_t data_bits;
    jf_uart_parity_t parity;
    jf_uart_stopbits_t stop_bits;
    uint8_t *rx_buf;
    uint16_t rx_buf_size;
    jf_uart_rx_cb_t rx_cb;
    void *ctx;
} jf_uart_cfg_t;

/* 打开串口、按需运行期重配通信参数并启动 DMA 空闲接收；rx_buf 为 NULL 时使用板级内置对齐缓冲。 */
jf_uart_dev_t *jf_uart_open(const jf_uart_cfg_t *cfg);

/* 重新启动空闲 DMA 接收（如故障恢复后由上层显式重启）。 */
jf_status_t jf_uart_restart_rx(jf_uart_dev_t *dev);

/* 发送数据；DMA 模式内部自动处理发送区 D-Cache 清理，调用方在发送完成前不得覆写 data。 */
jf_status_t jf_uart_send(jf_uart_dev_t *dev, const uint8_t *data, uint16_t len, jf_uart_tx_mode_t mode);

/* 查询发送通道是否空闲，用于异步 IT/DMA 连续发包前判忙。 */
bool jf_uart_is_tx_ready(const jf_uart_dev_t *dev);

#endif
