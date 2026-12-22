/**
 * @file cli.h
 * @brief 零堆分配轻量串口 CLI Shell（自带免 _printf_float 的浮点解析与格式化，支持自定义输出通道）。
 */

#ifndef JF_CLI_H
#define JF_CLI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "ring_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CLI_MAX_COMMANDS 24u
#define CLI_LINE_CAP     96u
#define CLI_MAX_ARGS     8u
#define CLI_RX_RING_CAP  128u

typedef struct cli cli_t;
typedef void (*cli_write_fn_t)(const char *data, size_t len, void *ctx);
typedef int (*cli_cmd_fn_t)(cli_t *cli, int argc, char *argv[], void *cmd_ctx);

typedef struct
{
    const char *name;
    const char *help;
    cli_cmd_fn_t fn;
    void *ctx;
} cli_cmd_t;

struct cli
{
    cli_write_fn_t write_fn;
    void *write_ctx;
    bsp_uart_dev_t *uart;
    cli_cmd_t cmds[CLI_MAX_COMMANDS];
    uint8_t cmd_count;
    char line[CLI_LINE_CAP];
    uint16_t line_len;
    ring_buffer_t rx_ring;
    uint8_t rx_storage[CLI_RX_RING_CAP];
    uint32_t rx_drop_bytes;
    bool echo;
    bool initialized;
};

bool cli_init(cli_t *cli, cli_write_fn_t write_fn, void *write_ctx, bool echo);

/* 便捷直连 bsp_uart（打开串口并在中断中仅将字节推入环形队列，命令执行交由 cli_poll 在任务上下文运行）。 */
bsp_status_t cli_init_uart(cli_t *cli, bsp_uart_port_t port, uint32_t baudrate, bool echo);
bool cli_register(cli_t *cli, const char *name, const char *help, cli_cmd_fn_t fn, void *ctx);

/* 同步喂入字节流；遇到 \r 或 \n 自动分词并执行命令（内置 help 命令），仅限任务/非中断上下文调用。 */
void cli_feed(cli_t *cli, const uint8_t *data, size_t len);

/* ISR 安全入口：仅将字节写入接收环形队列，不执行命令也不触发发送。 */
size_t cli_rx_push(cli_t *cli, const uint8_t *data, size_t len);

/* 任务上下文轮询消费 rx_ring 中缓存字节并执行命令，返回本次消费字节数。 */
size_t cli_poll(cli_t *cli);

/* 直接执行单行命令（不含换行符），返回命令退出码（未知命令返回 -127）。 */
int cli_exec_line(cli_t *cli, const char *line);

/* 轻量输出辅助，无需链接 _printf_float。 */
void cli_puts(cli_t *cli, const char *str);
void cli_put_int(cli_t *cli, int32_t val);
void cli_put_float(cli_t *cli, float val, uint8_t decimals);

/* 轻量浮点与整型解析（不依赖 strtof 浮点库膨胀）。 */
bool cli_parse_int(const char *s, int32_t *out);
bool cli_parse_float(const char *s, float *out);


#ifdef __cplusplus
}
#endif

#endif
