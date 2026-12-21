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

#define CLI_MAX_COMMANDS 24u
#define CLI_LINE_CAP     96u
#define CLI_MAX_ARGS     8u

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
    bool echo;
    bool initialized;
};

bool cli_init(cli_t *cli, cli_write_fn_t write_fn, void *write_ctx, bool echo);

/* 便捷直连 bsp_uart（打开串口、挂接接收喂入并自动通过串口回显/输出）。 */
bsp_status_t cli_init_uart(cli_t *cli, bsp_uart_port_t port, uint32_t baudrate, bool echo);
bool cli_register(cli_t *cli, const char *name, const char *help, cli_cmd_fn_t fn, void *ctx);

/* 喂入串口接收字节流；遇到 \r 或 \n 自动分词并执行命令（内置 help 命令）。 */
void cli_feed(cli_t *cli, const uint8_t *data, size_t len);

/* 直接执行单行命令（不含换行符），返回命令退出码（未知命令返回 -127）。 */
int cli_exec_line(cli_t *cli, const char *line);

/* 轻量输出辅助，无需链接 _printf_float。 */
void cli_puts(cli_t *cli, const char *str);
void cli_put_int(cli_t *cli, int32_t val);
void cli_put_float(cli_t *cli, float val, uint8_t decimals);

/* 轻量浮点与整型解析（不依赖 strtof 浮点库膨胀）。 */
bool cli_parse_int(const char *s, int32_t *out);
bool cli_parse_float(const char *s, float *out);

#endif
