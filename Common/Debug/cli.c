/**
 * @file cli.c
 * @brief 零堆分配轻量串口 CLI Shell 实现。
 */

#include "cli.h"
#include <math.h>
#include <string.h>

static void cli_write_raw(cli_t *cli, const char *s, size_t len)
{
    if (cli != NULL && cli->write_fn != NULL && s != NULL && len > 0u)
        cli->write_fn(s, len, cli->write_ctx);
}

void cli_puts(cli_t *cli, const char *str)
{
    if (str == NULL)
        return;
    cli_write_raw(cli, str, strlen(str));
}

void cli_put_int(cli_t *cli, int32_t val)
{
    char buf[16];
    uint8_t idx = 0u;
    uint32_t mag = 0u;

    if (val < 0)
    {
        cli_write_raw(cli, "-", 1u);
        mag = (uint32_t)(-(val + 1)) + 1u;
    }
    else
    {
        mag = (uint32_t)val;
    }

    do
    {
        buf[idx++] = (char)('0' + (mag % 10u));
        mag /= 10u;
    } while (mag > 0u && idx < sizeof(buf));

    char rev[16];
    for (uint8_t i = 0u; i < idx; ++i)
        rev[i] = buf[idx - 1u - i];
    cli_write_raw(cli, rev, idx);
}

void cli_put_float(cli_t *cli, float val, uint8_t decimals)
{
    if (!isfinite(val))
    {
        cli_puts(cli, "nan");
        return;
    }

    if (decimals > 6u)
        decimals = 6u;

    char out[24];
    uint8_t pos = 0u;

    if (val < 0.0f)
    {
        out[pos++] = '-';
        val = -val;
    }

    uint32_t scale = 1u;
    for (uint8_t i = 0u; i < decimals; ++i)
        scale *= 10u;

    const float scaled = val * (float)scale + 0.5f;
    const uint32_t total = (uint32_t)scaled;
    uint32_t int_part = total / scale;
    uint32_t frac_part = total % scale;

    char ibuf[12];
    uint8_t ilen = 0u;
    do
    {
        ibuf[ilen++] = (char)('0' + (int_part % 10u));
        int_part /= 10u;
    } while (int_part > 0u && ilen < sizeof(ibuf));

    for (uint8_t i = 0u; i < ilen; ++i)
        out[pos++] = ibuf[ilen - 1u - i];

    if (decimals > 0u)
    {
        out[pos++] = '.';
        for (uint8_t i = decimals; i > 0u; --i)
        {
            out[pos + i - 1u] = (char)('0' + (frac_part % 10u));
            frac_part /= 10u;
        }
        pos = (uint8_t)(pos + decimals);
    }

    cli_write_raw(cli, out, pos);
}

bool cli_parse_int(const char *s, int32_t *out)
{
    if (s == NULL || out == NULL || *s == '\0')
        return false;

    bool neg = false;
    if (*s == '-')
    {
        neg = true;
        ++s;
    }
    else if (*s == '+')
    {
        ++s;
    }

    if (*s < '0' || *s > '9')
        return false;

    uint32_t acc = 0u;
    while (*s >= '0' && *s <= '9')
    {
        acc = acc * 10u + (uint32_t)(*s - '0');
        ++s;
    }
    if (*s != '\0')
        return false;

    *out = neg ? -(int32_t)acc : (int32_t)acc;
    return true;
}

bool cli_parse_float(const char *s, float *out)
{
    if (s == NULL || out == NULL || *s == '\0')
        return false;

    bool neg = false;
    if (*s == '-')
    {
        neg = true;
        ++s;
    }
    else if (*s == '+')
    {
        ++s;
    }

    bool has_digit = false;
    double acc = 0.0;
    while (*s >= '0' && *s <= '9')
    {
        has_digit = true;
        acc = acc * 10.0 + (double)(*s - '0');
        ++s;
    }

    if (*s == '.')
    {
        ++s;
        double place = 0.1;
        while (*s >= '0' && *s <= '9')
        {
            has_digit = true;
            acc += (double)(*s - '0') * place;
            place *= 0.1;
            ++s;
        }
    }

    if (!has_digit || *s != '\0')
        return false;

    *out = (float)(neg ? -acc : acc);
    return true;
}

bool cli_init(cli_t *cli, cli_write_fn_t write_fn, void *write_ctx, bool echo)
{
    if (cli == NULL)
        return false;
    memset(cli, 0, sizeof(*cli));
    cli->write_fn = write_fn;
    cli->write_ctx = write_ctx;
    cli->echo = echo;
    (void)ring_buffer_init(&cli->rx_ring, cli->rx_storage, sizeof(cli->rx_storage));
    cli->initialized = true;
    return true;
}

static void cli_uart_writer(const char *data, size_t len, void *ctx)
{
    cli_t *cli = (cli_t *)ctx;
    if (cli == NULL || cli->uart == NULL || data == NULL || len == 0u)
        return;
    (void)bsp_uart_send(cli->uart, (const uint8_t *)data, (uint16_t)len, BSP_UART_TX_BLOCKING);
}

static void cli_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)cli_rx_push((cli_t *)ctx, data, len);
}

size_t cli_rx_push(cli_t *cli, const uint8_t *data, size_t len)
{
    if (cli == NULL || !cli->initialized || data == NULL || len == 0u)
        return 0u;

    const size_t written = ring_buffer_write(&cli->rx_ring, data, len);
    if (written < len)
        cli->rx_drop_bytes += (uint32_t)(len - written);
    return written;
}

size_t cli_poll(cli_t *cli)
{
    if (cli == NULL || !cli->initialized)
        return 0u;

    uint8_t chunk[32];
    size_t total = 0u;
    for (;;)
    {
        const size_t n = ring_buffer_read(&cli->rx_ring, chunk, sizeof(chunk));
        if (n == 0u)
            break;
        cli_feed(cli, chunk, n);
        total += n;
    }
    return total;
}

bsp_status_t cli_init_uart(cli_t *cli, bsp_uart_port_t port, uint32_t baudrate, bool echo)
{
    if (cli == NULL || port == 0u)
        return BSP_ERR_INVALID_ARG;
    if (!cli_init(cli, cli_uart_writer, cli, echo))
        return BSP_ERR_INVALID_ARG;

    const bsp_uart_cfg_t ucfg = {
        .port = port,
        .baudrate = (baudrate > 0u) ? baudrate : 115200u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_cb = cli_uart_rx_cb,
        .ctx = cli,
    };
    cli->uart = bsp_uart_open(&ucfg);
    if (cli->uart == NULL)
    {
        cli->initialized = false;
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

bool cli_register(cli_t *cli, const char *name, const char *help, cli_cmd_fn_t fn, void *ctx)
{
    if (cli == NULL || !cli->initialized || name == NULL || *name == '\0' || fn == NULL)
        return false;

    for (uint8_t i = 0u; i < cli->cmd_count; ++i)
    {
        if (strcmp(cli->cmds[i].name, name) == 0)
        {
            cli->cmds[i].help = (help != NULL) ? help : "";
            cli->cmds[i].fn = fn;
            cli->cmds[i].ctx = ctx;
            return true;
        }
    }

    if (cli->cmd_count >= CLI_MAX_COMMANDS)
        return false;

    cli_cmd_t *c = &cli->cmds[cli->cmd_count++];
    c->name = name;
    c->help = (help != NULL) ? help : "";
    c->fn = fn;
    c->ctx = ctx;
    return true;
}

int cli_exec_line(cli_t *cli, const char *line)
{
    if (cli == NULL || !cli->initialized || line == NULL)
        return -1;

    char work[CLI_LINE_CAP];
    const size_t raw_len = strlen(line);
    const size_t copy_len = (raw_len < (CLI_LINE_CAP - 1u)) ? raw_len : (CLI_LINE_CAP - 1u);
    memcpy(work, line, copy_len);
    work[copy_len] = '\0';

    char *argv[CLI_MAX_ARGS];
    int argc = 0;
    char *p = work;

    while (*p != '\0' && argc < (int)CLI_MAX_ARGS)
    {
        while (*p == ' ' || *p == '\t')
            ++p;
        if (*p == '\0')
            break;
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t')
            ++p;
        if (*p != '\0')
            *p++ = '\0';
    }

    if (argc == 0)
        return 0;

    if (strcmp(argv[0], "help") == 0)
    {
        for (uint8_t i = 0u; i < cli->cmd_count; ++i)
        {
            cli_puts(cli, cli->cmds[i].name);
            if (cli->cmds[i].help[0] != '\0')
            {
                cli_puts(cli, " - ");
                cli_puts(cli, cli->cmds[i].help);
            }
            cli_puts(cli, "\r\n");
        }
        return 0;
    }

    for (uint8_t i = 0u; i < cli->cmd_count; ++i)
    {
        if (strcmp(cli->cmds[i].name, argv[0]) == 0)
            return cli->cmds[i].fn(cli, argc, argv, cli->cmds[i].ctx);
    }

    cli_puts(cli, "ERR: unknown cmd\r\n");
    return -127;
}

void cli_feed(cli_t *cli, const uint8_t *data, size_t len)
{
    if (cli == NULL || !cli->initialized || data == NULL)
        return;

    for (size_t i = 0u; i < len; ++i)
    {
        const char ch = (char)data[i];
        if (ch == '\r' || ch == '\n')
        {
            if (cli->echo)
                cli_puts(cli, "\r\n");
            if (cli->line_len > 0u)
            {
                cli->line[cli->line_len] = '\0';
                (void)cli_exec_line(cli, cli->line);
                cli->line_len = 0u;
            }
            continue;
        }

        if (ch == '\b' || ch == 0x7Fu)
        {
            if (cli->line_len > 0u)
            {
                cli->line_len -= 1u;
                if (cli->echo)
                    cli_puts(cli, "\b \b");
            }
            continue;
        }

        if (cli->line_len < (CLI_LINE_CAP - 1u))
        {
            cli->line[cli->line_len++] = ch;
            if (cli->echo)
                cli_write_raw(cli, &ch, 1u);
        }
    }
}
