/**
 * @file cli.cpp
 * @brief 零堆分配轻量串口 CLI Shell 实现。
 */

#include "cli.hpp"
#include <cmath>
#include <cstring>

namespace jf {

void Cli::WriteRaw(const char *s, std::size_t len) noexcept {
    if (write_fn_ != nullptr && s != nullptr && len > 0u) {
        write_fn_(s, len, write_ctx_);
    }
}

void Cli::Puts(const char *str) noexcept {
    if (str == nullptr) {
        return;
    }
    WriteRaw(str, std::strlen(str));
}

void Cli::PutInt(int32_t val) noexcept {
    char buf[16];
    uint8_t idx = 0u;
    uint32_t mag = 0u;

    if (val < 0) {
        WriteRaw("-", 1u);
        mag = static_cast<uint32_t>(-(val + 1)) + 1u;
    } else {
        mag = static_cast<uint32_t>(val);
    }

    do {
        buf[idx++] = static_cast<char>('0' + (mag % 10u));
        mag /= 10u;
    } while (mag > 0u && idx < sizeof(buf));

    char rev[16];
    for (uint8_t i = 0u; i < idx; ++i) {
        rev[i] = buf[idx - 1u - i];
    }
    WriteRaw(rev, idx);
}

void Cli::PutFloat(float val, uint8_t decimals) noexcept {
    if (!std::isfinite(val)) {
        Puts("nan");
        return;
    }

    if (decimals > 6u) {
        decimals = 6u;
    }

    char out[24];
    uint8_t pos = 0u;

    if (val < 0.0f) {
        out[pos++] = '-';
        val = -val;
    }

    uint32_t scale = 1u;
    for (uint8_t i = 0u; i < decimals; ++i) {
        scale *= 10u;
    }

    const float scaled = val * static_cast<float>(scale) + 0.5f;
    const uint32_t total = static_cast<uint32_t>(scaled);
    uint32_t int_part = total / scale;
    uint32_t frac_part = total % scale;

    char ibuf[12];
    uint8_t ilen = 0u;
    do {
        ibuf[ilen++] = static_cast<char>('0' + (int_part % 10u));
        int_part /= 10u;
    } while (int_part > 0u && ilen < sizeof(ibuf));

    for (uint8_t i = 0u; i < ilen; ++i) {
        out[pos++] = ibuf[ilen - 1u - i];
    }

    if (decimals > 0u) {
        out[pos++] = '.';
        for (uint8_t i = decimals; i > 0u; --i) {
            out[pos + i - 1u] = static_cast<char>('0' + (frac_part % 10u));
            frac_part /= 10u;
        }
        pos = static_cast<uint8_t>(pos + decimals);
    }

    WriteRaw(out, pos);
}

bool Cli::ParseInt(const char *s, int32_t &out) noexcept {
    if (s == nullptr || *s == '\0') {
        return false;
    }

    bool neg = false;
    if (*s == '-') {
        neg = true;
        ++s;
    } else if (*s == '+') {
        ++s;
    }

    if (*s < '0' || *s > '9') {
        return false;
    }

    uint32_t acc = 0u;
    while (*s >= '0' && *s <= '9') {
        acc = acc * 10u + static_cast<uint32_t>(*s - '0');
        ++s;
    }
    if (*s != '\0') {
        return false;
    }

    out = neg ? -static_cast<int32_t>(acc) : static_cast<int32_t>(acc);
    return true;
}

bool Cli::ParseFloat(const char *s, float &out) noexcept {
    if (s == nullptr || *s == '\0') {
        return false;
    }

    bool neg = false;
    if (*s == '-') {
        neg = true;
        ++s;
    } else if (*s == '+') {
        ++s;
    }

    bool has_digit = false;
    double acc = 0.0;
    while (*s >= '0' && *s <= '9') {
        has_digit = true;
        acc = acc * 10.0 + static_cast<double>(*s - '0');
        ++s;
    }

    if (*s == '.') {
        ++s;
        double place = 0.1;
        while (*s >= '0' && *s <= '9') {
            has_digit = true;
            acc += static_cast<double>(*s - '0') * place;
            place *= 0.1;
            ++s;
        }
    }

    if (!has_digit || *s != '\0') {
        return false;
    }

    out = static_cast<float>(neg ? -acc : acc);
    return true;
}

bool Cli::Init(WriteFn write_fn, void *write_ctx, bool echo) noexcept {
    write_fn_ = write_fn;
    write_ctx_ = write_ctx;
    uart_ = nullptr;
    cmd_count_ = 0u;
    line_len_ = 0u;
    rx_drop_bytes_ = 0u;
    echo_ = echo;
    (void)rx_ring_.Init(rx_storage_, sizeof(rx_storage_));
    initialized_ = true;
    return true;
}

void Cli::UartWriterThunk(const char *data, std::size_t len, void *ctx) noexcept {
    auto *cli = static_cast<Cli *>(ctx);
    if (cli == nullptr || cli->uart_ == nullptr || data == nullptr || len == 0u) {
        return;
    }
    (void)bsp_uart_send(cli->uart_, reinterpret_cast<const uint8_t *>(data),
                        static_cast<uint16_t>(len), BSP_UART_TX_BLOCKING);
}

void Cli::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    auto *cli = static_cast<Cli *>(ctx);
    if (cli != nullptr) {
        (void)cli->RxPush(data, len);
    }
}

std::size_t Cli::RxPush(const uint8_t *data, std::size_t len) noexcept {
    if (!initialized_ || data == nullptr || len == 0u) {
        return 0u;
    }
    const std::size_t written = rx_ring_.Write(data, len);
    if (written < len) {
        rx_drop_bytes_ += static_cast<uint32_t>(len - written);
    }
    return written;
}

std::size_t Cli::Poll() noexcept {
    if (!initialized_) {
        return 0u;
    }

    uint8_t chunk[32];
    std::size_t total = 0u;
    for (;;) {
        const std::size_t n = rx_ring_.Read(chunk, sizeof(chunk));
        if (n == 0u) {
            break;
        }
        Feed(chunk, n);
        total += n;
    }
    return total;
}

bsp_status_t Cli::InitUart(bsp_uart_port_t port, uint32_t baudrate, bool echo) noexcept {
    if (port == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    (void)Init(UartWriterThunk, this, echo);

    bsp_uart_cfg_t ucfg{};
    ucfg.port = port;
    ucfg.baudrate = (baudrate > 0u) ? baudrate : 115200u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr) {
        initialized_ = false;
        return BSP_ERR_IO;
    }
    return BSP_OK;
}

bool Cli::Register(const char *name, const char *help, CmdFn fn, void *ctx) noexcept {
    if (!initialized_ || name == nullptr || *name == '\0' || fn == nullptr) {
        return false;
    }

    const char *safe_help = (help != nullptr) ? help : "";
    for (uint8_t i = 0u; i < cmd_count_; ++i) {
        if (std::strcmp(cmds_[i].name, name) == 0) {
            cmds_[i].help = safe_help;
            cmds_[i].fn = fn;
            cmds_[i].ctx = ctx;
            return true;
        }
    }

    if (cmd_count_ >= kCliMaxCommands) {
        return false;
    }

    cmds_[cmd_count_++] = Command{name, safe_help, fn, ctx};
    return true;
}

int Cli::ExecLine(const char *line) noexcept {
    if (!initialized_ || line == nullptr) {
        return -1;
    }

    char work[kCliLineCap];
    const std::size_t raw_len = std::strlen(line);
    const std::size_t copy_len = (raw_len < (kCliLineCap - 1u)) ? raw_len : (kCliLineCap - 1u);
    std::memcpy(work, line, copy_len);
    work[copy_len] = '\0';

    char *argv[kCliMaxArgs];
    int argc = 0;
    char *p = work;

    while (*p != '\0' && argc < static_cast<int>(kCliMaxArgs)) {
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            ++p;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }

    if (argc == 0) {
        return 0;
    }

    if (std::strcmp(argv[0], "help") == 0) {
        for (uint8_t i = 0u; i < cmd_count_; ++i) {
            Puts(cmds_[i].name);
            if (cmds_[i].help[0] != '\0') {
                Puts(" - ");
                Puts(cmds_[i].help);
            }
            Puts("\r\n");
        }
        return 0;
    }

    for (uint8_t i = 0u; i < cmd_count_; ++i) {
        if (std::strcmp(cmds_[i].name, argv[0]) == 0) {
            return cmds_[i].fn(*this, argc, argv, cmds_[i].ctx);
        }
    }

    Puts("ERR: unknown cmd\r\n");
    return -127;
}

void Cli::Feed(const uint8_t *data, std::size_t len) noexcept {
    if (!initialized_ || data == nullptr) {
        return;
    }

    for (std::size_t i = 0u; i < len; ++i) {
        const char ch = static_cast<char>(data[i]);
        if (ch == '\r' || ch == '\n') {
            if (echo_) {
                Puts("\r\n");
            }
            if (line_len_ > 0u) {
                line_[line_len_] = '\0';
                (void)ExecLine(line_);
                line_len_ = 0u;
            }
            continue;
        }

        if (ch == '\b' || ch == 0x7Fu) {
            if (line_len_ > 0u) {
                line_len_ -= 1u;
                if (echo_) {
                    Puts("\b \b");
                }
            }
            continue;
        }

        if (line_len_ < (kCliLineCap - 1u)) {
            line_[line_len_++] = ch;
            if (echo_) {
                WriteRaw(&ch, 1u);
            }
        }
    }
}

} // namespace jf
