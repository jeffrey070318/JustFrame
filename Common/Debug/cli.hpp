/**
 * @file cli.hpp
 * @brief 零堆分配轻量串口 CLI Shell（免 _printf_float 浮点解析与格式化，支持成员函数自注册与 ISR 安全接收队列）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "ring_buffer.hpp"

namespace jf {

inline constexpr uint8_t kCliMaxCommands = 24u;
inline constexpr uint16_t kCliLineCap = 96u;
inline constexpr uint8_t kCliMaxArgs = 8u;
inline constexpr std::size_t kCliRxRingCap = 128u;

class Cli {
public:
    using WriteFn = void (*)(const char *data, std::size_t len, void *ctx);
    using CmdFn = int (*)(Cli &cli, int argc, char *argv[], void *cmd_ctx);

    struct Command {
        const char *name{nullptr};
        const char *help{nullptr};
        CmdFn fn{nullptr};
        void *ctx{nullptr};
    };

    Cli() noexcept = default;

    bool Init(WriteFn write_fn, void *write_ctx = nullptr, bool echo = true) noexcept;

    /* 打开 bsp_uart 并在中断回调中仅向环形队列推字节，命令执行交由 Poll 在任务上下文运行。 */
    bsp_status_t InitUart(bsp_uart_port_t port, uint32_t baudrate = 115200u,
                          bool echo = true) noexcept;

    bool Register(const char *name, const char *help, CmdFn fn, void *ctx = nullptr) noexcept;

    /* 将任意模块实例的成员函数注册为 CLI 命令，零堆分配。 */
    template <typename Obj, int (Obj::*Method)(Cli &, int, char **)>
    bool RegisterMember(const char *name, const char *help, Obj *obj) noexcept {
        if (obj == nullptr) {
            return false;
        }
        return Register(
            name, help,
            [](Cli &c, int argc, char *argv[], void *ctx) -> int {
                return (static_cast<Obj *>(ctx)->*Method)(c, argc, argv);
            },
            obj);
    }

    /* 同步喂入字节流，遇 \r 或 \n 自动分词并执行命令（内置 help），仅限非中断上下文调用。 */
    void Feed(const uint8_t *data, std::size_t len) noexcept;

    /* ISR 安全入口：仅写入接收环形队列，不执行命令也不触发发送。 */
    std::size_t RxPush(const uint8_t *data, std::size_t len) noexcept;

    /* 任务上下文轮询消费接收队列并执行命令，返回本次消费字节数。 */
    std::size_t Poll() noexcept;

    /* 直接执行单行命令（不含换行符），未知命令返回 -127。 */
    int ExecLine(const char *line) noexcept;

    /* 轻量输出辅助，无需链接 _printf_float。 */
    void Puts(const char *str) noexcept;
    void PutInt(int32_t val) noexcept;
    void PutFloat(float val, uint8_t decimals = 3u) noexcept;

    /* 轻量整型与浮点解析，不依赖 strtof 浮点库。 */
    static bool ParseInt(const char *s, int32_t &out) noexcept;
    static bool ParseFloat(const char *s, float &out) noexcept;

    uint32_t RxDropBytes() const noexcept { return rx_drop_bytes_; }
    uint8_t CommandCount() const noexcept { return cmd_count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    void WriteRaw(const char *s, std::size_t len) noexcept;
    static void UartWriterThunk(const char *data, std::size_t len, void *ctx) noexcept;
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;

    WriteFn write_fn_{nullptr};
    void *write_ctx_{nullptr};
    bsp_uart_dev_t *uart_{nullptr};
    Command cmds_[kCliMaxCommands]{};
    uint8_t cmd_count_{0u};
    char line_[kCliLineCap]{};
    uint16_t line_len_{0u};
    RingBuffer rx_ring_{};
    uint8_t rx_storage_[kCliRxRingCap]{};
    uint32_t rx_drop_bytes_{0u};
    bool echo_{false};
    bool initialized_{false};
};

} // namespace jf
