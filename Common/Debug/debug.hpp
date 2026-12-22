/**
 * @file debug.hpp
 * @brief C++17 调试与运维封装：支持成员函数自注册的 ISR 安全 Cli、VOFA/SerialPlot 波形与台架 MotorTest/SignalGenerator。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "cli.h"
#include "motor_test.h"
#include "motor_zero.h"
#include "serialplot.h"
#include "signal_generator.h"
#include "vofa.h"

namespace jf {

class Cli {
public:
    bool Init(cli_write_fn_t write_fn, void *write_ctx = nullptr, bool echo = true) noexcept {
        return cli_init(&cli_, write_fn, write_ctx, echo);
    }

    bsp_status_t InitUart(bsp_uart_port_t port, uint32_t baudrate = 115200u,
                          bool echo = true) noexcept {
        return cli_init_uart(&cli_, port, baudrate, echo);
    }

    bool Register(const char *name, const char *help, cli_cmd_fn_t fn,
                  void *ctx = nullptr) noexcept {
        return cli_register(&cli_, name, help, fn, ctx);
    }

    /* 借鉴 XRobot 模块自注册命令风格：直接将任意模块实例的成员函数注册为 CLI 命令，零堆分配。 */
    template <typename Obj, int (Obj::*Method)(cli_t *, int, char **)>
    bool RegisterMember(const char *name, const char *help, Obj *obj) noexcept {
        if (obj == nullptr) {
            return false;
        }
        return cli_register(
            &cli_, name, help,
            [](cli_t *c, int argc, char *argv[], void *ctx) -> int {
                return (static_cast<Obj *>(ctx)->*Method)(c, argc, argv);
            },
            obj);
    }

    size_t RxPush(const uint8_t *data, size_t len) noexcept { return cli_rx_push(&cli_, data, len); }
    size_t Poll() noexcept { return cli_poll(&cli_); }
    int ExecLine(const char *line) noexcept { return cli_exec_line(&cli_, line); }
    void Puts(const char *s) noexcept { cli_puts(&cli_, s); }
    void PutInt(int32_t v) noexcept { cli_put_int(&cli_, v); }
    void PutFloat(float v, uint8_t decimals = 3u) noexcept { cli_put_float(&cli_, v, decimals); }
    cli_t &Raw() noexcept { return cli_; }

private:
    cli_t cli_{};
};

class Vofa {
public:
    template <std::size_t N>
    static bsp_status_t SendJustFloat(bsp_uart_dev_t *uart, const std::array<float, N> &ch,
                                      bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept {
        static_assert(N >= 1u && N <= VOFA_MAX_CHANNELS, "VOFA 通道数越界");
        return vofa_send_justfloat_uart(uart, ch.data(), static_cast<uint8_t>(N), mode);
    }
};

class SerialPlot {
public:
    template <std::size_t N>
    static bsp_status_t SendFloat(bsp_uart_dev_t *uart, const std::array<float, N> &ch,
                                  bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept {
        static_assert(N >= 1u && N <= SERIALPLOT_MAX_CHANNELS, "SerialPlot 通道数越界");
        return serialplot_send_float_uart(uart, ch.data(), static_cast<uint8_t>(N), mode);
    }
};

class SignalGenerator {
public:
    bool Init(const sig_gen_cfg_t &cfg) noexcept { return sig_gen_init(&sg_, &cfg); }
    float Step(float dt_s) noexcept { return sig_gen_step(&sg_, dt_s); }
    void Reset() noexcept { sig_gen_reset(&sg_); }

private:
    sig_gen_t sg_{};
};

class MotorTest {
public:
    bool Init(const motor_test_cfg_t &cfg) noexcept { return motor_test_init(&mt_, &cfg); }
    void Start() noexcept { motor_test_start(&mt_); }
    void Stop() noexcept { motor_test_stop(&mt_); }
    float Step(const motor_test_feedback_t &fb, float dt_s, uint32_t now_ms) noexcept {
        return motor_test_step(&mt_, &fb, dt_s, now_ms);
    }
    const motor_test_t &Raw() const noexcept { return mt_; }

private:
    motor_test_t mt_{};
};

} // namespace jf
