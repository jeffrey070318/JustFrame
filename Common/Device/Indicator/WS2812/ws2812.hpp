/**
 * @file ws2812.hpp
 * @brief WS2812 可编程 RGB 彩灯 SPI 编码驱动（3 MHz SPI 下每 4 位编码 1 位归零码）。
 *
 * 在 STM32H7 上使用 SPI6/BDMA 时，调用方应通过 tx_buf 传入位于 RAM_D3 的静态缓冲区。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_spi.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint16_t kWs2812BytesPerLed = 12u;
inline constexpr uint16_t kWs2812ResetBytes = 64u;

constexpr std::size_t Ws2812BufSize(std::size_t led_count) noexcept {
    return led_count * kWs2812BytesPerLed + 2u * kWs2812ResetBytes;
}

/* 多模块位掩码优先级状态灯仲裁等级（Ok < Busy < Warning < Error）。 */
enum class Ws2812StatusLevel : uint8_t {
    Ok = 0u,
    Busy = 1u,
    Warning = 2u,
    Error = 3u
};

struct Ws2812Config {
    bsp_spi_bus_t spi_bus{BSP_SPI_1};
    bsp_spi_xfer_mode_t spi_mode{BSP_SPI_MODE_DMA};
    uint16_t led_count{1u};
    uint8_t *tx_buf{nullptr};
    std::size_t tx_buf_size{0u};
};

class Ws2812 {
public:
    Ws2812() noexcept = default;

    /* 将单颗灯 RGB 写入 12 字节 SPI 码流（GRB 顺序，'0'->0b1000，'1'->0b1100）。 */
    static void EncodeRgb(uint8_t r, uint8_t g, uint8_t b, uint8_t out12[kWs2812BytesPerLed]) noexcept;

    /* HSV 转 RGB（h_deg=[0,360), s=[0,1], v=[0,1]）。 */
    static void HsvToRgb(float h_deg, float s, float v,
                         uint8_t *r_out, uint8_t *g_out, uint8_t *b_out) noexcept;

    /* 按 ERROR > WARNING > BUSY > OK 仲裁并返回对应推荐 RGB 亮度值。 */
    static Ws2812StatusLevel ArbitrateStatus(uint32_t busy_mask, uint32_t warn_mask,
                                             uint32_t error_mask,
                                             uint8_t *r_out, uint8_t *g_out, uint8_t *b_out) noexcept;

    bsp_status_t Init(const Ws2812Config &cfg) noexcept;
    bsp_status_t SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b) noexcept;
    bsp_status_t Fill(uint8_t r, uint8_t g, uint8_t b) noexcept;
    bsp_status_t Flush() noexcept;

private:
    bsp_spi_dev_t *spi_{nullptr};
    uint16_t led_count_{0u};
    uint8_t *tx_buf_{nullptr};
    uint16_t tx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
