/**
 * @file ws2812.cpp
 * @brief WS2812 SPI 码流编码与发送实现。
 */

#include "ws2812.hpp"
#include <cstring>

namespace jf {

namespace {

void EncodeByte(uint8_t val, uint8_t out4[4]) noexcept {
    /* 每字节 8 位拆为 4 个 SPI 字节，高位在前：bit=1 -> 0xC (1100b)，bit=0 -> 0x8 (1000b)。 */
    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint8_t hi = (val & static_cast<uint8_t>(1u << (7u - 2u * i))) != 0u ? 0xCu : 0x8u;
        const uint8_t lo = (val & static_cast<uint8_t>(1u << (6u - 2u * i))) != 0u ? 0xCu : 0x8u;
        out4[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
}

} // namespace

void Ws2812::EncodeRgb(uint8_t r, uint8_t g, uint8_t b, uint8_t out12[kWs2812BytesPerLed]) noexcept {
    if (out12 == nullptr) {
        return;
    }
    EncodeByte(g, out12);
    EncodeByte(r, out12 + 4u);
    EncodeByte(b, out12 + 8u);
}

bsp_status_t Ws2812::Init(const Ws2812Config &cfg) noexcept {
    if (cfg.led_count == 0u || cfg.tx_buf == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }

    const std::size_t need = Ws2812BufSize(cfg.led_count);
    if (cfg.tx_buf_size < need || need > 0xFFFFu) {
        return BSP_ERR_INVALID_ARG;
    }

    *this = Ws2812{};
    std::memset(cfg.tx_buf, 0, need);

    bsp_spi_cfg_t scfg{};
    scfg.bus = cfg.spi_bus;
    scfg.cs_pin = BSP_GPIO_PIN_NONE;
    scfg.cs_active_low = true;
    scfg.mode = cfg.spi_mode;
    scfg.timeout_ms = 10u;
    scfg.done_cb = nullptr;
    scfg.ctx = nullptr;

    spi_ = bsp_spi_open(&scfg);
    if (spi_ == nullptr) {
        return BSP_ERR_IO;
    }

    led_count_ = cfg.led_count;
    tx_buf_ = cfg.tx_buf;
    tx_len_ = static_cast<uint16_t>(need);
    initialized_ = true;
    (void)Fill(0u, 0u, 0u);
    return BSP_OK;
}

bsp_status_t Ws2812::SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b) noexcept {
    if (!initialized_ || index >= led_count_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t *slot = tx_buf_ + kWs2812ResetBytes +
                    static_cast<std::size_t>(index) * kWs2812BytesPerLed;
    EncodeRgb(r, g, b, slot);
    return BSP_OK;
}

bsp_status_t Ws2812::Fill(uint8_t r, uint8_t g, uint8_t b) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    for (uint16_t i = 0u; i < led_count_; ++i) {
        (void)SetPixel(i, r, g, b);
    }
    return BSP_OK;
}

bsp_status_t Ws2812::Flush() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_spi_transmit(spi_, tx_buf_, tx_len_);
}

void Ws2812::HsvToRgb(float h_deg, float s, float v,
                      uint8_t *r_out, uint8_t *g_out, uint8_t *b_out) noexcept {
    if (r_out == nullptr || g_out == nullptr || b_out == nullptr) {
        return;
    }

    while (h_deg < 0.0f) {
        h_deg += 360.0f;
    }
    while (h_deg >= 360.0f) {
        h_deg -= 360.0f;
    }
    if (s < 0.0f) {
        s = 0.0f;
    }
    if (s > 1.0f) {
        s = 1.0f;
    }
    if (v < 0.0f) {
        v = 0.0f;
    }
    if (v > 1.0f) {
        v = 1.0f;
    }

    const float c = v * s;
    const float h_sec = h_deg / 60.0f;
    const int sec = static_cast<int>(h_sec);
    const float f = h_sec - static_cast<float>(sec);
    const float p = v - c;
    const float q = v - c * f;
    const float t = v - c * (1.0f - f);

    float rf = v;
    float gf = p;
    float bf = q;
    switch (sec) {
    case 0: rf = v; gf = t; bf = p; break;
    case 1: rf = q; gf = v; bf = p; break;
    case 2: rf = p; gf = v; bf = t; break;
    case 3: rf = p; gf = q; bf = v; break;
    case 4: rf = t; gf = p; bf = v; break;
    default: break;
    }

    *r_out = static_cast<uint8_t>(rf * 255.0f + 0.5f);
    *g_out = static_cast<uint8_t>(gf * 255.0f + 0.5f);
    *b_out = static_cast<uint8_t>(bf * 255.0f + 0.5f);
}

Ws2812StatusLevel Ws2812::ArbitrateStatus(uint32_t busy_mask, uint32_t warn_mask,
                                          uint32_t error_mask,
                                          uint8_t *r_out, uint8_t *g_out, uint8_t *b_out) noexcept {
    Ws2812StatusLevel lv = Ws2812StatusLevel::Ok;
    uint8_t r = 0u;
    uint8_t g = 40u;
    uint8_t b = 0u;

    if (error_mask != 0u) {
        lv = Ws2812StatusLevel::Error;
        r = 60u;
        g = 0u;
        b = 0u;
    } else if (warn_mask != 0u) {
        lv = Ws2812StatusLevel::Warning;
        r = 50u;
        g = 35u;
        b = 0u;
    } else if (busy_mask != 0u) {
        lv = Ws2812StatusLevel::Busy;
        r = 0u;
        g = 25u;
        b = 50u;
    }

    if (r_out != nullptr) {
        *r_out = r;
    }
    if (g_out != nullptr) {
        *g_out = g;
    }
    if (b_out != nullptr) {
        *b_out = b;
    }
    return lv;
}

} // namespace jf
