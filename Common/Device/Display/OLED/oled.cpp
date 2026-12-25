/**
 * @file oled.cpp
 * @brief SSD1306 128x64 I2C OLED 显示驱动实现（页优先显存与按页突发刷屏）。
 */

#include "oled.hpp"
#include "oled_font.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace jf {

namespace {

inline constexpr uint8_t kOledCtrlCmd = 0x00u;
inline constexpr uint8_t kOledCtrlData = 0x40u;

} // namespace

bsp_status_t Oled::WriteCmds(const uint8_t *cmds, uint16_t count) noexcept {
    uint8_t buf[32];
    if (count == 0u || count >= sizeof(buf)) {
        return BSP_ERR_INVALID_ARG;
    }

    buf[0] = kOledCtrlCmd;
    std::memcpy(&buf[1], cmds, count);
    return bsp_i2c_transmit(i2c_, buf, static_cast<uint16_t>(count + 1u));
}

bsp_status_t Oled::Init(const OledConfig &cfg) noexcept {
    *this = Oled{};

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg.bus;
    icfg.dev_addr_7bit = (cfg.dev_addr_7bit == 0u) ? kOledDefaultI2cAddr : cfg.dev_addr_7bit;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg.timeout_ms == 0u) ? kOledDefaultTimeoutMs : cfg.timeout_ms;
    icfg.done_cb = nullptr;
    icfg.ctx = nullptr;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    /* SSD1306 128x64 页寻址模式标准初始化序列。 */
    static constexpr uint8_t kInitCmds[] = {
        0xAEu,
        0x20u, 0x02u,
        0xB0u,
        0xC8u,
        0x00u, 0x10u,
        0x40u,
        0x81u, 0xFFu,
        0xA1u,
        0xA6u,
        0xA8u, 0x3Fu,
        0xA4u,
        0xD3u, 0x00u,
        0xD5u, 0xF0u,
        0xD9u, 0x22u,
        0xDAu, 0x12u,
        0xDBu, 0x20u,
        0x8Du, 0x14u,
        0xAFu,
    };

    const bsp_status_t st = WriteCmds(kInitCmds, static_cast<uint16_t>(sizeof(kInitCmds)));
    if (st != BSP_OK) {
        return st;
    }

    col_offset_ = cfg.col_offset;
    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Oled::DisplayOn() noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }
    static constexpr uint8_t kOnCmds[] = {0x8Du, 0x14u, 0xAFu};
    return WriteCmds(kOnCmds, static_cast<uint16_t>(sizeof(kOnCmds)));
}

bsp_status_t Oled::DisplayOff() noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }
    static constexpr uint8_t kOffCmds[] = {0x8Du, 0x10u, 0xAEu};
    return WriteCmds(kOffCmds, static_cast<uint16_t>(sizeof(kOffCmds)));
}

void Oled::Fill(OledPen pen) noexcept {
    if (pen == OledPen::Clear) {
        std::memset(gram_, 0x00, sizeof(gram_));
        return;
    }
    if (pen == OledPen::Write) {
        std::memset(gram_, 0xFF, sizeof(gram_));
        return;
    }
    for (uint8_t page = 0u; page < kOledPageCount; ++page) {
        for (uint8_t col = 0u; col < kOledWidth; ++col) {
            gram_[page][col] ^= 0xFFu;
        }
    }
}

void Oled::DrawPoint(int16_t x, int16_t y, OledPen pen) noexcept {
    if (x < 0 || x >= static_cast<int16_t>(kOledWidth) ||
        y < 0 || y >= static_cast<int16_t>(kOledHeight)) {
        return;
    }

    const uint8_t page = static_cast<uint8_t>(y >> 3);
    const uint8_t mask = static_cast<uint8_t>(1u << (y & 7));
    switch (pen) {
    case OledPen::Write:
        gram_[page][x] |= mask;
        break;
    case OledPen::Invert:
        gram_[page][x] ^= mask;
        break;
    case OledPen::Clear:
    default:
        gram_[page][x] &= static_cast<uint8_t>(~mask);
        break;
    }
}

void Oled::DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, OledPen pen) noexcept {
    int16_t x = static_cast<int16_t>(x1);
    int16_t y = static_cast<int16_t>(y1);
    const int16_t dx = (x2 >= x1) ? static_cast<int16_t>(x2 - x1) : static_cast<int16_t>(x1 - x2);
    const int16_t dy = (y2 >= y1) ? static_cast<int16_t>(y2 - y1) : static_cast<int16_t>(y1 - y2);
    const int16_t sx = (x1 < x2) ? 1 : -1;
    const int16_t sy = (y1 < y2) ? 1 : -1;
    int16_t err = static_cast<int16_t>(dx - dy);

    for (;;) {
        DrawPoint(x, y, pen);
        if (x == static_cast<int16_t>(x2) && y == static_cast<int16_t>(y2)) {
            return;
        }
        const int16_t e2 = static_cast<int16_t>(err * 2);
        if (e2 > -dy) {
            err = static_cast<int16_t>(err - dy);
            x = static_cast<int16_t>(x + sx);
        }
        if (e2 < dx) {
            err = static_cast<int16_t>(err + dx);
            y = static_cast<int16_t>(y + sy);
        }
    }
}

void Oled::DrawRect(int16_t x, int16_t y, uint8_t w, uint8_t h, bool filled, OledPen pen) noexcept {
    if (w == 0u || h == 0u) {
        return;
    }

    if (filled) {
        for (int16_t yy = y; yy < static_cast<int16_t>(y + h); ++yy) {
            for (int16_t xx = x; xx < static_cast<int16_t>(x + w); ++xx) {
                DrawPoint(xx, yy, pen);
            }
        }
        return;
    }

    for (int16_t xx = x; xx < static_cast<int16_t>(x + w); ++xx) {
        DrawPoint(xx, y, pen);
        DrawPoint(xx, static_cast<int16_t>(y + h - 1u), pen);
    }
    for (int16_t yy = y; yy < static_cast<int16_t>(y + h); ++yy) {
        DrawPoint(x, yy, pen);
        DrawPoint(static_cast<int16_t>(x + w - 1u), yy, pen);
    }
}

void Oled::DrawCircle(int16_t cx, int16_t cy, uint8_t radius, bool filled, OledPen pen) noexcept {
    int16_t x = static_cast<int16_t>(radius);
    int16_t y = 0;
    int16_t err = static_cast<int16_t>(1 - x);

    while (x >= y) {
        if (filled) {
            for (int16_t i = static_cast<int16_t>(cx - x); i <= static_cast<int16_t>(cx + x); ++i) {
                DrawPoint(i, static_cast<int16_t>(cy + y), pen);
                DrawPoint(i, static_cast<int16_t>(cy - y), pen);
            }
            for (int16_t i = static_cast<int16_t>(cx - y); i <= static_cast<int16_t>(cx + y); ++i) {
                DrawPoint(i, static_cast<int16_t>(cy + x), pen);
                DrawPoint(i, static_cast<int16_t>(cy - x), pen);
            }
        } else {
            DrawPoint(static_cast<int16_t>(cx + x), static_cast<int16_t>(cy + y), pen);
            DrawPoint(static_cast<int16_t>(cx + y), static_cast<int16_t>(cy + x), pen);
            DrawPoint(static_cast<int16_t>(cx - y), static_cast<int16_t>(cy + x), pen);
            DrawPoint(static_cast<int16_t>(cx - x), static_cast<int16_t>(cy + y), pen);
            DrawPoint(static_cast<int16_t>(cx - x), static_cast<int16_t>(cy - y), pen);
            DrawPoint(static_cast<int16_t>(cx - y), static_cast<int16_t>(cy - x), pen);
            DrawPoint(static_cast<int16_t>(cx + y), static_cast<int16_t>(cy - x), pen);
            DrawPoint(static_cast<int16_t>(cx + x), static_cast<int16_t>(cy - y), pen);
        }

        y = static_cast<int16_t>(y + 1);
        if (err < 0) {
            err = static_cast<int16_t>(err + 2 * y + 1);
        } else {
            x = static_cast<int16_t>(x - 1);
            err = static_cast<int16_t>(err + 2 * (y - x + 1));
        }
    }
}

void Oled::ShowChar(uint8_t row, uint8_t col, char ch) noexcept {
    if (row > kOledMaxCharRow || col > kOledMaxCharCol || ch < ' ' || ch > '~') {
        return;
    }

    uint8_t x = static_cast<uint8_t>(col * kOledCharWidth);
    const uint8_t y0 = static_cast<uint8_t>(row * kOledCharHeight);
    uint8_t y = y0;
    const uint8_t glyph_idx = static_cast<uint8_t>(ch - ' ');

    for (uint8_t t = 0u; t < 12u; ++t) {
        uint8_t bits = kOledAsc2_1206[glyph_idx][t];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            DrawPoint(static_cast<int16_t>(x), static_cast<int16_t>(y),
                      (bits & 0x80u) ? OledPen::Write : OledPen::Clear);
            bits <<= 1;
            y++;
            if (static_cast<uint8_t>(y - y0) == kOledCharHeight) {
                y = y0;
                x++;
                break;
            }
        }
    }
}

void Oled::ShowString(uint8_t row, uint8_t col, const char *str) noexcept {
    if (str == nullptr) {
        return;
    }

    for (uint16_t i = 0u; str[i] != '\0' && row <= kOledMaxCharRow; ++i) {
        ShowChar(row, col, str[i]);
        col++;
        if (col > kOledMaxCharCol) {
            col = 0u;
            row++;
        }
    }
}

void Oled::Printf(uint8_t row, uint8_t col, const char *fmt, ...) noexcept {
    if (fmt == nullptr || row > kOledMaxCharRow || col > kOledMaxCharCol) {
        return;
    }

    char line_buf[kOledMaxCharCol + 2u];
    const std::size_t remain = static_cast<std::size_t>(kOledMaxCharCol + 1u - col);

    va_list ap;
    va_start(ap, fmt);
    (void)std::vsnprintf(line_buf, remain + 1u, fmt, ap);
    va_end(ap);

    ShowString(row, col, line_buf);
}

bsp_status_t Oled::Refresh() noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }

    uint8_t page_buf[1u + kOledWidth];
    page_buf[0] = kOledCtrlData;

    for (uint8_t page = 0u; page < kOledPageCount; ++page) {
        const uint8_t col_lo = static_cast<uint8_t>(col_offset_ & 0x0Fu);
        const uint8_t col_hi = static_cast<uint8_t>(0x10u | ((col_offset_ >> 4) & 0x0Fu));
        const uint8_t pos_cmds[3] = {static_cast<uint8_t>(0xB0u + page), col_hi, col_lo};
        bsp_status_t st = WriteCmds(pos_cmds, static_cast<uint16_t>(sizeof(pos_cmds)));
        if (st != BSP_OK) {
            return st;
        }

        std::memcpy(&page_buf[1], gram_[page], kOledWidth);
        st = bsp_i2c_transmit(i2c_, page_buf, static_cast<uint16_t>(sizeof(page_buf)));
        if (st != BSP_OK) {
            return st;
        }
    }
    return BSP_OK;
}

bsp_status_t Oled::ShowLogo() noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }

    Fill(OledPen::Clear);
    for (uint8_t y = 0u; y < kOledHeight; y = static_cast<uint8_t>(y + 8u)) {
        for (uint8_t x = 0u; x < kOledWidth; ++x) {
            uint8_t bits = kOledLogoBmp[x][y >> 3];
            for (uint8_t i = 0u; i < 8u; ++i) {
                DrawPoint(static_cast<int16_t>(x), static_cast<int16_t>(y + i),
                          (bits & 0x80u) ? OledPen::Write : OledPen::Clear);
                bits <<= 1;
            }
        }
    }
    return Refresh();
}

} // namespace jf
