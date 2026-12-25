/**
 * @file oled.hpp
 * @brief SSD1306 128x64 I2C OLED 显示驱动（基于 bsp_i2c，多实例、零 HAL 依赖，仅任务上下文调用）。
 */

#pragma once

#include <cstdint>
#include "bsp_i2c.h"
#include "bsp_status.h"

namespace jf {

/* 默认 7 位 I2C 地址（0x3C 对应 8 位写地址 0x78）与超时（ms）。 */
inline constexpr uint8_t kOledDefaultI2cAddr = 0x3Cu;
inline constexpr uint32_t kOledDefaultTimeoutMs = 50u;

/* 屏幕分辨率与字符网格上限（6x12 字体：row 0..4，col 0..20）。 */
inline constexpr uint8_t kOledWidth = 128u;
inline constexpr uint8_t kOledHeight = 64u;
inline constexpr uint8_t kOledPageCount = 8u;
inline constexpr uint8_t kOledCharWidth = 6u;
inline constexpr uint8_t kOledCharHeight = 12u;
inline constexpr uint8_t kOledMaxCharRow = 4u;
inline constexpr uint8_t kOledMaxCharCol = 20u;

enum class OledPen : uint8_t {
    Clear = 0u,
    Write = 1u,
    Invert = 2u
};

/* dev_addr_7bit=0 使用 0x3C；timeout_ms=0 使用 50 ms；col_offset 用于 SH1106/CH1116（填 2）。 */
struct OledConfig {
    bsp_i2c_bus_t bus{BSP_I2C_1};
    uint8_t dev_addr_7bit{kOledDefaultI2cAddr};
    uint32_t timeout_ms{kOledDefaultTimeoutMs};
    uint8_t col_offset{0u};
};

/* 显存占用 1 KB，建议静态分配；多从机共享总线须外部互斥。 */
class Oled {
public:
    Oled() noexcept = default;

    /* 打开阻塞式 I2C 并下发 SSD1306 页寻址模式初始化序列，清空本地显存。 */
    bsp_status_t Init(const OledConfig &cfg) noexcept;

    bsp_status_t DisplayOn() noexcept;
    bsp_status_t DisplayOff() noexcept;

    /* 批量清屏、全亮或反色本地显存，调用 Refresh 后生效。 */
    void Fill(OledPen pen) noexcept;

    /* 绘制单像素：原点左上角，x 向右 [0..127]，y 向下 [0..63]。 */
    void DrawPoint(int16_t x, int16_t y, OledPen pen) noexcept;

    void DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, OledPen pen) noexcept;
    void DrawRect(int16_t x, int16_t y, uint8_t w, uint8_t h, bool filled, OledPen pen) noexcept;
    void DrawCircle(int16_t cx, int16_t cy, uint8_t radius, bool filled, OledPen pen) noexcept;

    /* 在字符网格 (row, col) 绘制 6x12 可见 ASCII 字符（0x20..0x7E）。 */
    void ShowChar(uint8_t row, uint8_t col, char ch) noexcept;

    /* 从 (row, col) 写入字符串，超出第 20 列自动换行，超出第 4 行截断。 */
    void ShowString(uint8_t row, uint8_t col, const char *str) noexcept;

    /* 在当前行剩余列宽内安全格式化输出，不越界改写其他行。 */
    void Printf(uint8_t row, uint8_t col, const char *fmt, ...) noexcept;

    /* 按页将本地显存（8 页 x 128 字节）突发写入 GDDRAM。 */
    bsp_status_t Refresh() noexcept;

    /* 写入内置 RoboMaster 图标并立即刷屏。 */
    bsp_status_t ShowLogo() noexcept;

private:
    bsp_status_t WriteCmds(const uint8_t *cmds, uint16_t count) noexcept;

    bsp_i2c_dev_t *i2c_{nullptr};
    uint8_t gram_[kOledPageCount][kOledWidth]{};
    uint8_t col_offset_{0u};
    bool initialized_{false};
};

} // namespace jf
