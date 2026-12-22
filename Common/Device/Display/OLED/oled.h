/**
 * @file oled.h
 * @brief SSD1306 128x64 I2C OLED 显示驱动（基于 bsp_i2c，多实例、零 HAL 依赖，仅任务上下文调用）。
 */

#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* OLED 默认 7 位 I2C 地址（0x3C 对应 8 位写地址 0x78）与超时（ms） */
#define OLED_DEFAULT_I2C_ADDR   0x3Cu
#define OLED_DEFAULT_TIMEOUT_MS 50u

/* 屏幕分辨率与字符网格上限（6x12 字体：row 0..4，col 0..20） */
#define OLED_WIDTH              128u
#define OLED_HEIGHT             64u
#define OLED_PAGE_COUNT         8u
#define OLED_CHAR_WIDTH         6u
#define OLED_CHAR_HEIGHT        12u
#define OLED_MAX_CHAR_ROW       4u
#define OLED_MAX_CHAR_COL       20u

typedef enum
{
    OLED_PEN_CLEAR = 0,
    OLED_PEN_WRITE = 1,
    OLED_PEN_INVERT = 2
} oled_pen_t;

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit; /* 0 表示默认 0x3C */
    uint32_t timeout_ms;   /* 0 表示默认 OLED_DEFAULT_TIMEOUT_MS */
    uint8_t col_offset;    /* 列偏移像素数（SSD1306 填 0，CH1116/SH1106 1.3 寸填 2） */
} oled_cfg_t;

/* 显存占用 1 KB，建议由调用方以静态存储分配；多从机共享总线须在外部互斥。 */
typedef struct
{
    bsp_i2c_dev_t *i2c;
    uint8_t gram[OLED_PAGE_COUNT][OLED_WIDTH];
    uint8_t col_offset;
    bool initialized;
} oled_t;

/* 打开阻塞式 I2C 并下发 SSD1306 页寻址模式初始化序列，同时清空本地显存。 */
bsp_status_t oled_init(oled_t *dev, const oled_cfg_t *cfg);

bsp_status_t oled_display_on(oled_t *dev);
bsp_status_t oled_display_off(oled_t *dev);

/* 批量清屏、全亮或反色本地显存，调用 oled_refresh 后生效。 */
void oled_fill(oled_t *dev, oled_pen_t pen);

/* 绘制单像素：原点在左上角，x 向右 [0..127]，y 向下 [0..63]。 */
void oled_draw_point(oled_t *dev, int16_t x, int16_t y, oled_pen_t pen);

/* 使用整数 Bresenham 算法绘制从 (x1, y1) 到 (x2, y2) 的线段。 */
void oled_draw_line(oled_t *dev, uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, oled_pen_t pen);

/* 绘制矩形与圆形（filled=true 时实心填充）。 */
void oled_draw_rect(oled_t *dev, int16_t x, int16_t y, uint8_t w, uint8_t h, bool filled, oled_pen_t pen);
void oled_draw_circle(oled_t *dev, int16_t cx, int16_t cy, uint8_t radius, bool filled, oled_pen_t pen);

/* 在字符网格 (row, col) 绘制 6x12 可见 ASCII 字符（0x20..0x7E）。 */
void oled_show_char(oled_t *dev, uint8_t row, uint8_t col, char ch);

/* 从 (row, col) 写入字符串，超出第 20 列自动换行，超出第 4 行截断。 */
void oled_show_string(oled_t *dev, uint8_t row, uint8_t col, const char *str);

/* 在当前行剩余列宽内安全格式化输出字符串，不会越界改写其他行。 */
void oled_printf(oled_t *dev, uint8_t row, uint8_t col, const char *fmt, ...);

/* 按页将本地显存（8 页 x 128 字节）突发写入 GDDRAM。 */
bsp_status_t oled_refresh(oled_t *dev);

/* 写入内置 RoboMaster 图标并立即刷屏。 */
bsp_status_t oled_show_logo(oled_t *dev);


#ifdef __cplusplus
}
#endif

#endif
