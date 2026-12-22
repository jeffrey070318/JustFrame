/**
 * @file keyboard_handler.h
 * @brief RoboMaster 键鼠位域事件处理器（上升沿/下降沿/长按检测 + Shift/Ctrl 组合键识别）。
 */

#ifndef KEYBOARD_HANDLER_H
#define KEYBOARD_HANDLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 大疆 DBUS / VT13 / 裁判 0x0304 标准 16 位键盘位掩码定义。 */
#define KB_KEY_W     (1u << 0)
#define KB_KEY_S     (1u << 1)
#define KB_KEY_A     (1u << 2)
#define KB_KEY_D     (1u << 3)
#define KB_KEY_SHIFT (1u << 4)
#define KB_KEY_CTRL  (1u << 5)
#define KB_KEY_Q     (1u << 6)
#define KB_KEY_E     (1u << 7)
#define KB_KEY_R     (1u << 8)
#define KB_KEY_F     (1u << 9)
#define KB_KEY_G     (1u << 10)
#define KB_KEY_Z     (1u << 11)
#define KB_KEY_X     (1u << 12)
#define KB_KEY_C     (1u << 13)
#define KB_KEY_V     (1u << 14)
#define KB_KEY_B     (1u << 15)

typedef struct
{
    uint16_t raw_bits;
    uint16_t prev_bits;
    uint16_t rising_bits;
    uint16_t falling_bits;
    uint16_t long_press_bits;
    uint16_t toggle_bits;
    uint32_t press_ms[16];
    uint32_t long_press_th_ms;
} kb_handler_t;

void kb_handler_init(kb_handler_t *kb, uint32_t long_press_th_ms);
void kb_handler_update(kb_handler_t *kb, uint16_t key_bits, uint32_t dt_ms);

bool kb_is_pressed(const kb_handler_t *kb, uint16_t mask);
bool kb_is_rising(const kb_handler_t *kb, uint16_t mask);
bool kb_is_falling(const kb_handler_t *kb, uint16_t mask);
bool kb_is_long_pressed(const kb_handler_t *kb, uint16_t mask);
bool kb_is_toggled(const kb_handler_t *kb, uint16_t mask);

/* 组合键上升沿判定：当 modifier_mask 均处于按下态，且 key_bit 本拍发生上升沿时返回 true。 */
bool kb_combo_rising(const kb_handler_t *kb, uint16_t modifier_mask, uint16_t key_bit);


#ifdef __cplusplus
}
#endif

#endif
