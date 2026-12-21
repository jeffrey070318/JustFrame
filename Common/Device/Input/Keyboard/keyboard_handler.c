/**
 * @file keyboard_handler.c
 * @brief RoboMaster 键鼠位域事件处理器实现。
 */

#include "keyboard_handler.h"
#include <stddef.h>
#include <string.h>

void kb_handler_init(kb_handler_t *kb, uint32_t long_press_th_ms)
{
    if (kb == NULL)
        return;
    memset(kb, 0, sizeof(*kb));
    kb->long_press_th_ms = (long_press_th_ms > 0u) ? long_press_th_ms : 500u;
}

void kb_handler_update(kb_handler_t *kb, uint16_t key_bits, uint32_t dt_ms)
{
    if (kb == NULL)
        return;

    kb->prev_bits = kb->raw_bits;
    kb->raw_bits = key_bits;
    kb->rising_bits = (uint16_t)(key_bits & (uint16_t)(~kb->prev_bits));
    kb->falling_bits = (uint16_t)((~key_bits) & kb->prev_bits);
    kb->toggle_bits ^= kb->rising_bits;

    uint16_t lp = 0u;
    for (uint8_t i = 0u; i < 16u; ++i)
    {
        const uint16_t bit = (uint16_t)(1u << i);
        if ((key_bits & bit) != 0u)
        {
            if (kb->press_ms[i] < 0xFFFF0000u)
                kb->press_ms[i] += dt_ms;
            if (kb->press_ms[i] >= kb->long_press_th_ms)
                lp |= bit;
        }
        else
        {
            kb->press_ms[i] = 0u;
        }
    }
    kb->long_press_bits = lp;
}

bool kb_is_pressed(const kb_handler_t *kb, uint16_t mask)
{
    return (kb != NULL) && ((kb->raw_bits & mask) == mask);
}

bool kb_is_rising(const kb_handler_t *kb, uint16_t mask)
{
    return (kb != NULL) && ((kb->rising_bits & mask) == mask);
}

bool kb_is_falling(const kb_handler_t *kb, uint16_t mask)
{
    return (kb != NULL) && ((kb->falling_bits & mask) == mask);
}

bool kb_is_long_pressed(const kb_handler_t *kb, uint16_t mask)
{
    return (kb != NULL) && ((kb->long_press_bits & mask) == mask);
}

bool kb_is_toggled(const kb_handler_t *kb, uint16_t mask)
{
    return (kb != NULL) && ((kb->toggle_bits & mask) == mask);
}

bool kb_combo_rising(const kb_handler_t *kb, uint16_t modifier_mask, uint16_t key_bit)
{
    if (kb == NULL)
        return false;
    return ((kb->raw_bits & modifier_mask) == modifier_mask) &&
           ((kb->rising_bits & key_bit) != 0u);
}
