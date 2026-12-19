/**
 * @file bsp_gpio.c
 * @brief MSPM0G3507 通用 GPIO 与 GROUP1 EXTI 实现，支持 PA0~PA31 与 PB0~PB31 统一编码。
 */

#include "bsp_gpio.h"
#include <stddef.h>
#include "mspm0_board_internal.h"

#define MSPM0_GPIO_PORT_COUNT 2u
#define MSPM0_GPIO_PIN_COUNT  32u

typedef struct
{
    bsp_gpio_pin_t pin;
    bsp_gpio_exti_cb_t cb;
    void *ctx;
} gpio_exti_slot_t;

static GPIO_Regs *const s_ports[MSPM0_GPIO_PORT_COUNT] = {
    [BSP_GPIO_PORT_A] = GPIOA,
    [BSP_GPIO_PORT_B] = GPIOB,
};

/* MSPM0 的 GPIOA 与 GPIOB 各自提供独立 32 路 DIO 中断索引，按端口分槽避免同号引脚冲突。 */
static gpio_exti_slot_t s_exti_slots[MSPM0_GPIO_PORT_COUNT][MSPM0_GPIO_PIN_COUNT];

static bool gpio_decode_pin(bsp_gpio_pin_t pin, GPIO_Regs **port_out, uint32_t *mask_out,
                            uint8_t *port_idx_out, uint8_t *num_out)
{
    if (pin == BSP_GPIO_PIN_NONE)
        return false;

    const uint8_t port_idx = (uint8_t)BSP_PIN_PORT(pin);
    const uint8_t num = BSP_PIN_NUM(pin);
    if (port_idx >= MSPM0_GPIO_PORT_COUNT || num >= MSPM0_GPIO_PIN_COUNT)
        return false;

    *port_out = s_ports[port_idx];
    *mask_out = 1UL << num;
    if (port_idx_out != NULL)
        *port_idx_out = port_idx;
    if (num_out != NULL)
        *num_out = num;
    return true;
}

bsp_status_t bsp_gpio_write(bsp_gpio_pin_t pin, bool high)
{
    GPIO_Regs *port = NULL;
    uint32_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL, NULL))
        return BSP_ERR_INVALID_ARG;

    if (high)
        DL_GPIO_setPins(port, mask);
    if (!high)
        DL_GPIO_clearPins(port, mask);
    return BSP_OK;
}

bsp_status_t bsp_gpio_toggle(bsp_gpio_pin_t pin)
{
    GPIO_Regs *port = NULL;
    uint32_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL, NULL))
        return BSP_ERR_INVALID_ARG;

    DL_GPIO_togglePins(port, mask);
    return BSP_OK;
}

bool bsp_gpio_read(bsp_gpio_pin_t pin)
{
    GPIO_Regs *port = NULL;
    uint32_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL, NULL))
        return false;

    return DL_GPIO_readPins(port, mask) != 0u;
}

bsp_status_t bsp_gpio_register_exti(bsp_gpio_pin_t pin, bsp_gpio_exti_cb_t cb, void *ctx)
{
    GPIO_Regs *port = NULL;
    uint32_t mask = 0u;
    uint8_t port_idx = 0u;
    uint8_t num = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, &port_idx, &num))
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_exti_slots[port_idx][num].pin = pin;
    s_exti_slots[port_idx][num].cb = cb;
    s_exti_slots[port_idx][num].ctx = ctx;
    __set_PRIMASK(primask);
    return BSP_OK;
}

void jf_mspm0_gpio_port_isr(GPIO_Regs *port)
{
    const uint8_t port_idx = (port == GPIOA) ? BSP_GPIO_PORT_A :
                             (port == GPIOB) ? BSP_GPIO_PORT_B : MSPM0_GPIO_PORT_COUNT;
    if (port_idx >= MSPM0_GPIO_PORT_COUNT)
        return;

    for (;;)
    {
        const uint32_t pending = (uint32_t)DL_GPIO_getPendingInterrupt(port);
        if (pending < (uint32_t)DL_GPIO_IIDX_DIO0 || pending > (uint32_t)DL_GPIO_IIDX_DIO31)
            return;

        const uint8_t num = (uint8_t)(pending - (uint32_t)DL_GPIO_IIDX_DIO0);
        const gpio_exti_slot_t *slot = &s_exti_slots[port_idx][num];
        if (slot->cb != NULL)
            slot->cb(slot->pin, slot->ctx);
    }
}
