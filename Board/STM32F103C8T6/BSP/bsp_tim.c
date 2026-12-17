/**
 * @file bsp_tim.c
 * @brief STM32F103 定时器周期中断驱动实现，支持运行期重设频率与注册带上下文回调。
 */

#include "bsp_tim.h"
#include <stddef.h>
#include "tim.h"

typedef struct
{
    TIM_HandleTypeDef *htim;
    bsp_tim_cb_t cb;
    void *ctx;
} tim_slot_t;

static tim_slot_t s_tim2_slot = {.htim = &htim2};

static tim_slot_t *tim_resolve_slot(uint8_t timer_id)
{
    switch (timer_id)
    {
    case 2u: return &s_tim2_slot;
    default: return NULL;
    }
}

static uint32_t tim_apb1_clock_hz(void)
{
    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    /* STM32F1 参考手册 RM0008：APB1 分频不为 1 时，挂在 APB1 的定时器时钟为 2 * PCLK1。 */
    return ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) ? (pclk1 * 2u) : pclk1;
}

bsp_status_t bsp_tim_start_it(uint8_t timer_id, uint32_t freq_hz, bsp_tim_cb_t cb, void *ctx)
{
    tim_slot_t *slot = tim_resolve_slot(timer_id);
    if (slot == NULL || slot->htim == NULL || cb == NULL)
        return BSP_ERR_INVALID_ARG;

    (void)HAL_TIM_Base_Stop_IT(slot->htim);

    if (freq_hz > 0u)
    {
        const uint32_t tclk = tim_apb1_clock_hz();
        const uint32_t total_ticks = tclk / freq_hz;
        if (total_ticks < 2u)
            return BSP_ERR_INVALID_ARG;

        uint32_t psc_div = (total_ticks + 65535u) / 65536u;
        if (psc_div == 0u)
            psc_div = 1u;
        if (psc_div > 65536u)
            return BSP_ERR_INVALID_ARG;

        const uint32_t arr_ticks = total_ticks / psc_div;
        if (arr_ticks < 2u || arr_ticks > 65536u)
            return BSP_ERR_INVALID_ARG;

        __HAL_TIM_SET_PRESCALER(slot->htim, psc_div - 1u);
        __HAL_TIM_SET_AUTORELOAD(slot->htim, arr_ticks - 1u);
        slot->htim->Instance->EGR = TIM_EGR_UG;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    slot->cb = cb;
    slot->ctx = ctx;
    __set_PRIMASK(primask);

    __HAL_TIM_SET_COUNTER(slot->htim, 0u);
    __HAL_TIM_CLEAR_FLAG(slot->htim, TIM_FLAG_UPDATE);
    return HAL_TIM_Base_Start_IT(slot->htim) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_tim_stop_it(uint8_t timer_id)
{
    tim_slot_t *slot = tim_resolve_slot(timer_id);
    if (slot == NULL || slot->htim == NULL)
        return BSP_ERR_INVALID_ARG;

    const HAL_StatusTypeDef ret = HAL_TIM_Base_Stop_IT(slot->htim);
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    slot->cb = NULL;
    slot->ctx = NULL;
    __set_PRIMASK(primask);
    return ret == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

void jf_board_tim_elapsed_cb(TIM_HandleTypeDef *htim)
{
    if (htim == s_tim2_slot.htim && s_tim2_slot.cb != NULL)
        s_tim2_slot.cb(s_tim2_slot.ctx);
}
