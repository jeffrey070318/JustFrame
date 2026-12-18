/**
 * @file bsp_tim.c
 * @brief DJI_C_F407 定时器周期中断驱动实现（TIM2 / TIM3 / TIM6 / TIM7）。
 */

#include "bsp_tim.h"
#include <stddef.h>
#include "tim.h"

typedef struct
{
    uint8_t timer_id;
    TIM_HandleTypeDef *htim;
    bsp_tim_cb_t cb;
    void *ctx;
} tim_slot_t;

static tim_slot_t s_tim_slots[] = {
    {.timer_id = 2u, .htim = &htim2},
    {.timer_id = 3u, .htim = &htim3},
    {.timer_id = 6u, .htim = &htim6},
    {.timer_id = 7u, .htim = &htim7},
};

#define TIM_SLOT_COUNT (sizeof(s_tim_slots) / sizeof(s_tim_slots[0]))

static tim_slot_t *tim_resolve_slot(uint8_t timer_id)
{
    for (size_t i = 0u; i < TIM_SLOT_COUNT; ++i)
    {
        if (s_tim_slots[i].timer_id == timer_id)
            return &s_tim_slots[i];
    }
    return NULL;
}

static uint32_t tim_apb1_clock_hz(void)
{
    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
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

        const uint32_t max_arr = (slot->htim->Instance == TIM2) ? 0xFFFFFFFFu : 0xFFFFu;
        uint32_t psc_div = 1u;
        if (total_ticks > max_arr)
            psc_div = (total_ticks + max_arr) / (max_arr + 1u);
        if (psc_div > 65536u)
            return BSP_ERR_INVALID_ARG;

        const uint32_t arr_ticks = total_ticks / psc_div;
        if (arr_ticks < 2u)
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
    for (size_t i = 0u; i < TIM_SLOT_COUNT; ++i)
    {
        if (htim == s_tim_slots[i].htim && s_tim_slots[i].cb != NULL)
        {
            s_tim_slots[i].cb(s_tim_slots[i].ctx);
            return;
        }
    }
}
