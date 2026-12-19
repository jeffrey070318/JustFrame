/**
 * @file bsp_tim.c
 * @brief MSPM0G3507 周期定时器中断驱动（1=TIMG0，2=TIMA1，3=TIMG8，4=TIMG12），按需上电并自动计算分频。
 */

#include "bsp_tim.h"
#include <stdbool.h>
#include <stddef.h>
#include "mspm0_board_internal.h"

#define MSPM0_TIM_DEFAULT_FREQ_HZ 1000u

typedef struct
{
    uint8_t timer_id;
    GPTIMER_Regs *regs;
    IRQn_Type irqn;
    bool is_pd1;
    bool is_32bit;
    bool powered;
    bsp_tim_cb_t cb;
    void *ctx;
} tim_slot_t;

static tim_slot_t s_tim_slots[] = {
    {.timer_id = 1u, .regs = TIMG0,  .irqn = TIMG0_INT_IRQn,  .is_pd1 = false, .is_32bit = false},
    {.timer_id = 2u, .regs = TIMA1,  .irqn = TIMA1_INT_IRQn,  .is_pd1 = true,  .is_32bit = false},
    {.timer_id = 3u, .regs = TIMG8,  .irqn = TIMG8_INT_IRQn,  .is_pd1 = false, .is_32bit = false},
    {.timer_id = 4u, .regs = TIMG12, .irqn = TIMG12_INT_IRQn, .is_pd1 = true,  .is_32bit = true},
};

#define MSPM0_TIM_SLOT_COUNT (sizeof(s_tim_slots) / sizeof(s_tim_slots[0]))

static const DL_TIMER_CLOCK_DIVIDE s_div_table[8] = {
    DL_TIMER_CLOCK_DIVIDE_1, DL_TIMER_CLOCK_DIVIDE_2,
    DL_TIMER_CLOCK_DIVIDE_3, DL_TIMER_CLOCK_DIVIDE_4,
    DL_TIMER_CLOCK_DIVIDE_5, DL_TIMER_CLOCK_DIVIDE_6,
    DL_TIMER_CLOCK_DIVIDE_7, DL_TIMER_CLOCK_DIVIDE_8,
};

static tim_slot_t *tim_resolve_slot(uint8_t timer_id)
{
    for (size_t i = 0u; i < MSPM0_TIM_SLOT_COUNT; ++i)
    {
        if (s_tim_slots[i].timer_id == timer_id)
            return &s_tim_slots[i];
    }
    return NULL;
}

static uint32_t tim_bus_clk_hz(const tim_slot_t *slot)
{
    if (slot->is_pd1 || CPUCLK_FREQ < 64000000u)
        return CPUCLK_FREQ;
    return CPUCLK_FREQ / 2u;
}

static bool tim_calc_dividers(uint32_t bus_clk_hz, uint32_t freq_hz, bool is_32bit,
                              DL_TIMER_CLOCK_DIVIDE *div_out, uint8_t *psc_out,
                              uint32_t *period_out)
{
    const uint32_t total_ticks = bus_clk_hz / freq_hz;
    if (total_ticks < 2u)
        return false;

    /* TIMG12 为 32 位定时器，硬件无 8 位 prescaler（固定为 0），仅支持 1~8 级时钟分频。 */
    if (is_32bit)
    {
        *div_out = DL_TIMER_CLOCK_DIVIDE_1;
        *psc_out = 0u;
        *period_out = total_ticks - 1u;
        return true;
    }

    const uint32_t min_div = (total_ticks + 65535u) / 65536u;
    uint32_t best_d = 1u;
    uint32_t best_psc_div = 1u;
    uint32_t best_prod = 0xFFFFFFFFu;
    for (uint32_t d = 1u; d <= 8u; ++d)
    {
        uint32_t psc_div = (min_div + d - 1u) / d;
        if (psc_div == 0u)
            psc_div = 1u;
        if (psc_div > 256u)
            continue;
        const uint32_t prod = d * psc_div;
        if (prod < best_prod)
        {
            best_prod = prod;
            best_d = d;
            best_psc_div = psc_div;
        }
    }
    if (best_prod == 0xFFFFFFFFu)
        return false;

    const uint32_t period_ticks = total_ticks / best_prod;
    if (period_ticks < 2u || period_ticks > 65536u)
        return false;

    *div_out = s_div_table[best_d - 1u];
    *psc_out = (uint8_t)(best_psc_div - 1u);
    *period_out = period_ticks - 1u;
    return true;
}

bsp_status_t bsp_tim_start_it(uint8_t timer_id, uint32_t freq_hz, bsp_tim_cb_t cb, void *ctx)
{
    tim_slot_t *slot = tim_resolve_slot(timer_id);
    if (slot == NULL || cb == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t target_hz = (freq_hz > 0u) ? freq_hz : MSPM0_TIM_DEFAULT_FREQ_HZ;
    DL_TIMER_CLOCK_DIVIDE div_ratio = DL_TIMER_CLOCK_DIVIDE_1;
    uint8_t prescale = 0u;
    uint32_t period = 0u;
    if (!tim_calc_dividers(tim_bus_clk_hz(slot), target_hz, slot->is_32bit,
                           &div_ratio, &prescale, &period))
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (!slot->powered)
    {
        DL_Timer_reset(slot->regs);
        DL_Timer_enablePower(slot->regs);
        delay_cycles(POWER_STARTUP_DELAY);
        slot->powered = true;
    }

    DL_Timer_stopCounter(slot->regs);
    DL_Timer_disableInterrupt(slot->regs, DL_TIMER_INTERRUPT_ZERO_EVENT);

    const DL_Timer_ClockConfig clk_cfg = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = div_ratio,
        .prescale = prescale,
    };
    const DL_Timer_TimerConfig tim_cfg = {
        .timerMode = DL_TIMER_TIMER_MODE_PERIODIC,
        .period = period,
        .startTimer = DL_TIMER_STOP,
        .genIntermInt = DL_TIMER_INTERM_INT_DISABLED,
        .counterVal = 0u,
    };

    DL_Timer_setClockConfig(slot->regs, &clk_cfg);
    DL_Timer_initTimerMode(slot->regs, &tim_cfg);
    DL_Timer_enableClock(slot->regs);
    DL_Timer_clearInterruptStatus(slot->regs, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_Timer_enableInterrupt(slot->regs, DL_TIMER_INTERRUPT_ZERO_EVENT);

    slot->cb = cb;
    slot->ctx = ctx;

    NVIC_ClearPendingIRQ(slot->irqn);
    NVIC_SetPriority(slot->irqn, 2u);
    NVIC_EnableIRQ(slot->irqn);
    DL_Timer_startCounter(slot->regs);

    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_tim_stop_it(uint8_t timer_id)
{
    tim_slot_t *slot = tim_resolve_slot(timer_id);
    if (slot == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (slot->powered)
    {
        DL_Timer_stopCounter(slot->regs);
        DL_Timer_disableInterrupt(slot->regs, DL_TIMER_INTERRUPT_ZERO_EVENT);
        DL_Timer_clearInterruptStatus(slot->regs, DL_TIMER_INTERRUPT_ZERO_EVENT);
    }
    NVIC_DisableIRQ(slot->irqn);
    slot->cb = NULL;
    slot->ctx = NULL;
    __set_PRIMASK(primask);
    return BSP_OK;
}

void jf_mspm0_tim_isr(uint8_t timer_id)
{
    tim_slot_t *slot = tim_resolve_slot(timer_id);
    if (slot == NULL || !slot->powered)
        return;

    for (;;)
    {
        const DL_TIMER_IIDX pending = DL_Timer_getPendingInterrupt(slot->regs);
        if (pending == DL_TIMER_IIDX_ZERO)
        {
            if (slot->cb != NULL)
                slot->cb(slot->ctx);
            continue;
        }
        return;
    }
}
