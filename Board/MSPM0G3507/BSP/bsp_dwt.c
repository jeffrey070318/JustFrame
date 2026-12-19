/**
 * @file bsp_dwt.c
 * @brief MSPM0G3507 Cortex-M0+ 高精度时间轴实现（无硬件 DWT，以 SysTick 1 ms + 无锁双读合成 64 位微秒计时）。
 */

#include "bsp_dwt.h"
#include <stddef.h>
#include "mspm0_board_internal.h"

static volatile uint32_t s_time_ms;
static uint32_t s_ticks_per_us = 80u;
static uint32_t s_ticks_per_ms = 80000u;

void jf_mspm0_systick_isr(void)
{
    s_time_ms++;
}

void bsp_dwt_init(uint32_t cpu_freq_mhz)
{
    const uint32_t freq_mhz = (cpu_freq_mhz > 0u) ? cpu_freq_mhz : (CPUCLK_FREQ / 1000000u);
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    s_time_ms = 0u;
    s_ticks_per_us = (freq_mhz > 0u) ? freq_mhz : 1u;
    s_ticks_per_ms = s_ticks_per_us * 1000u;

    SysTick->CTRL = 0u;
    SysTick->LOAD = s_ticks_per_ms - 1u;
    SysTick->VAL = 0u;
    NVIC_SetPriority(SysTick_IRQn, 0u);
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;

    __set_PRIMASK(primask);
}

uint64_t bsp_dwt_now_us(void)
{
    /* 无锁双读：利用 tick 差值 0/1 捕获 SysTick 递减重载边界，不关全局中断。 */
    const uint32_t reload = s_ticks_per_ms - 1u;
    for (;;)
    {
        const uint32_t tick_old = s_time_ms;
        const uint32_t val_old = SysTick->VAL;
        const uint32_t tick_new = s_time_ms;
        const uint32_t val_new = SysTick->VAL;
        const uint32_t diff = tick_new - tick_old;

        if (diff == 0u)
        {
            if (val_new <= val_old)
            {
                return ((uint64_t)tick_new * 1000ULL) +
                       (uint64_t)((reload - val_old) / s_ticks_per_us);
            }
            continue;
        }
        if (diff == 1u)
        {
            return ((uint64_t)tick_new * 1000ULL) +
                   (uint64_t)((reload - val_new) / s_ticks_per_us);
        }
    }
}

double bsp_dwt_now_ms(void)
{
    return (double)bsp_dwt_now_us() * 1e-3;
}

double bsp_dwt_now_s(void)
{
    return (double)bsp_dwt_now_us() * 1e-6;
}

float bsp_dwt_delta_s(uint32_t *cnt_last)
{
    if (cnt_last == NULL)
        return 0.0f;

    const uint32_t now_us = (uint32_t)bsp_dwt_now_us();
    const float dt = (float)(uint32_t)(now_us - *cnt_last) * 1.0e-6f;
    *cnt_last = now_us;
    return dt;
}

double bsp_dwt_delta_s64(uint32_t *cnt_last)
{
    if (cnt_last == NULL)
        return 0.0;

    const uint32_t now_us = (uint32_t)bsp_dwt_now_us();
    const double dt = (double)(uint32_t)(now_us - *cnt_last) * 1.0e-6;
    *cnt_last = now_us;
    return dt;
}

void bsp_dwt_delay_us(uint32_t us)
{
    if (us == 0u)
        return;

    const uint64_t start_us = bsp_dwt_now_us();
    while ((uint64_t)(bsp_dwt_now_us() - start_us) < (uint64_t)us)
    {
    }
}

void bsp_dwt_timeout_start(bsp_dwt_timeout_t *timeout, float duration_ms)
{
    if (timeout == NULL)
        return;

    timeout->start_us = bsp_dwt_now_us();
    timeout->duration_us = (duration_ms > 0.0f) ? (uint64_t)((double)duration_ms * 1000.0) : 0u;
}

bool bsp_dwt_timeout_expired(const bsp_dwt_timeout_t *timeout)
{
    if (timeout == NULL)
        return true;

    return (uint64_t)(bsp_dwt_now_us() - timeout->start_us) >= timeout->duration_us;
}

void bsp_dwt_profile_begin(bsp_dwt_profiler_t *profiler)
{
    if (profiler == NULL)
        return;
    profiler->start_tick = (uint32_t)bsp_dwt_now_us();
}

void bsp_dwt_profile_end(bsp_dwt_profiler_t *profiler)
{
    if (profiler == NULL)
        return;

    const uint32_t elapsed_us = (uint32_t)((uint32_t)bsp_dwt_now_us() - profiler->start_tick);
    profiler->last_us = (float)elapsed_us;
    if (profiler->last_us > profiler->max_us)
        profiler->max_us = profiler->last_us;
}
