/**
 * @file bsp_dwt.c
 * @brief STM32H723 Cortex-M7 DWT 高精度计时实现，短临界区内维护 64 位无回绕周期计数。
 */

#include "bsp_dwt.h"
#include <stddef.h>
#include "main.h"

static uint32_t s_cpu_freq_hz;
static uint32_t s_cpu_freq_ms;
static uint32_t s_cpu_freq_us;
static uint32_t s_cyccnt_round;
static uint32_t s_cyccnt_last;

/* 短临界区内检测 32 位 CYCCNT 回绕，避免多任务与中断并发导致高位重复递增。 */
static uint64_t dwt_read_cycles64(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now = DWT->CYCCNT;
    if (now < s_cyccnt_last)
        s_cyccnt_round++;
    s_cyccnt_last = now;
    const uint64_t cycles = (((uint64_t)s_cyccnt_round) << 32) | (uint64_t)now;

    __set_PRIMASK(primask);
    return cycles;
}

void bsp_dwt_init(uint32_t cpu_freq_mhz)
{
    if (cpu_freq_mhz == 0u)
        return;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(__CORTEX_M) && (__CORTEX_M == 7U)
    /* 按 Cortex-M7 TRM 要求写解锁口令，避免部分硅片修订版下 CYCCNT 写操作被忽略。 */
    DWT->LAR = 0xC5ACCE55u;
#endif
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_cpu_freq_hz = cpu_freq_mhz * 1000000u;
    s_cpu_freq_ms = s_cpu_freq_hz / 1000u;
    s_cpu_freq_us = cpu_freq_mhz;
    s_cyccnt_round = 0u;
    s_cyccnt_last = 0u;
}

float bsp_dwt_delta_s(uint32_t *cnt_last)
{
    if (cnt_last == NULL || s_cpu_freq_hz == 0u)
        return 0.0f;

    const uint32_t now = DWT->CYCCNT;
    const float dt = (float)(uint32_t)(now - *cnt_last) / (float)s_cpu_freq_hz;
    *cnt_last = now;
    (void)dwt_read_cycles64();
    return dt;
}

double bsp_dwt_delta_s64(uint32_t *cnt_last)
{
    if (cnt_last == NULL || s_cpu_freq_hz == 0u)
        return 0.0;

    const uint32_t now = DWT->CYCCNT;
    const double dt = (double)(uint32_t)(now - *cnt_last) / (double)s_cpu_freq_hz;
    *cnt_last = now;
    (void)dwt_read_cycles64();
    return dt;
}

uint64_t bsp_dwt_now_us(void)
{
    if (s_cpu_freq_us == 0u)
        return 0u;
    return dwt_read_cycles64() / (uint64_t)s_cpu_freq_us;
}

double bsp_dwt_now_ms(void)
{
    if (s_cpu_freq_ms == 0u)
        return 0.0;
    return (double)dwt_read_cycles64() / (double)s_cpu_freq_ms;
}

double bsp_dwt_now_s(void)
{
    if (s_cpu_freq_hz == 0u)
        return 0.0;
    return (double)dwt_read_cycles64() / (double)s_cpu_freq_hz;
}

void bsp_dwt_delay_us(uint32_t us)
{
    if (s_cpu_freq_us == 0u || us == 0u)
        return;

    /* 分段用纯 32 位 CYCCNT 差值忙等，零关中断引入且不受 480MHz 8.95s 回绕上限限制。 */
    uint32_t remain = us;
    while (remain > 0u)
    {
        const uint32_t chunk_us = (remain > 1000000u) ? 1000000u : remain;
        const uint32_t target_cycles = chunk_us * s_cpu_freq_us;
        const uint32_t start = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - start) < target_cycles)
        {
        }
        remain -= chunk_us;
        (void)dwt_read_cycles64();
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
    profiler->start_tick = DWT->CYCCNT;
}

void bsp_dwt_profile_end(bsp_dwt_profiler_t *profiler)
{
    if (profiler == NULL || s_cpu_freq_us == 0u)
        return;

    const uint32_t elapsed = (uint32_t)(DWT->CYCCNT - profiler->start_tick);
    profiler->last_us = (float)elapsed / (float)s_cpu_freq_us;
    if (profiler->last_us > profiler->max_us)
        profiler->max_us = profiler->last_us;
}
