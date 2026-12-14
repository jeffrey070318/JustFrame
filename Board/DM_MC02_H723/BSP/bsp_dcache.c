/**
 * @file bsp_dcache.c
 * @brief STM32H723 Cortex-M7 D-Cache 一致性实现，按 32 字节缓存行对齐操作。
 */

#include "bsp_dcache.h"
#include <stdint.h>
#include "main.h"

#define BSP_DCACHE_LINE_BYTES 32u

void bsp_dcache_clean(const void *addr, size_t size)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (addr != NULL && size > 0u && (SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
        const uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        const uintptr_t end = ((uintptr_t)addr + size + (BSP_DCACHE_LINE_BYTES - 1u)) &
                              ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
    }
#else
    (void)addr;
    (void)size;
#endif
}

void bsp_dcache_invalidate(void *addr, size_t size)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (addr != NULL && size > 0u && (SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
        const uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        const uintptr_t end = ((uintptr_t)addr + size + (BSP_DCACHE_LINE_BYTES - 1u)) &
                              ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        SCB_InvalidateDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
    }
#else
    (void)addr;
    (void)size;
#endif
}

void bsp_dcache_clean_invalidate(void *addr, size_t size)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (addr != NULL && size > 0u && (SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
        const uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        const uintptr_t end = ((uintptr_t)addr + size + (BSP_DCACHE_LINE_BYTES - 1u)) &
                              ~(uintptr_t)(BSP_DCACHE_LINE_BYTES - 1u);
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
    }
#else
    (void)addr;
    (void)size;
#endif
}
