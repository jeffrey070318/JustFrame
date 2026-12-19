/**
 * @file bsp_dcache.c
 * @brief Cortex-M0+ 无数据缓存，提供空操作以满足跨平台 DMA 契约透明兼容。
 */

#include "bsp_dcache.h"

void bsp_dcache_clean(const void *addr, size_t size)
{
    (void)addr;
    (void)size;
}

void bsp_dcache_invalidate(void *addr, size_t size)
{
    (void)addr;
    (void)size;
}

void bsp_dcache_clean_invalidate(void *addr, size_t size)
{
    (void)addr;
    (void)size;
}
