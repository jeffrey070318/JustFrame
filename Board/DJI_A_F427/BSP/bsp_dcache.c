/**
 * @file bsp_dcache.c
 * @brief Cortex-M4F 无 D-Cache，统一提供空操作以满足跨平台透明兼容。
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
