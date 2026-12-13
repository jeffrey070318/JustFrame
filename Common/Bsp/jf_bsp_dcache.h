/**
 * @file jf_bsp_dcache.h
 * @brief DMA 与 CPU 间的数据缓存一致性接口，无 D-Cache 平台或主机环境为空操作。
 */

#ifndef JF_BSP_DCACHE_H
#define JF_BSP_DCACHE_H

#include <stddef.h>

/* DMA 发送前清理 [addr, addr + size) 覆盖的缓存行，使内存数据对 DMA 可见。 */
void jf_dcache_clean(const void *addr, size_t size);

/* DMA 接收后失效 [addr, addr + size) 覆盖的缓存行；调用方需保证缓冲区按缓存行对齐且不与脏数据共享行。 */
void jf_dcache_invalidate(void *addr, size_t size);

/* DMA 接收启动前清理并失效缓存行，防止 Write-Back 脏行在 DMA 写入期间意外回写。 */
void jf_dcache_clean_invalidate(void *addr, size_t size);

#endif
