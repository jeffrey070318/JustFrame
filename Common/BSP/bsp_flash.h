/**
 * @file bsp_flash.h
 * @brief 平台无关片内 Flash 参数存储区擦写读接口，屏蔽各芯片扇区大小与编程对齐颗粒度差异。
 */

#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 当前板卡预留给参数存储的片内 Flash 几何属性。 */
typedef struct
{
    uint32_t base_addr;   /* 存储区起始物理地址 */
    uint32_t total_size;  /* 存储区总字节数 */
    uint32_t sector_size; /* 单次最小擦除扇区/页字节数 */
    uint32_t write_align; /* 单次编程最小对齐字节数（如 F1/F4=4, MSPM0=8, H7=32） */
    uint8_t sector_count; /* 可用扇区数量（建议 >= 2 以支持双扇区 Ping-Pong） */
} bsp_flash_info_t;

/* 查询当前板卡参数存储区几何属性；不支持的板卡返回 BSP_ERR_UNSUPPORTED。 */
bsp_status_t bsp_flash_get_info(bsp_flash_info_t *info);

/* 擦除指定逻辑扇区（sector_idx 范围 0 .. sector_count - 1）。 */
bsp_status_t bsp_flash_erase_sector(uint8_t sector_idx);

/* 向存储区偏移 offset 处写入 len 字节；offset 与 len 均须满足 write_align 对齐。 */
bsp_status_t bsp_flash_write(uint32_t offset, const uint8_t *data, size_t len);

/* 从存储区偏移 offset 处读取 len 字节到 out_buf。 */
bsp_status_t bsp_flash_read(uint32_t offset, uint8_t *out_buf, size_t len);


#ifdef __cplusplus
}
#endif

#endif
