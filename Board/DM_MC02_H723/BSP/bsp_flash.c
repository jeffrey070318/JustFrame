/**
 * @file bsp_flash.c
 * @brief DM_MC02_H723（STM32H723VGTx）片内 Flash 参数存储区擦写读实现（Bank1 Sector 6~7，32B FlashWord）。
 */

#include "bsp_flash.h"
#include "bsp_dcache.h"
#include "main.h"
#include <string.h>

#define H7_FLASH_BASE_ADDR    0x080C0000u
#define H7_FLASH_SECTOR_SIZE  0x00020000u
#define H7_FLASH_SECTOR_COUNT 2u
#define H7_FLASH_TOTAL_SIZE   (H7_FLASH_SECTOR_SIZE * H7_FLASH_SECTOR_COUNT)
#define H7_FLASH_WRITE_ALIGN  32u
#define H7_FLASH_FIRST_SECTOR FLASH_SECTOR_6

bsp_status_t bsp_flash_get_info(bsp_flash_info_t *info)
{
    if (info == NULL)
        return BSP_ERR_INVALID_ARG;
    info->base_addr = H7_FLASH_BASE_ADDR;
    info->total_size = H7_FLASH_TOTAL_SIZE;
    info->sector_size = H7_FLASH_SECTOR_SIZE;
    info->write_align = H7_FLASH_WRITE_ALIGN;
    info->sector_count = H7_FLASH_SECTOR_COUNT;
    return BSP_OK;
}

bsp_status_t bsp_flash_erase_sector(uint8_t sector_idx)
{
    if (sector_idx >= H7_FLASH_SECTOR_COUNT)
        return BSP_ERR_INVALID_ARG;

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = H7_FLASH_FIRST_SECTOR + sector_idx;
    erase.NbSectors = 1u;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t sector_err = 0u;
    HAL_FLASH_Unlock();
    const HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();
    if (st == HAL_OK)
    {
        const uint32_t addr = H7_FLASH_BASE_ADDR + (uint32_t)sector_idx * H7_FLASH_SECTOR_SIZE;
        bsp_dcache_invalidate((void *)(uintptr_t)addr, H7_FLASH_SECTOR_SIZE);
    }
    return (st == HAL_OK) ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_flash_write(uint32_t offset, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u ||
        (offset % H7_FLASH_WRITE_ALIGN) != 0u || (len % H7_FLASH_WRITE_ALIGN) != 0u ||
        offset > H7_FLASH_TOTAL_SIZE || len > (H7_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;

    HAL_FLASH_Unlock();
    bsp_status_t ret = BSP_OK;
    for (size_t i = 0u; i < len; i += H7_FLASH_WRITE_ALIGN)
    {
        uint32_t word_buf[8] __attribute__((aligned(32)));
        memcpy(word_buf, data + i, H7_FLASH_WRITE_ALIGN);
        const uint32_t addr = H7_FLASH_BASE_ADDR + offset + (uint32_t)i;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, addr, (uint32_t)(uintptr_t)word_buf) != HAL_OK)
        {
            ret = BSP_ERR_IO;
            break;
        }
    }
    HAL_FLASH_Lock();
    bsp_dcache_invalidate((void *)(uintptr_t)(H7_FLASH_BASE_ADDR + offset), len);
    return ret;
}

bsp_status_t bsp_flash_read(uint32_t offset, uint8_t *out_buf, size_t len)
{
    if (out_buf == NULL || len == 0u ||
        offset > H7_FLASH_TOTAL_SIZE || len > (H7_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;
    memcpy(out_buf, (const void *)(uintptr_t)(H7_FLASH_BASE_ADDR + offset), len);
    return BSP_OK;
}
