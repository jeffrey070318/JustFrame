/**
 * @file bsp_flash.c
 * @brief DJI_A_F427（STM32F427IIHx）片内 Flash 参数存储区擦写读实现（Sector 10~11，4B Word）。
 */

#include "bsp_flash.h"
#include "main.h"
#include <string.h>

#define F4_FLASH_BASE_ADDR    0x080C0000u
#define F4_FLASH_SECTOR_SIZE  0x00020000u
#define F4_FLASH_SECTOR_COUNT 2u
#define F4_FLASH_TOTAL_SIZE   (F4_FLASH_SECTOR_SIZE * F4_FLASH_SECTOR_COUNT)
#define F4_FLASH_WRITE_ALIGN  4u
#define F4_FLASH_FIRST_SECTOR FLASH_SECTOR_10

bsp_status_t bsp_flash_get_info(bsp_flash_info_t *info)
{
    if (info == NULL)
        return BSP_ERR_INVALID_ARG;
    info->base_addr = F4_FLASH_BASE_ADDR;
    info->total_size = F4_FLASH_TOTAL_SIZE;
    info->sector_size = F4_FLASH_SECTOR_SIZE;
    info->write_align = F4_FLASH_WRITE_ALIGN;
    info->sector_count = F4_FLASH_SECTOR_COUNT;
    return BSP_OK;
}

bsp_status_t bsp_flash_erase_sector(uint8_t sector_idx)
{
    if (sector_idx >= F4_FLASH_SECTOR_COUNT)
        return BSP_ERR_INVALID_ARG;

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = F4_FLASH_FIRST_SECTOR + sector_idx;
    erase.NbSectors = 1u;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t sector_err = 0u;
    HAL_FLASH_Unlock();
    const HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();
    return (st == HAL_OK) ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_flash_write(uint32_t offset, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u ||
        (offset % F4_FLASH_WRITE_ALIGN) != 0u || (len % F4_FLASH_WRITE_ALIGN) != 0u ||
        offset > F4_FLASH_TOTAL_SIZE || len > (F4_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;

    HAL_FLASH_Unlock();
    bsp_status_t ret = BSP_OK;
    for (size_t i = 0u; i < len; i += F4_FLASH_WRITE_ALIGN)
    {
        uint32_t word = 0u;
        memcpy(&word, data + i, sizeof(word));
        const uint32_t addr = F4_FLASH_BASE_ADDR + offset + (uint32_t)i;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, word) != HAL_OK)
        {
            ret = BSP_ERR_IO;
            break;
        }
    }
    HAL_FLASH_Lock();
    return ret;
}

bsp_status_t bsp_flash_read(uint32_t offset, uint8_t *out_buf, size_t len)
{
    if (out_buf == NULL || len == 0u ||
        offset > F4_FLASH_TOTAL_SIZE || len > (F4_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;
    memcpy(out_buf, (const void *)(uintptr_t)(F4_FLASH_BASE_ADDR + offset), len);
    return BSP_OK;
}
