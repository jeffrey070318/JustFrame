/**
 * @file bsp_flash.c
 * @brief MSPM0G3507（128 KB Flash）末 8 KB 参数存储区安全擦写实现（8x1KB，64-bit ECC 写入）。
 */

#include "bsp_flash.h"
#include "ti_msp_dl_config.h"
#include <string.h>

#define MSPM0_FLASH_BASE_ADDR    0x0001E000u
#define MSPM0_FLASH_SECTOR_SIZE  0x00000400u
#define MSPM0_FLASH_SECTOR_COUNT 8u
#define MSPM0_FLASH_TOTAL_SIZE   (MSPM0_FLASH_SECTOR_SIZE * MSPM0_FLASH_SECTOR_COUNT)
#define MSPM0_FLASH_WRITE_ALIGN  8u

bsp_status_t bsp_flash_get_info(bsp_flash_info_t *info)
{
    if (info == NULL)
        return BSP_ERR_INVALID_ARG;
    info->base_addr = MSPM0_FLASH_BASE_ADDR;
    info->total_size = MSPM0_FLASH_TOTAL_SIZE;
    info->sector_size = MSPM0_FLASH_SECTOR_SIZE;
    info->write_align = MSPM0_FLASH_WRITE_ALIGN;
    info->sector_count = MSPM0_FLASH_SECTOR_COUNT;
    return BSP_OK;
}

bsp_status_t bsp_flash_erase_sector(uint8_t sector_idx)
{
    if (sector_idx >= MSPM0_FLASH_SECTOR_COUNT)
        return BSP_ERR_INVALID_ARG;

    const uint32_t addr = MSPM0_FLASH_BASE_ADDR + (uint32_t)sector_idx * MSPM0_FLASH_SECTOR_SIZE;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, addr, DL_FLASHCTL_REGION_SELECT_MAIN);
    const DL_FLASHCTL_COMMAND_STATUS st =
        DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, addr, DL_FLASHCTL_COMMAND_SIZE_SECTOR);

    __set_PRIMASK(primask);
    return (st == DL_FLASHCTL_COMMAND_STATUS_PASSED) ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_flash_write(uint32_t offset, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u ||
        (offset % MSPM0_FLASH_WRITE_ALIGN) != 0u || (len % MSPM0_FLASH_WRITE_ALIGN) != 0u ||
        offset > MSPM0_FLASH_TOTAL_SIZE || len > (MSPM0_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    bsp_status_t ret = BSP_OK;
    for (size_t i = 0u; i < len; i += MSPM0_FLASH_WRITE_ALIGN)
    {
        uint32_t pair[2];
        memcpy(pair, data + i, sizeof(pair));
        const uint32_t addr = MSPM0_FLASH_BASE_ADDR + offset + (uint32_t)i;
        DL_FlashCTL_executeClearStatus(FLASHCTL);
        DL_FlashCTL_unprotectSector(FLASHCTL, addr, DL_FLASHCTL_REGION_SELECT_MAIN);
        if (DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(FLASHCTL, addr, pair) !=
            DL_FLASHCTL_COMMAND_STATUS_PASSED)
        {
            ret = BSP_ERR_IO;
            break;
        }
    }

    __set_PRIMASK(primask);
    return ret;
}

bsp_status_t bsp_flash_read(uint32_t offset, uint8_t *out_buf, size_t len)
{
    if (out_buf == NULL || len == 0u ||
        offset > MSPM0_FLASH_TOTAL_SIZE || len > (MSPM0_FLASH_TOTAL_SIZE - offset))
        return BSP_ERR_INVALID_ARG;
    memcpy(out_buf, (const void *)(uintptr_t)(MSPM0_FLASH_BASE_ADDR + offset), len);
    return BSP_OK;
}
