/**
 * @file bsp_can.c
 * @brief MSPM0G3507 CAN 空实现（本板未引出 CAN 收发器，统一返回不支持状态）。
 */

#include "bsp_can.h"
#include <stddef.h>

bsp_status_t bsp_can_bus_init(bsp_can_bus_t bus, bsp_can_mode_t mode)
{
    (void)bus;
    (void)mode;
    return BSP_ERR_UNSUPPORTED;
}

bsp_can_dev_t *bsp_can_register(const bsp_can_dev_cfg_t *cfg)
{
    (void)cfg;
    return NULL;
}

bsp_status_t bsp_can_send(bsp_can_dev_t *dev, const uint8_t *data, uint8_t len, uint32_t timeout_us)
{
    (void)dev;
    (void)data;
    (void)len;
    (void)timeout_us;
    return BSP_ERR_UNSUPPORTED;
}

bsp_status_t bsp_can_send_raw(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    (void)bus;
    (void)id;
    (void)data;
    (void)len;
    return BSP_ERR_UNSUPPORTED;
}

bsp_status_t bsp_can_send_ext_raw(bsp_can_bus_t bus, uint32_t ext_id, const uint8_t *data, uint8_t len)
{
    (void)bus;
    (void)ext_id;
    (void)data;
    (void)len;
    return BSP_ERR_UNSUPPORTED;
}

uint32_t bsp_can_tx_free_level(bsp_can_bus_t bus)
{
    (void)bus;
    return 0u;
}

const bsp_can_bus_diag_t *bsp_can_get_bus_diag(bsp_can_bus_t bus)
{
    (void)bus;
    return NULL;
}
