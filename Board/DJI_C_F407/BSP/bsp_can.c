/**
 * @file bsp_can.c
 * @brief DJI_C_F407 bxCAN 驱动实现：软件有序 TX 队列、邮箱完成中断续发、双路路由与总线诊断。
 */

#include "bsp_can.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>
#include "can.h"

#define BSP_CAN_MAX_DEVS       28u
#define BSP_CAN_TX_QUEUE_DEPTH 16u

typedef struct
{
    uint32_t id;
    uint8_t len;
    bool is_ext;
    uint8_t data[8];
} can_tx_item_t;

struct bsp_can_dev
{
    bsp_can_bus_t bus;
    CAN_HandleTypeDef *handle;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;
    bool is_ext;
    bsp_can_rx_cb_t rx_cb;
    void *ctx;
};

typedef struct
{
    CAN_HandleTypeDef *handle;
    uint32_t rx_fifo;
    uint32_t filter_bank;
    bool started;
    bsp_can_bus_diag_t diag;
    can_tx_item_t tx_q[BSP_CAN_TX_QUEUE_DEPTH];
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t tx_count;
} can_bus_state_t;

static can_bus_state_t s_buses[BSP_CAN_BUS_MAX] = {
    [BSP_CAN_BUS_1] = {.handle = &hcan1, .rx_fifo = CAN_RX_FIFO0, .filter_bank = 0u},
    [BSP_CAN_BUS_2] = {.handle = &hcan2, .rx_fifo = CAN_RX_FIFO1, .filter_bank = 14u},
    [BSP_CAN_BUS_3] = {.handle = NULL},
};

static struct bsp_can_dev s_dev_pool[BSP_CAN_MAX_DEVS];
static uint8_t s_dev_count;

static int can_bus_from_handle(const CAN_HandleTypeDef *handle)
{
    for (int i = 0; i < (int)BSP_CAN_BUS_MAX; ++i)
    {
        if (s_buses[i].handle == handle)
            return i;
    }
    return -1;
}

static bool can_push_hw_tx(CAN_HandleTypeDef *hcan, const can_tx_item_t *item)
{
    CAN_TxHeaderTypeDef hdr = {0};
    hdr.IDE = item->is_ext ? CAN_ID_EXT : CAN_ID_STD;
    if (item->is_ext)
        hdr.ExtId = item->id;
    else
        hdr.StdId = item->id;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = item->len;
    hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox = 0u;
    uint8_t copy[8] = {0};
    if (item->len > 0u)
        memcpy(copy, item->data, item->len);
    return HAL_CAN_AddTxMessage(hcan, &hdr, copy, &mailbox) == HAL_OK;
}

static void can_drain_tx_queue_locked(can_bus_state_t *bus)
{
    while (bus->tx_count > 0u && HAL_CAN_GetTxMailboxesFreeLevel(bus->handle) > 0u)
    {
        if (!can_push_hw_tx(bus->handle, &bus->tx_q[bus->tx_tail]))
            break;
        bus->tx_tail = (uint8_t)((bus->tx_tail + 1u) % BSP_CAN_TX_QUEUE_DEPTH);
        bus->tx_count--;
    }
}

bsp_status_t bsp_can_bus_init(bsp_can_bus_t bus_id, bsp_can_mode_t mode)
{
    if (bus_id >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;
    if (mode == BSP_CAN_MODE_FD_5M)
        return BSP_ERR_UNSUPPORTED;

    can_bus_state_t *bus = &s_buses[bus_id];
    CAN_HandleTypeDef *hcan = bus->handle;
    if (hcan == NULL)
        return BSP_ERR_UNSUPPORTED;

    if (bus->started)
        (void)HAL_CAN_Stop(hcan);

    bus->tx_head = 0u;
    bus->tx_tail = 0u;
    bus->tx_count = 0u;

    /* bxCAN 过滤器全部挂在 CAN1 寄存器空间：CAN1 用 bank 0(FIFO0)，CAN2 用 bank 14(FIFO1)。 */
    CAN_FilterTypeDef flt = {0};
    flt.FilterBank = bus->filter_bank;
    flt.FilterMode = CAN_FILTERMODE_IDMASK;
    flt.FilterScale = CAN_FILTERSCALE_32BIT;
    flt.FilterIdHigh = 0x0000u;
    flt.FilterIdLow = 0x0000u;
    flt.FilterMaskIdHigh = 0x0000u;
    flt.FilterMaskIdLow = 0x0000u;
    flt.FilterFIFOAssignment = (bus->rx_fifo == CAN_RX_FIFO0) ? CAN_FILTER_FIFO0 : CAN_FILTER_FIFO1;
    flt.FilterActivation = ENABLE;
    flt.SlaveStartFilterBank = 14u;

    if (HAL_CAN_ConfigFilter(hcan, &flt) != HAL_OK)
        return BSP_ERR_IO;

    const uint32_t it_mask =
        (bus->rx_fifo == CAN_RX_FIFO0
             ? (CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_FULL | CAN_IT_RX_FIFO0_OVERRUN)
             : (CAN_IT_RX_FIFO1_MSG_PENDING | CAN_IT_RX_FIFO1_FULL | CAN_IT_RX_FIFO1_OVERRUN)) |
        CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_BUSOFF | CAN_IT_ERROR;

    if (HAL_CAN_Start(hcan) != HAL_OK)
        return BSP_ERR_IO;
    if (HAL_CAN_ActivateNotification(hcan, it_mask) != HAL_OK)
    {
        (void)HAL_CAN_Stop(hcan);
        return BSP_ERR_IO;
    }

    bus->started = true;
    return BSP_OK;
}

bsp_can_dev_t *bsp_can_register(const bsp_can_dev_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX || cfg->is_fd ||
        s_dev_count >= BSP_CAN_MAX_DEVS)
        return NULL;

    const uint32_t max_id = cfg->is_ext ? 0x1FFFFFFFu : 0x7FFu;
    if (cfg->tx_id > max_id || cfg->rx_id > max_id)
        return NULL;

    can_bus_state_t *bus = &s_buses[cfg->bus];
    if (bus->handle == NULL)
        return NULL;

    if (!bus->started && bsp_can_bus_init(cfg->bus, BSP_CAN_MODE_KEEP) != BSP_OK)
        return NULL;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    struct bsp_can_dev *dev = &s_dev_pool[s_dev_count];
    dev->bus = cfg->bus;
    dev->handle = bus->handle;
    dev->tx_id = cfg->tx_id;
    dev->rx_id = cfg->rx_id;
    dev->rx_mask = cfg->rx_mask;
    dev->is_ext = cfg->is_ext;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    s_dev_count++;

    __set_PRIMASK(primask);
    return dev;
}

static bsp_status_t can_submit_frame(can_bus_state_t *bus, uint32_t id, bool is_ext,
                                     const uint8_t *data, uint8_t len, uint32_t timeout_us)
{
    if (bus == NULL || bus->handle == NULL || len > 8u || (len > 0u && data == NULL))
        return BSP_ERR_INVALID_ARG;
    if (!bus->started)
        return BSP_ERR_NOT_READY;

    can_tx_item_t item;
    item.id = id;
    item.len = len;
    item.is_ext = is_ext;
    if (len > 0u)
        memcpy(item.data, data, len);

    const uint64_t start_us = (timeout_us > 0u) ? bsp_dwt_now_us() : 0u;
    for (;;)
    {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();

        can_drain_tx_queue_locked(bus);

        if (bus->tx_count == 0u && HAL_CAN_GetTxMailboxesFreeLevel(bus->handle) > 0u)
        {
            const bool ok = can_push_hw_tx(bus->handle, &item);
            __set_PRIMASK(primask);
            if (ok)
                return BSP_OK;
        }
        else if (bus->tx_count < BSP_CAN_TX_QUEUE_DEPTH)
        {
            bus->tx_q[bus->tx_head] = item;
            bus->tx_head = (uint8_t)((bus->tx_head + 1u) % BSP_CAN_TX_QUEUE_DEPTH);
            bus->tx_count++;
            can_drain_tx_queue_locked(bus);
            __set_PRIMASK(primask);
            return BSP_OK;
        }
        else
        {
            __set_PRIMASK(primask);
        }

        if (timeout_us == 0u)
        {
            bus->diag.tx_drop_count++;
            return BSP_ERR_BUSY;
        }
        if ((uint64_t)(bsp_dwt_now_us() - start_us) >= (uint64_t)timeout_us)
        {
            bus->diag.tx_drop_count++;
            return BSP_ERR_TIMEOUT;
        }
    }
}

bsp_status_t bsp_can_send(bsp_can_dev_t *dev, const uint8_t *data, uint8_t len,
                          uint32_t timeout_us)
{
    if (dev == NULL || dev->bus >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;

    return can_submit_frame(&s_buses[dev->bus], dev->tx_id, dev->is_ext, data, len, timeout_us);
}

bsp_status_t bsp_can_send_raw(bsp_can_bus_t bus_id, uint32_t id, const uint8_t *data, uint8_t len)
{
    if (bus_id >= BSP_CAN_BUS_MAX || id > 0x7FFu || len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    return can_submit_frame(&s_buses[bus_id], id, false, data, len, 0u);
}

bsp_status_t bsp_can_send_ext_raw(bsp_can_bus_t bus_id, uint32_t ext_id, const uint8_t *data, uint8_t len)
{
    if (bus_id >= BSP_CAN_BUS_MAX || ext_id > 0x1FFFFFFFu || len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    return can_submit_frame(&s_buses[bus_id], ext_id, true, data, len, 0u);
}

uint32_t bsp_can_tx_free_level(bsp_can_bus_t bus_id)
{
    if (bus_id >= BSP_CAN_BUS_MAX || s_buses[bus_id].handle == NULL)
        return 0u;
    const can_bus_state_t *bus = &s_buses[bus_id];
    return (uint32_t)(BSP_CAN_TX_QUEUE_DEPTH - bus->tx_count) +
           HAL_CAN_GetTxMailboxesFreeLevel(bus->handle);
}

const bsp_can_bus_diag_t *bsp_can_get_bus_diag(bsp_can_bus_t bus_id)
{
    if (bus_id >= BSP_CAN_BUS_MAX)
        return NULL;
    return &s_buses[bus_id].diag;
}

static void can_on_tx_mailbox_complete(CAN_HandleTypeDef *hcan)
{
    const int idx = can_bus_from_handle(hcan);
    if (idx < 0)
        return;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    can_drain_tx_queue_locked(&s_buses[idx]);
    __set_PRIMASK(primask);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { can_on_tx_mailbox_complete(hcan); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { can_on_tx_mailbox_complete(hcan); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { can_on_tx_mailbox_complete(hcan); }

static void can_dispatch_fifo(CAN_HandleTypeDef *hcan, uint32_t fifo)
{
    const int bus_idx = can_bus_from_handle(hcan);
    if (bus_idx < 0)
        return;

    CAN_RxHeaderTypeDef rx_hdr;
    uint8_t rx_buf[8];
    uint32_t budget = HAL_CAN_GetRxFifoFillLevel(hcan, fifo);

    while (budget-- > 0u)
    {
        if (HAL_CAN_GetRxMessage(hcan, fifo, &rx_hdr, rx_buf) != HAL_OK)
            break;

        s_buses[bus_idx].diag.rx_count++;
        if (rx_hdr.RTR != CAN_RTR_DATA)
            continue;

        const bool is_ext = (rx_hdr.IDE == CAN_ID_EXT);
        const bsp_can_frame_t frame = {
            .id = is_ext ? rx_hdr.ExtId : rx_hdr.StdId,
            .len = (uint8_t)((rx_hdr.DLC <= 8u) ? rx_hdr.DLC : 8u),
            .is_ext = is_ext,
            .is_fd = false,
            .data = rx_buf,
        };

        for (uint8_t i = 0u; i < s_dev_count; ++i)
        {
            const struct bsp_can_dev *dev = &s_dev_pool[i];
            if (dev->handle != hcan || dev->rx_cb == NULL || dev->rx_mask == 0u ||
                dev->is_ext != frame.is_ext)
                continue;

            if (((frame.id ^ dev->rx_id) & dev->rx_mask) == 0u)
                dev->rx_cb(&frame, dev->ctx);
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    can_dispatch_fifo(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    can_dispatch_fifo(hcan, CAN_RX_FIFO1);
}

void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
    const int idx = can_bus_from_handle(hcan);
    if (idx >= 0)
        s_buses[idx].diag.fifo_full_count++;
    can_dispatch_fifo(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1FullCallback(CAN_HandleTypeDef *hcan)
{
    const int idx = can_bus_from_handle(hcan);
    if (idx >= 0)
        s_buses[idx].diag.fifo_full_count++;
    can_dispatch_fifo(hcan, CAN_RX_FIFO1);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    const int idx = can_bus_from_handle(hcan);
    if (idx < 0)
        return;

    const uint32_t err = HAL_CAN_GetError(hcan);
    if ((err & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1)) != 0u)
        s_buses[idx].diag.msg_lost_count++;
    if ((err & HAL_CAN_ERROR_BOF) != 0u)
        s_buses[idx].diag.bus_off_count++;
}
