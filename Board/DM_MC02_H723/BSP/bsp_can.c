/**
 * @file bsp_can.c
 * @brief DM_MC02_H723 FDCAN 驱动实现：软件有序 TX 队列、中断续发、经典/5M FD 完整位时序重配、无阻塞 Bus-Off 自恢复与总线诊断。
 */

#include "bsp_can.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>
#include "fdcan.h"

#define BSP_CAN_MAX_DEVS            32u
#define BSP_CAN_TX_QUEUE_DEPTH      16u
#define BSP_CAN_BUS_OFF_RECOVERY_MS 100u

typedef struct
{
    uint32_t id;
    uint32_t dlc;
    uint8_t len;
    bool is_ext;
    bool is_fd;
    uint8_t data[64];
} can_tx_item_t;

struct bsp_can_dev
{
    bsp_can_bus_t bus;
    FDCAN_HandleTypeDef *handle;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;
    bool is_ext;
    bool is_fd;
    bsp_can_rx_cb_t rx_cb;
    void *ctx;
};

typedef struct
{
    FDCAN_HandleTypeDef *handle;
    uint32_t rx_fifo;
    uint32_t it_mask;
    uint32_t last_recovery_ms;
    uint8_t max_frame_bytes;
    bool started;
    bool recovered_once;
    bsp_can_bus_diag_t diag;
    can_tx_item_t tx_q[BSP_CAN_TX_QUEUE_DEPTH];
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t tx_count;
} can_bus_state_t;

static can_bus_state_t s_buses[BSP_CAN_BUS_MAX] = {
    [BSP_CAN_BUS_1] = {.handle = &hfdcan1, .max_frame_bytes = 24u},
    [BSP_CAN_BUS_2] = {.handle = &hfdcan2, .max_frame_bytes = 8u},
    [BSP_CAN_BUS_3] = {.handle = &hfdcan3, .max_frame_bytes = 8u},
};

static struct bsp_can_dev s_dev_pool[BSP_CAN_MAX_DEVS];
static uint8_t s_dev_count;

static int can_bus_from_handle(const FDCAN_HandleTypeDef *handle)
{
    for (int i = 0; i < (int)BSP_CAN_BUS_MAX; ++i)
    {
        if (s_buses[i].handle == handle)
            return i;
    }
    return -1;
}

static uint8_t can_elmt_size_to_bytes(uint32_t elmt_size)
{
    switch (elmt_size)
    {
    case FDCAN_DATA_BYTES_8:  return 8u;
    case FDCAN_DATA_BYTES_12: return 12u;
    case FDCAN_DATA_BYTES_16: return 16u;
    case FDCAN_DATA_BYTES_20: return 20u;
    case FDCAN_DATA_BYTES_24: return 24u;
    case FDCAN_DATA_BYTES_32: return 32u;
    case FDCAN_DATA_BYTES_48: return 48u;
    case FDCAN_DATA_BYTES_64: return 64u;
    default:                  return 8u;
    }
}

static bool can_bytes_to_dlc(uint8_t len, bool is_fd, uint32_t *dlc_out)
{
    if (!is_fd && len > 8u)
        return false;

    switch (len)
    {
    case 0u:  *dlc_out = FDCAN_DLC_BYTES_0;  return true;
    case 1u:  *dlc_out = FDCAN_DLC_BYTES_1;  return true;
    case 2u:  *dlc_out = FDCAN_DLC_BYTES_2;  return true;
    case 3u:  *dlc_out = FDCAN_DLC_BYTES_3;  return true;
    case 4u:  *dlc_out = FDCAN_DLC_BYTES_4;  return true;
    case 5u:  *dlc_out = FDCAN_DLC_BYTES_5;  return true;
    case 6u:  *dlc_out = FDCAN_DLC_BYTES_6;  return true;
    case 7u:  *dlc_out = FDCAN_DLC_BYTES_7;  return true;
    case 8u:  *dlc_out = FDCAN_DLC_BYTES_8;  return true;
    case 12u: *dlc_out = FDCAN_DLC_BYTES_12; return true;
    case 16u: *dlc_out = FDCAN_DLC_BYTES_16; return true;
    case 20u: *dlc_out = FDCAN_DLC_BYTES_20; return true;
    case 24u: *dlc_out = FDCAN_DLC_BYTES_24; return true;
    case 32u: *dlc_out = FDCAN_DLC_BYTES_32; return true;
    case 48u: *dlc_out = FDCAN_DLC_BYTES_48; return true;
    case 64u: *dlc_out = FDCAN_DLC_BYTES_64; return true;
    default:  return false;
    }
}

static uint8_t can_dlc_to_bytes(uint32_t dlc)
{
    switch (dlc)
    {
    case FDCAN_DLC_BYTES_0:  return 0u;
    case FDCAN_DLC_BYTES_1:  return 1u;
    case FDCAN_DLC_BYTES_2:  return 2u;
    case FDCAN_DLC_BYTES_3:  return 3u;
    case FDCAN_DLC_BYTES_4:  return 4u;
    case FDCAN_DLC_BYTES_5:  return 5u;
    case FDCAN_DLC_BYTES_6:  return 6u;
    case FDCAN_DLC_BYTES_7:  return 7u;
    case FDCAN_DLC_BYTES_8:  return 8u;
    case FDCAN_DLC_BYTES_12: return 12u;
    case FDCAN_DLC_BYTES_16: return 16u;
    case FDCAN_DLC_BYTES_20: return 20u;
    case FDCAN_DLC_BYTES_24: return 24u;
    case FDCAN_DLC_BYTES_32: return 32u;
    case FDCAN_DLC_BYTES_48: return 48u;
    case FDCAN_DLC_BYTES_64: return 64u;
    default:                 return 0u;
    }
}

/* 按 .ioc 实际分配的 FIFO 容量选择接收通道：CAN1 仅开 FIFO0，CAN3 仅开 FIFO1，CAN2 优先 FIFO1。 */
static bool can_select_fifo(const FDCAN_HandleTypeDef *hfdcan, uint32_t *fifo_out)
{
    if (hfdcan == &hfdcan1 && hfdcan->Init.RxFifo0ElmtsNbr > 0u)
    {
        *fifo_out = FDCAN_RX_FIFO0;
        return true;
    }
    if (hfdcan->Init.RxFifo1ElmtsNbr > 0u)
    {
        *fifo_out = FDCAN_RX_FIFO1;
        return true;
    }
    if (hfdcan->Init.RxFifo0ElmtsNbr > 0u)
    {
        *fifo_out = FDCAN_RX_FIFO0;
        return true;
    }
    return false;
}

static bool can_push_hw_tx(FDCAN_HandleTypeDef *hfdcan, const can_tx_item_t *item)
{
    FDCAN_TxHeaderTypeDef hdr = {0};
    hdr.Identifier = item->id;
    hdr.IdType = item->is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = item->dlc;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = item->is_fd ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    hdr.FDFormat = item->is_fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0u;

    static const uint8_t empty_payload[1] = {0u};
    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &hdr,
                                         item->len > 0u ? item->data : empty_payload) == HAL_OK;
}

/* 在关中断保护区内尽量将软件发送队列推入 FDCAN 硬件 TX FIFO，严格保序。 */
static void can_drain_tx_queue_locked(can_bus_state_t *bus)
{
    while (bus->tx_count > 0u && HAL_FDCAN_GetTxFifoFreeLevel(bus->handle) > 0u)
    {
        if (!can_push_hw_tx(bus->handle, &bus->tx_q[bus->tx_tail]))
            break;
        bus->tx_tail = (uint8_t)((bus->tx_tail + 1u) % BSP_CAN_TX_QUEUE_DEPTH);
        bus->tx_count--;
    }
}

/* Bus-Off 后硬件置位 CCCR.INIT 停发；ISR 中直接清除 CCCR.INIT 触发硬件自动恢复，避免调阻塞 HAL。 */
static void can_handle_bus_off(FDCAN_HandleTypeDef *hfdcan)
{
    const int idx = can_bus_from_handle(hfdcan);
    if (idx < 0)
        return;

    FDCAN_ProtocolStatusTypeDef status = {0};
    if (HAL_FDCAN_GetProtocolStatus(hfdcan, &status) != HAL_OK || status.BusOff == 0u)
        return;

    can_bus_state_t *bus = &s_buses[idx];
    bus->diag.bus_off_count++;

    const uint32_t now = HAL_GetTick();
    if (bus->recovered_once &&
        (uint32_t)(now - bus->last_recovery_ms) < BSP_CAN_BUS_OFF_RECOVERY_MS)
        return;

    bus->last_recovery_ms = now;
    bus->recovered_once = true;
    CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    bus->diag.recovery_count++;
}

bsp_status_t bsp_can_bus_init(bsp_can_bus_t bus_id, bsp_can_mode_t mode)
{
    if (bus_id >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;

    can_bus_state_t *bus = &s_buses[bus_id];
    FDCAN_HandleTypeDef *hfdcan = bus->handle;
    if (hfdcan == NULL)
        return BSP_ERR_UNSUPPORTED;

    uint32_t fifo = FDCAN_RX_FIFO0;
    if (!can_select_fifo(hfdcan, &fifo))
        return BSP_ERR_UNSUPPORTED;

    if (bus->started)
        (void)HAL_FDCAN_Stop(hfdcan);

    bus->tx_head = 0u;
    bus->tx_tail = 0u;
    bus->tx_count = 0u;

    if (mode != BSP_CAN_MODE_KEEP)
    {
        if (HAL_FDCAN_DeInit(hfdcan) != HAL_OK)
            return BSP_ERR_IO;

        /* 统一开启自动重传；DM_MC02 FDCAN 时钟源 PLL1Q = 120 MHz：
         * 仲裁段 1 Mbps = 120 MHz / 3 / (1 + 29 + 10)，采样点 75%；
         * 数据段 5 Mbps = 120 MHz / 2 / (1 + 8 + 3)，采样点 75%，TDCO = 2 * 8 = 16。 */
        hfdcan->Init.AutoRetransmission = ENABLE;
        hfdcan->Init.NominalPrescaler = 3u;
        hfdcan->Init.NominalSyncJumpWidth = 1u;
        hfdcan->Init.NominalTimeSeg1 = 29u;
        hfdcan->Init.NominalTimeSeg2 = 10u;

        if (mode == BSP_CAN_MODE_FD_5M)
        {
            hfdcan->Init.FrameFormat = FDCAN_FRAME_FD_BRS;
            hfdcan->Init.DataPrescaler = 2u;
            hfdcan->Init.DataSyncJumpWidth = 3u;
            hfdcan->Init.DataTimeSeg1 = 8u;
            hfdcan->Init.DataTimeSeg2 = 3u;
            /* 严格按既有 MessageRAMOffset 区间分配无越界 64B 元素（各路均占 <= 0x350 字，互不重叠）。 */
            hfdcan->Init.TxElmtSize = FDCAN_DATA_BYTES_64;
            if (hfdcan->Init.RxFifo0ElmtsNbr > 0u)
                hfdcan->Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
            if (hfdcan->Init.RxFifo1ElmtsNbr > 0u)
                hfdcan->Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_64;
            if (hfdcan == &hfdcan1)
                hfdcan->Init.MessageRAMOffset = 0x000u;
            else if (hfdcan == &hfdcan2)
                hfdcan->Init.MessageRAMOffset = 0x300u;
            else if (hfdcan == &hfdcan3)
                hfdcan->Init.MessageRAMOffset = 0x600u;
        }
        else
        {
            hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
        }

        if (HAL_FDCAN_Init(hfdcan) != HAL_OK)
            return BSP_ERR_IO;

        if (mode == BSP_CAN_MODE_FD_5M)
        {
            const uint32_t tdco = hfdcan->Init.DataPrescaler * hfdcan->Init.DataTimeSeg1;
            if (tdco > 0x7Fu ||
                HAL_FDCAN_ConfigTxDelayCompensation(hfdcan, tdco, 0u) != HAL_OK ||
                HAL_FDCAN_EnableTxDelayCompensation(hfdcan) != HAL_OK)
                return BSP_ERR_IO;
        }
    }

    bus->max_frame_bytes = can_elmt_size_to_bytes(hfdcan->Init.TxElmtSize);

    /* 硬件配置全通掩码过滤器，具体设备 ID 与掩码匹配在软件路由表中完成，避免硬件过滤器槽位不足。 */
    const uint32_t filter_cfg =
        (fifo == FDCAN_RX_FIFO0) ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1;
    if (hfdcan->Init.StdFiltersNbr > 0u)
    {
        FDCAN_FilterTypeDef std_filter = {0};
        std_filter.IdType = FDCAN_STANDARD_ID;
        std_filter.FilterIndex = 0u;
        std_filter.FilterType = FDCAN_FILTER_MASK;
        std_filter.FilterConfig = filter_cfg;
        std_filter.FilterID1 = 0x000u;
        std_filter.FilterID2 = 0x000u;
        if (HAL_FDCAN_ConfigFilter(hfdcan, &std_filter) != HAL_OK)
            return BSP_ERR_IO;
    }

    if (hfdcan->Init.ExtFiltersNbr > 0u)
    {
        FDCAN_FilterTypeDef ext_filter = {0};
        ext_filter.IdType = FDCAN_EXTENDED_ID;
        ext_filter.FilterIndex = 0u;
        ext_filter.FilterType = FDCAN_FILTER_MASK;
        ext_filter.FilterConfig = filter_cfg;
        ext_filter.FilterID1 = 0x00000000u;
        ext_filter.FilterID2 = 0x00000000u;
        if (HAL_FDCAN_ConfigFilter(hfdcan, &ext_filter) != HAL_OK)
            return BSP_ERR_IO;
    }

    const uint32_t global_accept =
        (fifo == FDCAN_RX_FIFO0) ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_ACCEPT_IN_RX_FIFO1;
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, global_accept, global_accept,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        return BSP_ERR_IO;

    const uint32_t int_line =
        (fifo == FDCAN_RX_FIFO0) ? FDCAN_INTERRUPT_LINE0 : FDCAN_INTERRUPT_LINE1;
    const uint32_t it_mask =
        (fifo == FDCAN_RX_FIFO0
             ? (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
             : (FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL | FDCAN_IT_RX_FIFO1_MESSAGE_LOST)) |
        FDCAN_IT_TX_FIFO_EMPTY | FDCAN_IT_BUS_OFF;

    if (HAL_FDCAN_ConfigInterruptLines(hfdcan, it_mask, int_line) != HAL_OK ||
        HAL_FDCAN_Start(hfdcan) != HAL_OK)
        return BSP_ERR_IO;

    if (HAL_FDCAN_ActivateNotification(hfdcan, it_mask, 0u) != HAL_OK)
    {
        (void)HAL_FDCAN_Stop(hfdcan);
        return BSP_ERR_IO;
    }

    bus->rx_fifo = fifo;
    bus->it_mask = it_mask;
    bus->started = true;
    return BSP_OK;
}

bsp_can_dev_t *bsp_can_register(const bsp_can_dev_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX || s_dev_count >= BSP_CAN_MAX_DEVS)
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
    dev->is_fd = cfg->is_fd;
    dev->rx_cb = cfg->rx_cb;
    dev->ctx = cfg->ctx;
    s_dev_count++;

    __set_PRIMASK(primask);
    return dev;
}

static bsp_status_t can_submit_frame(can_bus_state_t *bus, uint32_t id, bool is_ext, bool is_fd,
                                     const uint8_t *data, uint8_t len, uint32_t timeout_us)
{
    uint32_t dlc = 0u;
    if (bus == NULL || bus->handle == NULL || (len > 0u && data == NULL) ||
        len > bus->max_frame_bytes || !can_bytes_to_dlc(len, is_fd, &dlc))
        return BSP_ERR_INVALID_ARG;

    if (!bus->started)
        return BSP_ERR_NOT_READY;

    can_tx_item_t item;
    item.id = id;
    item.dlc = dlc;
    item.len = len;
    item.is_ext = is_ext;
    item.is_fd = is_fd;
    if (len > 0u)
        memcpy(item.data, data, len);

    const uint64_t start_us = (timeout_us > 0u) ? bsp_dwt_now_us() : 0u;
    for (;;)
    {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();

        can_drain_tx_queue_locked(bus);

        if (bus->tx_count == 0u && HAL_FDCAN_GetTxFifoFreeLevel(bus->handle) > 0u)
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

    return can_submit_frame(&s_buses[dev->bus], dev->tx_id, dev->is_ext, dev->is_fd,
                            data, len, timeout_us);
}

bsp_status_t bsp_can_send_raw(bsp_can_bus_t bus_id, uint32_t id, const uint8_t *data, uint8_t len)
{
    if (bus_id >= BSP_CAN_BUS_MAX || id > 0x7FFu || len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    return can_submit_frame(&s_buses[bus_id], id, false, false, data, len, 0u);
}

bsp_status_t bsp_can_send_ext_raw(bsp_can_bus_t bus_id, uint32_t ext_id, const uint8_t *data, uint8_t len)
{
    if (bus_id >= BSP_CAN_BUS_MAX || ext_id > 0x1FFFFFFFu || len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    return can_submit_frame(&s_buses[bus_id], ext_id, true, false, data, len, 0u);
}

uint32_t bsp_can_tx_free_level(bsp_can_bus_t bus_id)
{
    if (bus_id >= BSP_CAN_BUS_MAX || s_buses[bus_id].handle == NULL)
        return 0u;

    const can_bus_state_t *bus = &s_buses[bus_id];
    return (uint32_t)(BSP_CAN_TX_QUEUE_DEPTH - bus->tx_count) +
           HAL_FDCAN_GetTxFifoFreeLevel(bus->handle);
}

const bsp_can_bus_diag_t *bsp_can_get_bus_diag(bsp_can_bus_t bus_id)
{
    if (bus_id >= BSP_CAN_BUS_MAX)
        return NULL;
    return &s_buses[bus_id].diag;
}

/* 按当前 FIFO 积压数限制单次中断处理预算，防止高负载突发帧长时间占用 ISR。 */
static void can_dispatch_fifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    const int bus_idx = can_bus_from_handle(hfdcan);
    if (bus_idx < 0)
        return;

    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t rx_buf[64];
    uint32_t budget = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo);

    while (budget-- > 0u)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &rx_hdr, rx_buf) != HAL_OK)
            break;

        s_buses[bus_idx].diag.rx_count++;
        if (rx_hdr.RxFrameType != FDCAN_DATA_FRAME)
            continue;

        const bsp_can_frame_t frame = {
            .id = rx_hdr.Identifier,
            .len = can_dlc_to_bytes(rx_hdr.DataLength),
            .is_ext = (rx_hdr.IdType == FDCAN_EXTENDED_ID),
            .is_fd = (rx_hdr.FDFormat == FDCAN_FD_CAN),
            .data = rx_buf,
        };

        for (uint8_t i = 0u; i < s_dev_count; ++i)
        {
            const struct bsp_can_dev *dev = &s_dev_pool[i];
            if (dev->handle != hfdcan || dev->rx_cb == NULL || dev->rx_mask == 0u ||
                dev->is_ext != frame.is_ext)
                continue;

            if (((frame.id ^ dev->rx_id) & dev->rx_mask) == 0u)
                dev->rx_cb(&frame, dev->ctx);
        }
    }
}

void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan)
{
    const int idx = can_bus_from_handle(hfdcan);
    if (idx < 0)
        return;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    can_drain_tx_queue_locked(&s_buses[idx]);
    __set_PRIMASK(primask);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    const int bus_idx = can_bus_from_handle(hfdcan);
    if (bus_idx >= 0)
    {
        if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL) != 0u)
            s_buses[bus_idx].diag.fifo_full_count++;
        if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u)
            s_buses[bus_idx].diag.msg_lost_count++;
    }

    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL)) != 0u)
        can_dispatch_fifo(hfdcan, FDCAN_RX_FIFO0);
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    const int bus_idx = can_bus_from_handle(hfdcan);
    if (bus_idx >= 0)
    {
        if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_FULL) != 0u)
            s_buses[bus_idx].diag.fifo_full_count++;
        if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0u)
            s_buses[bus_idx].diag.msg_lost_count++;
    }

    if ((RxFifo1ITs & (FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL |
                       FDCAN_IT_RX_FIFO1_WATERMARK)) != 0u)
        can_dispatch_fifo(hfdcan, FDCAN_RX_FIFO1);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0u)
        can_handle_bus_off(hfdcan);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
    can_handle_bus_off(hfdcan);
}
