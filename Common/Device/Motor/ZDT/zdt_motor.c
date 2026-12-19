/**
 * @file zdt_motor.c
 * @brief 张大头 ZDT X42S 新 X 固件协议编码、串口总线解析、异步发送保护与单机控制实现。
 */

#include "zdt_motor.h"
#include <limits.h>
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define ZDT_LOCK()   taskENTER_CRITICAL()
#define ZDT_UNLOCK() taskEXIT_CRITICAL()
#else
#define ZDT_LOCK()   ((void)0)
#define ZDT_UNLOCK() ((void)0)
#endif

#define ZDT_RESPONSE_ERROR_COMMAND 0x00u
#define ZDT_RESPONSE_REACHED       0x9Fu
#define ZDT_RESPONSE_ERROR_STATUS  0xEEu

static bool zdt_address_valid(uint8_t address, bool allow_broadcast)
{
    return (address != ZDT_BROADCAST_ADDRESS) || allow_broadcast;
}

static uint32_t zdt_magnitude32(int32_t value)
{
    return (value >= 0) ? (uint32_t)value : (uint32_t)(-(int64_t)value);
}

static uint16_t zdt_magnitude16(int16_t value)
{
    return (value >= 0) ? (uint16_t)value : (uint16_t)(-(int32_t)value);
}

static void zdt_write_u16_be(uint8_t *target, uint16_t value)
{
    target[0] = (uint8_t)(value >> 8u);
    target[1] = (uint8_t)value;
}

static void zdt_write_u32_be(uint8_t *target, uint32_t value)
{
    target[0] = (uint8_t)(value >> 24u);
    target[1] = (uint8_t)(value >> 16u);
    target[2] = (uint8_t)(value >> 8u);
    target[3] = (uint8_t)value;
}

ZDT_Result_e ZDTProtocol_BuildEnable(uint8_t address, bool enable, bool sync, ZDT_Frame_t *frame)
{
    if (frame == NULL || !zdt_address_valid(address, true))
        return ZDT_ERROR_ARGUMENT;

    const uint8_t data[] = {
        address, ZDT_CMD_ENABLE, 0xABu, enable ? 1u : 0u, sync ? 1u : 0u, ZDT_FRAME_END,
    };
    memcpy(frame->data, data, sizeof(data));
    frame->size = (uint8_t)sizeof(data);
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildVelocity(uint8_t address, int16_t rpm, uint16_t acceleration_rpm_s,
                                       bool sync, ZDT_Frame_t *frame)
{
    const uint16_t speed = zdt_magnitude16(rpm);
    if (frame == NULL || speed > ZDT_X_MAX_SPEED_RPM || !zdt_address_valid(address, true))
        return ZDT_ERROR_ARGUMENT;

    frame->data[0] = address;
    frame->data[1] = ZDT_CMD_VELOCITY;
    frame->data[2] = (rpm < 0) ? 1u : 0u;
    zdt_write_u16_be(&frame->data[3], acceleration_rpm_s);
    zdt_write_u16_be(&frame->data[5], speed);
    frame->data[7] = sync ? 1u : 0u;
    frame->data[8] = ZDT_FRAME_END;
    frame->size = 9u;
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildPosition(uint8_t address, int32_t position, uint16_t rpm,
                                       uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                       bool absolute, bool sync, ZDT_Frame_t *frame)
{
    if (frame == NULL || rpm > ZDT_X_MAX_SPEED_RPM || !zdt_address_valid(address, true))
        return ZDT_ERROR_ARGUMENT;

    frame->data[0] = address;
    frame->data[1] = ZDT_CMD_POSITION;
    frame->data[2] = (position < 0) ? 1u : 0u;
    zdt_write_u16_be(&frame->data[3], acceleration_rpm_s);
    zdt_write_u16_be(&frame->data[5], deceleration_rpm_s);
    zdt_write_u16_be(&frame->data[7], rpm);
    zdt_write_u32_be(&frame->data[9], zdt_magnitude32(position));
    frame->data[13] = absolute ? 1u : 0u;
    frame->data[14] = sync ? 1u : 0u;
    frame->data[15] = ZDT_FRAME_END;
    frame->size = 16u;
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildStop(uint8_t address, bool sync, ZDT_Frame_t *frame)
{
    if (frame == NULL || !zdt_address_valid(address, true))
        return ZDT_ERROR_ARGUMENT;

    const uint8_t data[] = {
        address, ZDT_CMD_STOP, 0x98u, sync ? 1u : 0u, ZDT_FRAME_END,
    };
    memcpy(frame->data, data, sizeof(data));
    frame->size = (uint8_t)sizeof(data);
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildSync(uint8_t address, ZDT_Frame_t *frame)
{
    if (frame == NULL || !zdt_address_valid(address, true))
        return ZDT_ERROR_ARGUMENT;

    const uint8_t data[] = {address, ZDT_CMD_SYNC, 0x66u, ZDT_FRAME_END};
    memcpy(frame->data, data, sizeof(data));
    frame->size = (uint8_t)sizeof(data);
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildClearPosition(uint8_t address, ZDT_Frame_t *frame)
{
    if (frame == NULL || address == ZDT_BROADCAST_ADDRESS)
        return ZDT_ERROR_ARGUMENT;

    const uint8_t data[] = {address, ZDT_CMD_CLEAR_POSITION, 0x6Du, ZDT_FRAME_END};
    memcpy(frame->data, data, sizeof(data));
    frame->size = (uint8_t)sizeof(data);
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildClearProtection(uint8_t address, ZDT_Frame_t *frame)
{
    if (frame == NULL || address == ZDT_BROADCAST_ADDRESS)
        return ZDT_ERROR_ARGUMENT;

    const uint8_t data[] = {address, ZDT_CMD_CLEAR_PROTECTION, 0x52u, ZDT_FRAME_END};
    memcpy(frame->data, data, sizeof(data));
    frame->size = (uint8_t)sizeof(data);
    return ZDT_OK;
}

ZDT_Result_e ZDTProtocol_BuildQuery(uint8_t address, ZDT_Command_e command, ZDT_Frame_t *frame)
{
    if (frame == NULL || address == ZDT_BROADCAST_ADDRESS ||
        !ZDTProtocol_IsQueryCommand((uint8_t)command))
        return ZDT_ERROR_ARGUMENT;

    frame->data[0] = address;
    frame->data[1] = (uint8_t)command;
    frame->data[2] = ZDT_FRAME_END;
    frame->size = 3u;
    return ZDT_OK;
}

uint8_t ZDTProtocol_ResponseSize(uint8_t command)
{
    switch (command)
    {
    case ZDT_CMD_QUERY_SPEED:
        return 6u;
    case ZDT_CMD_QUERY_POSITION:
        return 8u;
    case ZDT_CMD_QUERY_STATUS:
    case ZDT_CMD_CLEAR_POSITION:
    case ZDT_CMD_CLEAR_PROTECTION:
    case ZDT_CMD_ENABLE:
    case ZDT_CMD_VELOCITY:
    case ZDT_CMD_POSITION:
    case ZDT_CMD_STOP:
    case ZDT_CMD_SYNC:
    case 0x00u:
        return 4u;
    default:
        return 0u;
    }
}

bool ZDTProtocol_IsQueryCommand(uint8_t command)
{
    return (command == ZDT_CMD_QUERY_SPEED) ||
           (command == ZDT_CMD_QUERY_POSITION) ||
           (command == ZDT_CMD_QUERY_STATUS);
}

static bool zdt_motor_ready(const ZDT_Motor_t *motor)
{
    return motor != NULL && motor->initialized && motor->bus != NULL && motor->bus->initialized;
}

static void zdt_motor_accept_event(ZDT_Motor_t *motor, const ZDT_Event_t *event)
{
    if (!zdt_motor_ready(motor) || event == NULL || event->address != motor->address)
        return;

    switch (event->type)
    {
    case ZDT_EVENT_ACK:
        motor->status.last_ack_command = event->command;
        motor->status.last_ack_status = event->status;
        motor->status.ack_valid = true;
        motor->status.online = true;
        motor->status.last_update_ms = event->timestamp_ms;
        motor->response_count++;
        if (event->status != 0x02u)
            motor->error_count++;
        break;

    case ZDT_EVENT_POSITION_REACHED:
        motor->status.position_reached = true;
        motor->status.online = true;
        motor->status.last_update_ms = event->timestamp_ms;
        motor->response_count++;
        break;

    case ZDT_EVENT_ACTUAL_SPEED:
        motor->status.actual_speed_rpm = (int16_t)event->value;
        motor->status.speed_valid = true;
        motor->status.online = true;
        motor->status.last_update_ms = event->timestamp_ms;
        motor->response_count++;
        break;

    case ZDT_EVENT_ACTUAL_POSITION:
        motor->status.actual_position = event->value;
        motor->status.position_valid = true;
        motor->status.online = true;
        motor->status.last_update_ms = event->timestamp_ms;
        motor->response_count++;
        break;

    case ZDT_EVENT_MOTOR_STATUS:
        motor->status.raw_status = (uint8_t)event->value;
        motor->status.enabled = (event->value & 0x01) != 0;
        motor->status.position_reached = (event->value & 0x02) != 0;
        motor->status.stalled = (event->value & 0x04) != 0;
        motor->status.stall_protected = (event->value & 0x08) != 0;
        motor->status.status_valid = true;
        motor->status.online = true;
        motor->status.last_update_ms = event->timestamp_ms;
        motor->response_count++;
        break;

    case ZDT_EVENT_DRIVER_ERROR:
    case ZDT_EVENT_INVALID_FRAME:
    case ZDT_EVENT_TX_ERROR:
        motor->error_count++;
        break;

    case ZDT_EVENT_QUERY_TIMEOUT:
        motor->status.online = false;
        motor->error_count++;
        break;

    default:
        break;
    }
}

static ZDT_IO_Status_e zdt_bsp_uart_write(void *context, const uint8_t *data, uint16_t size)
{
    if (context == NULL || data == NULL || size == 0u)
        return ZDT_IO_ERROR;

    bsp_uart_dev_t *uart = (bsp_uart_dev_t *)context;
    if (!bsp_uart_is_tx_ready(uart))
        return ZDT_IO_BUSY;

    const bsp_status_t st = bsp_uart_send(uart, data, size, BSP_UART_TX_DMA);
    if (st == BSP_OK)
        return ZDT_IO_PENDING;
    if (st == BSP_ERR_UNSUPPORTED)
    {
        const bsp_status_t it_st = bsp_uart_send(uart, data, size, BSP_UART_TX_IT);
        if (it_st == BSP_OK)
            return ZDT_IO_PENDING;
        return (it_st == BSP_ERR_BUSY) ? ZDT_IO_BUSY : ZDT_IO_ERROR;
    }
    return (st == BSP_ERR_BUSY) ? ZDT_IO_BUSY : ZDT_IO_ERROR;
}

static uint32_t zdt_bus_now_ms(const ZDT_Bus_t *bus)
{
    return (bus->get_time_ms != NULL) ? bus->get_time_ms(bus->time_context) : bus->last_poll_ms;
}

static ZDT_Motor_t *zdt_bus_find_motor(const ZDT_Bus_t *bus, uint8_t address)
{
    for (uint8_t i = 0u; i < bus->motor_count; ++i)
    {
        if (bus->motors[i] != NULL && bus->motors[i]->address == address)
            return bus->motors[i];
    }
    return NULL;
}

static void zdt_bus_emit(ZDT_Bus_t *bus, const ZDT_Event_t *event)
{
    ZDT_Motor_t *motor = zdt_bus_find_motor(bus, event->address);
    if (motor != NULL)
        zdt_motor_accept_event(motor, event);
    if (bus->event_callback != NULL)
        bus->event_callback(bus->event_context, event);
}

static void zdt_bus_reset_parser(ZDT_Bus_t *bus)
{
    bus->rx_index = 0u;
    bus->rx_expected_size = 0u;
}

static void zdt_bus_start_potential_frame(ZDT_Bus_t *bus, uint8_t byte)
{
    if (byte != ZDT_BROADCAST_ADDRESS)
    {
        bus->rx_frame[0] = byte;
        bus->rx_index = 1u;
    }
}

static void zdt_bus_invalid_frame(ZDT_Bus_t *bus, uint8_t command)
{
    bus->invalid_frame_count++;
    const ZDT_Event_t event = {
        .type = ZDT_EVENT_INVALID_FRAME,
        .address = (bus->rx_index > 0u) ? bus->rx_frame[0] : 0u,
        .command = command,
        .status = 0u,
        .value = 0,
        .timestamp_ms = zdt_bus_now_ms(bus),
    };
    zdt_bus_emit(bus, &event);
}

static bool zdt_decode_signed16(const uint8_t *data, int32_t *value)
{
    if (data[0] > 1u || value == NULL)
        return false;

    const uint16_t mag = (uint16_t)(((uint16_t)data[1] << 8u) | data[2]);
    if (mag > (uint16_t)INT16_MAX)
        return false;

    *value = (data[0] == 0u) ? (int32_t)mag : -(int32_t)mag;
    return true;
}

static bool zdt_decode_signed32(const uint8_t *data, int32_t *value)
{
    if (data[0] > 1u || value == NULL)
        return false;

    const uint32_t mag = ((uint32_t)data[1] << 24u) |
                         ((uint32_t)data[2] << 16u) |
                         ((uint32_t)data[3] << 8u) | data[4];
    if (data[0] == 0u)
    {
        if (mag > (uint32_t)INT32_MAX)
            return false;
        *value = (int32_t)mag;
        return true;
    }
    if (mag == 0x80000000UL)
    {
        *value = INT32_MIN;
        return true;
    }
    if (mag <= (uint32_t)INT32_MAX)
    {
        *value = -(int32_t)mag;
        return true;
    }
    return false;
}

static void zdt_complete_pending_query(ZDT_Bus_t *bus, uint8_t address, uint8_t command)
{
    if (bus->pending_query.active &&
        bus->pending_query.address == address &&
        bus->pending_query.command == command)
        bus->pending_query.active = false;
}

static void zdt_bus_accept_frame(ZDT_Bus_t *bus)
{
    const uint8_t address = bus->rx_frame[0];
    const uint8_t command = bus->rx_frame[1];
    const uint8_t size = bus->rx_expected_size;
    if (size < 4u || bus->rx_frame[size - 1u] != ZDT_FRAME_END)
    {
        zdt_bus_invalid_frame(bus, command);
        return;
    }

    ZDT_Event_t event = {
        .type = ZDT_EVENT_ACK,
        .address = address,
        .command = command,
        .status = bus->rx_frame[2],
        .value = 0,
        .timestamp_ms = zdt_bus_now_ms(bus),
    };

    if (command == ZDT_RESPONSE_ERROR_COMMAND && bus->rx_frame[2] == ZDT_RESPONSE_ERROR_STATUS)
    {
        event.type = ZDT_EVENT_DRIVER_ERROR;
        if (bus->pending_query.active && bus->pending_query.address == address)
            bus->pending_query.active = false;
    }
    else if (command == ZDT_CMD_POSITION && bus->rx_frame[2] == ZDT_RESPONSE_REACHED)
    {
        event.type = ZDT_EVENT_POSITION_REACHED;
    }
    else if (command == ZDT_CMD_QUERY_SPEED)
    {
        if (!zdt_decode_signed16(&bus->rx_frame[2], &event.value))
        {
            zdt_bus_invalid_frame(bus, command);
            return;
        }
        event.type = ZDT_EVENT_ACTUAL_SPEED;
        zdt_complete_pending_query(bus, address, command);
    }
    else if (command == ZDT_CMD_QUERY_POSITION)
    {
        if (!zdt_decode_signed32(&bus->rx_frame[2], &event.value))
        {
            zdt_bus_invalid_frame(bus, command);
            return;
        }
        event.type = ZDT_EVENT_ACTUAL_POSITION;
        zdt_complete_pending_query(bus, address, command);
    }
    else if (command == ZDT_CMD_QUERY_STATUS)
    {
        event.type = ZDT_EVENT_MOTOR_STATUS;
        event.value = bus->rx_frame[2];
        zdt_complete_pending_query(bus, address, command);
    }

    bus->valid_frame_count++;
    zdt_bus_emit(bus, &event);
}

static void zdt_bus_consume_byte(ZDT_Bus_t *bus, uint8_t byte)
{
    if (bus->rx_index == 0u)
    {
        zdt_bus_start_potential_frame(bus, byte);
        return;
    }

    if (bus->rx_index >= (uint8_t)sizeof(bus->rx_frame))
    {
        zdt_bus_invalid_frame(bus, 0u);
        zdt_bus_reset_parser(bus);
        zdt_bus_start_potential_frame(bus, byte);
        return;
    }

    bus->rx_frame[bus->rx_index++] = byte;
    if (bus->rx_index == 2u)
    {
        bus->rx_expected_size = ZDTProtocol_ResponseSize(byte);
        if (bus->rx_expected_size == 0u)
        {
            zdt_bus_invalid_frame(bus, byte);
            zdt_bus_reset_parser(bus);
            zdt_bus_start_potential_frame(bus, byte);
        }
        return;
    }

    if (bus->rx_expected_size != 0u && bus->rx_index >= bus->rx_expected_size)
    {
        const uint8_t last_byte = byte;
        zdt_bus_accept_frame(bus);
        zdt_bus_reset_parser(bus);
        if (last_byte != ZDT_FRAME_END)
            zdt_bus_start_potential_frame(bus, last_byte);
    }
}

/* bsp_uart 无 TX 完成回调，发送前与 Poll 时同步硬件就绪位即可释放 tx_busy。 */
static void zdt_bus_sync_bsp_tx_ready(ZDT_Bus_t *bus)
{
    if (bus->tx_busy && bus->bsp_uart != NULL && bsp_uart_is_tx_ready(bus->bsp_uart))
        bus->tx_busy = false;
}

ZDT_Result_e ZDTBus_Register(ZDT_Bus_t *bus, const ZDT_BusConfig_t *config)
{
    if (bus == NULL || config == NULL)
        return ZDT_ERROR_ARGUMENT;
    if (config->protocol != ZDT_PROTOCOL_X42S_X_FIRMWARE)
        return ZDT_ERROR_UNSUPPORTED_PROTOCOL;

    ZDT_Transport_t transport = {0};
    if (config->port_kind == ZDT_PORT_CUSTOM)
    {
        if (config->custom_write == NULL)
            return ZDT_ERROR_ARGUMENT;
        transport.write = config->custom_write;
        transport.write_context = config->custom_write_context;
    }
    else if (config->port_kind == ZDT_PORT_BSP_UART)
    {
        if (config->port_handle == NULL)
            return ZDT_ERROR_ARGUMENT;
        transport.write = zdt_bsp_uart_write;
        transport.write_context = config->port_handle;
    }
    else
    {
        return ZDT_ERROR_UNSUPPORTED_PLATFORM;
    }

    memset(bus, 0, sizeof(*bus));
    bus->transport = transport;
    bus->protocol = config->protocol;
    bus->get_time_ms = config->get_time_ms;
    bus->time_context = config->time_context;
    bus->event_callback = config->event_callback;
    bus->event_context = config->event_context;
    bus->response_timeout_ms =
        (config->response_timeout_ms != 0u) ? config->response_timeout_ms : ZDT_DEFAULT_TIMEOUT_MS;
    if (config->port_kind == ZDT_PORT_BSP_UART)
        bus->bsp_uart = (bsp_uart_dev_t *)config->port_handle;
    bus->initialized = true;
    return ZDT_OK;
}

static uint32_t zdt_bsp_time_ms(void *ctx)
{
    (void)ctx;
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

static void zdt_bsp_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    ZDTBus_FeedRx((ZDT_Bus_t *)ctx, data, len);
}

ZDT_Result_e ZDTBus_InitWithBspUart(ZDT_Bus_t *bus, bsp_uart_port_t port, uint32_t baudrate,
                                    uint32_t response_timeout_ms)
{
    if (bus == NULL)
        return ZDT_ERROR_ARGUMENT;

    const bsp_uart_cfg_t ucfg = {
        .port = port,
        .baudrate = (baudrate != 0u) ? baudrate : ZDT_BSP_UART_DEFAULT_BAUDRATE,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 64u,
        .rx_cb = zdt_bsp_uart_rx_cb,
        .ctx = bus,
    };
    bsp_uart_dev_t *uart = bsp_uart_open(&ucfg);
    if (uart == NULL)
        return ZDT_ERROR_IO;

    const ZDT_BusConfig_t bcfg = {
        .port_kind = ZDT_PORT_BSP_UART,
        .protocol = ZDT_PROTOCOL_X42S_X_FIRMWARE,
        .port_handle = uart,
        .get_time_ms = zdt_bsp_time_ms,
        .response_timeout_ms = response_timeout_ms,
    };
    return ZDTBus_Register(bus, &bcfg);
}

ZDT_Result_e ZDTBus_AttachMotor(ZDT_Bus_t *bus, ZDT_Motor_t *motor)
{
    if (bus == NULL || motor == NULL || !bus->initialized ||
        motor->address == ZDT_BROADCAST_ADDRESS)
        return ZDT_ERROR_ARGUMENT;
    if (zdt_bus_find_motor(bus, motor->address) != NULL)
        return ZDT_ERROR_DUPLICATE_ADDRESS;
    if (bus->motor_count >= ZDT_MAX_MOTORS)
        return ZDT_ERROR_NO_SLOT;

    bus->motors[bus->motor_count++] = motor;
    return ZDT_OK;
}

ZDT_Result_e ZDTBus_SendFrame(ZDT_Bus_t *bus, const ZDT_Frame_t *frame)
{
    if (bus == NULL || !bus->initialized)
        return ZDT_ERROR_NOT_INITIALIZED;
    if (frame == NULL || frame->size == 0u || frame->size > (uint8_t)sizeof(frame->data))
        return ZDT_ERROR_ARGUMENT;

    zdt_bus_sync_bsp_tx_ready(bus);
    if (bus->tx_busy)
        return ZDT_BUSY;

    memcpy(bus->tx_frame, frame->data, frame->size);
    bus->tx_size = frame->size;
    bus->tx_busy = true;

    const ZDT_IO_Status_e st =
        bus->transport.write(bus->transport.write_context, bus->tx_frame, bus->tx_size);
    switch (st)
    {
    case ZDT_IO_OK:
        bus->tx_busy = false;
        return ZDT_OK;
    case ZDT_IO_PENDING:
        return ZDT_PENDING;
    case ZDT_IO_BUSY:
        bus->tx_busy = false;
        return ZDT_BUSY;
    default:
        bus->tx_busy = false;
        bus->tx_error_count++;
        return ZDT_ERROR_IO;
    }
}

ZDT_Result_e ZDTBus_Request(ZDT_Bus_t *bus, uint8_t address, ZDT_Command_e command)
{
    if (bus == NULL || !bus->initialized)
        return ZDT_ERROR_NOT_INITIALIZED;
    if (bus->pending_query.active)
        return ZDT_BUSY;

    ZDT_Frame_t frame;
    ZDT_Result_e res = ZDTProtocol_BuildQuery(address, command, &frame);
    if (res != ZDT_OK)
        return res;

    res = ZDTBus_SendFrame(bus, &frame);
    if (res == ZDT_OK || res == ZDT_PENDING)
    {
        bus->pending_query.active = true;
        bus->pending_query.address = address;
        bus->pending_query.command = (uint8_t)command;
        bus->pending_query.started_ms = zdt_bus_now_ms(bus);
    }
    return res;
}

ZDT_Result_e ZDTBus_TriggerSync(ZDT_Bus_t *bus)
{
    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildSync(ZDT_BROADCAST_ADDRESS, &frame);
    return (res == ZDT_OK) ? ZDTBus_SendFrame(bus, &frame) : res;
}

ZDT_Result_e ZDTBus_StopAll(ZDT_Bus_t *bus)
{
    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildStop(ZDT_BROADCAST_ADDRESS, false, &frame);
    return (res == ZDT_OK) ? ZDTBus_SendFrame(bus, &frame) : res;
}

void ZDTBus_FeedRx(ZDT_Bus_t *bus, const uint8_t *data, uint16_t size)
{
    if (bus == NULL || !bus->initialized || data == NULL || size == 0u)
        return;

    bus->received_byte_count += size;
    for (uint16_t i = 0u; i < size; ++i)
        zdt_bus_consume_byte(bus, data[i]);
}

void ZDTBus_OnTxComplete(ZDT_Bus_t *bus)
{
    if (bus != NULL && bus->initialized)
        bus->tx_busy = false;
}

void ZDTBus_OnTxError(ZDT_Bus_t *bus)
{
    if (bus == NULL || !bus->initialized)
        return;

    bus->tx_busy = false;
    bus->tx_error_count++;

    const uint8_t addr = bus->pending_query.active ? bus->pending_query.address : 0u;
    const uint8_t cmd = bus->pending_query.active ? bus->pending_query.command : 0u;
    bus->pending_query.active = false;

    const ZDT_Event_t event = {
        .type = ZDT_EVENT_TX_ERROR,
        .address = addr,
        .command = cmd,
        .status = 0u,
        .value = 0,
        .timestamp_ms = zdt_bus_now_ms(bus),
    };
    zdt_bus_emit(bus, &event);
}

void ZDTBus_Poll(ZDT_Bus_t *bus, uint32_t now_ms)
{
    if (bus == NULL || !bus->initialized)
        return;

    zdt_bus_sync_bsp_tx_ready(bus);
    bus->last_poll_ms = now_ms;
    if (!bus->pending_query.active ||
        (uint32_t)(now_ms - bus->pending_query.started_ms) <= bus->response_timeout_ms)
        return;

    const ZDT_Event_t event = {
        .type = ZDT_EVENT_QUERY_TIMEOUT,
        .address = bus->pending_query.address,
        .command = bus->pending_query.command,
        .status = 0u,
        .value = 0,
        .timestamp_ms = now_ms,
    };
    bus->pending_query.active = false;
    bus->timeout_count++;
    zdt_bus_emit(bus, &event);
}

static ZDT_Result_e zdt_motor_send(ZDT_Motor_t *motor, const ZDT_Frame_t *frame)
{
    return zdt_motor_ready(motor) ? ZDTBus_SendFrame(motor->bus, frame) : ZDT_ERROR_NOT_INITIALIZED;
}

static ZDT_Result_e zdt_motor_position_cmd(ZDT_Motor_t *motor, int32_t position, uint16_t rpm,
                                           uint16_t accel, uint16_t decel, bool absolute, bool sync)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;
    if (motor->invert_direction)
    {
        if (position == INT32_MIN)
            return ZDT_ERROR_ARGUMENT;
        position = -position;
    }

    ZDT_Frame_t frame;
    ZDT_Result_e res = ZDTProtocol_BuildPosition(motor->address, position, rpm, accel, decel,
                                                 absolute, sync, &frame);
    if (res != ZDT_OK)
        return res;

    res = zdt_motor_send(motor, &frame);
    if (res == ZDT_OK || res == ZDT_PENDING)
        motor->status.position_reached = false;
    return res;
}

ZDT_Result_e ZDTMotor_Register(ZDT_Motor_t *motor, ZDT_Bus_t *bus, const ZDT_MotorConfig_t *config)
{
    if (motor == NULL || bus == NULL || config == NULL || !bus->initialized ||
        config->address == ZDT_BROADCAST_ADDRESS)
        return ZDT_ERROR_ARGUMENT;

    memset(motor, 0, sizeof(*motor));
    motor->bus = bus;
    motor->address = config->address;
    motor->invert_direction = config->invert_direction;

    const ZDT_Result_e res = ZDTBus_AttachMotor(bus, motor);
    if (res != ZDT_OK)
    {
        memset(motor, 0, sizeof(*motor));
        return res;
    }

    motor->initialized = true;
    return ZDT_OK;
}

ZDT_Result_e ZDTMotor_Enable(ZDT_Motor_t *motor, bool enable, bool sync)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;

    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildEnable(motor->address, enable, sync, &frame);
    return (res == ZDT_OK) ? zdt_motor_send(motor, &frame) : res;
}

ZDT_Result_e ZDTMotor_SetVelocity(ZDT_Motor_t *motor, int16_t rpm, uint16_t acceleration_rpm_s,
                                  bool sync)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;

    const int32_t adj = motor->invert_direction ? -(int32_t)rpm : (int32_t)rpm;
    if (adj < INT16_MIN || adj > INT16_MAX)
        return ZDT_ERROR_ARGUMENT;

    ZDT_Frame_t frame;
    const ZDT_Result_e res =
        ZDTProtocol_BuildVelocity(motor->address, (int16_t)adj, acceleration_rpm_s, sync, &frame);
    return (res == ZDT_OK) ? zdt_motor_send(motor, &frame) : res;
}

ZDT_Result_e ZDTMotor_MoveRelative(ZDT_Motor_t *motor, int32_t position, uint16_t rpm,
                                   uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                   bool sync)
{
    return zdt_motor_position_cmd(motor, position, rpm, acceleration_rpm_s, deceleration_rpm_s,
                                  false, sync);
}

ZDT_Result_e ZDTMotor_MoveAbsolute(ZDT_Motor_t *motor, int32_t position, uint16_t rpm,
                                   uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                   bool sync)
{
    return zdt_motor_position_cmd(motor, position, rpm, acceleration_rpm_s, deceleration_rpm_s,
                                  true, sync);
}

ZDT_Result_e ZDTMotor_Stop(ZDT_Motor_t *motor, bool sync)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;

    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildStop(motor->address, sync, &frame);
    return (res == ZDT_OK) ? zdt_motor_send(motor, &frame) : res;
}

ZDT_Result_e ZDTMotor_ClearPosition(ZDT_Motor_t *motor)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;

    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildClearPosition(motor->address, &frame);
    return (res == ZDT_OK) ? zdt_motor_send(motor, &frame) : res;
}

ZDT_Result_e ZDTMotor_ClearProtection(ZDT_Motor_t *motor)
{
    if (!zdt_motor_ready(motor))
        return ZDT_ERROR_NOT_INITIALIZED;

    ZDT_Frame_t frame;
    const ZDT_Result_e res = ZDTProtocol_BuildClearProtection(motor->address, &frame);
    return (res == ZDT_OK) ? zdt_motor_send(motor, &frame) : res;
}

ZDT_Result_e ZDTMotor_RequestActualSpeed(ZDT_Motor_t *motor)
{
    return zdt_motor_ready(motor)
               ? ZDTBus_Request(motor->bus, motor->address, ZDT_CMD_QUERY_SPEED)
               : ZDT_ERROR_NOT_INITIALIZED;
}

ZDT_Result_e ZDTMotor_RequestActualPosition(ZDT_Motor_t *motor)
{
    return zdt_motor_ready(motor)
               ? ZDTBus_Request(motor->bus, motor->address, ZDT_CMD_QUERY_POSITION)
               : ZDT_ERROR_NOT_INITIALIZED;
}

ZDT_Result_e ZDTMotor_RequestStatus(ZDT_Motor_t *motor)
{
    return zdt_motor_ready(motor)
               ? ZDTBus_Request(motor->bus, motor->address, ZDT_CMD_QUERY_STATUS)
               : ZDT_ERROR_NOT_INITIALIZED;
}

bool ZDTMotor_GetStatus(const ZDT_Motor_t *motor, ZDT_MotorStatus_t *status)
{
    if (!zdt_motor_ready(motor) || status == NULL)
        return false;

    ZDT_LOCK();
    *status = motor->status;
    ZDT_UNLOCK();
    return true;
}

bool ZDTMotor_IsFresh(const ZDT_Motor_t *motor, uint32_t now_ms, uint32_t max_age_ms)
{
    if (!zdt_motor_ready(motor))
        return false;

    ZDT_LOCK();
    const bool online = motor->status.online;
    const uint32_t last_ms = motor->status.last_update_ms;
    ZDT_UNLOCK();

    return online && ((uint32_t)(now_ms - last_ms) <= max_age_ms);
}
