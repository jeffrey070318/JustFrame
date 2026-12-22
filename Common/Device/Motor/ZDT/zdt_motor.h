/**
 * @file zdt_motor.h
 * @brief 张大头 ZDT X42S 闭环步进电机驱动（新 X 固件串口协议编码、总线流式解析、多机管理与 bsp_uart 适配）。
 */

#ifndef ZDT_MOTOR_H
#define ZDT_MOTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 容量与协议常量：帧尾固定 0x6B，广播地址 0，X 固件速度上限 3000 RPM。 */
#ifndef ZDT_MAX_MOTORS
#define ZDT_MAX_MOTORS 4u
#endif

#ifndef ZDT_RX_FRAME_CAPACITY
#define ZDT_RX_FRAME_CAPACITY 40u
#endif

#ifndef ZDT_DEFAULT_TIMEOUT_MS
#define ZDT_DEFAULT_TIMEOUT_MS 20u
#endif

#ifndef ZDT_BSP_UART_DEFAULT_BAUDRATE
#define ZDT_BSP_UART_DEFAULT_BAUDRATE 115200u
#endif

#define ZDT_FRAME_END         0x6Bu
#define ZDT_BROADCAST_ADDRESS 0u
#define ZDT_X_MAX_SPEED_RPM   3000u
#define ZDT_X_MAX_FRAME_SIZE  20u

typedef enum
{
    ZDT_OK = 0,
    ZDT_PENDING,
    ZDT_BUSY,
    ZDT_ERROR_ARGUMENT,
    ZDT_ERROR_NOT_INITIALIZED,
    ZDT_ERROR_UNSUPPORTED_PLATFORM,
    ZDT_ERROR_UNSUPPORTED_PROTOCOL,
    ZDT_ERROR_IO,
    ZDT_ERROR_TIMEOUT,
    ZDT_ERROR_FRAME,
    ZDT_ERROR_NO_SLOT,
    ZDT_ERROR_DUPLICATE_ADDRESS,
} ZDT_Result_e;

typedef enum
{
    ZDT_PROTOCOL_X42S_X_FIRMWARE = 0,
} ZDT_Protocol_e;

typedef enum
{
    ZDT_PORT_CUSTOM = 0,
    ZDT_PORT_BSP_UART = 1,
} ZDT_PortKind_e;

typedef enum
{
    ZDT_IO_OK = 0,
    ZDT_IO_PENDING,
    ZDT_IO_BUSY,
    ZDT_IO_ERROR,
} ZDT_IO_Status_e;

typedef enum
{
    ZDT_CMD_CLEAR_POSITION = 0x0Au,
    ZDT_CMD_CLEAR_PROTECTION = 0x0Eu,
    ZDT_CMD_QUERY_SPEED = 0x35u,
    ZDT_CMD_QUERY_POSITION = 0x36u,
    ZDT_CMD_QUERY_STATUS = 0x3Au,
    ZDT_CMD_ENABLE = 0xF3u,
    ZDT_CMD_VELOCITY = 0xF6u,
    ZDT_CMD_POSITION = 0xFDu,
    ZDT_CMD_STOP = 0xFEu,
    ZDT_CMD_SYNC = 0xFFu,
} ZDT_Command_e;

typedef enum
{
    ZDT_EVENT_ACK = 0,
    ZDT_EVENT_POSITION_REACHED,
    ZDT_EVENT_ACTUAL_SPEED,
    ZDT_EVENT_ACTUAL_POSITION,
    ZDT_EVENT_MOTOR_STATUS,
    ZDT_EVENT_DRIVER_ERROR,
    ZDT_EVENT_QUERY_TIMEOUT,
    ZDT_EVENT_INVALID_FRAME,
    ZDT_EVENT_TX_ERROR,
} ZDT_EventType_e;

typedef struct
{
    uint8_t data[ZDT_X_MAX_FRAME_SIZE];
    uint8_t size;
} ZDT_Frame_t;

typedef struct
{
    ZDT_EventType_e type;
    uint8_t address;
    uint8_t command;
    uint8_t status;
    int32_t value;
    uint32_t timestamp_ms;
} ZDT_Event_t;

typedef ZDT_IO_Status_e (*ZDT_WriteFn)(void *context, const uint8_t *data, uint16_t size);
typedef uint32_t (*ZDT_GetTimeMsFn)(void *context);
typedef void (*ZDT_EventFn)(void *context, const ZDT_Event_t *event);

typedef struct
{
    ZDT_WriteFn write;
    void *write_context;
} ZDT_Transport_t;

typedef struct
{
    ZDT_PortKind_e port_kind;
    ZDT_Protocol_e protocol;
    void *port_handle;
    ZDT_WriteFn custom_write;
    void *custom_write_context;
    ZDT_GetTimeMsFn get_time_ms;
    void *time_context;
    ZDT_EventFn event_callback;
    void *event_context;
    uint32_t response_timeout_ms;
} ZDT_BusConfig_t;

typedef struct
{
    bool active;
    uint8_t address;
    uint8_t command;
    uint32_t started_ms;
} ZDT_PendingQuery_t;

struct ZDT_Motor;

typedef struct ZDT_Bus
{
    ZDT_Transport_t transport;
    ZDT_Protocol_e protocol;
    struct ZDT_Motor *motors[ZDT_MAX_MOTORS];
    uint8_t motor_count;
    uint8_t rx_frame[ZDT_RX_FRAME_CAPACITY];
    uint8_t rx_index;
    uint8_t rx_expected_size;
    uint8_t tx_frame[ZDT_X_MAX_FRAME_SIZE];
    uint8_t tx_size;
    volatile bool tx_busy;
    ZDT_PendingQuery_t pending_query;
    ZDT_GetTimeMsFn get_time_ms;
    void *time_context;
    ZDT_EventFn event_callback;
    void *event_context;
    uint32_t response_timeout_ms;
    uint32_t last_poll_ms;
    uint32_t received_byte_count;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t timeout_count;
    uint32_t tx_error_count;
    bsp_uart_dev_t *bsp_uart;
    bool initialized;
} ZDT_Bus_t;

typedef struct
{
    uint8_t address;
    bool invert_direction;
} ZDT_MotorConfig_t;

typedef struct
{
    int16_t actual_speed_rpm;
    int32_t actual_position;
    uint8_t raw_status;
    uint8_t last_ack_command;
    uint8_t last_ack_status;
    uint32_t last_update_ms;
    bool speed_valid;
    bool position_valid;
    bool status_valid;
    bool ack_valid;
    bool enabled;
    bool position_reached;
    bool stalled;
    bool stall_protected;
    bool online;
} ZDT_MotorStatus_t;

typedef struct ZDT_Motor
{
    ZDT_Bus_t *bus;
    ZDT_MotorStatus_t status;
    uint8_t address;
    bool invert_direction;
    bool initialized;
    uint32_t response_count;
    uint32_t error_count;
} ZDT_Motor_t;

/* 协议帧编码与响应帧长查询接口。 */
ZDT_Result_e ZDTProtocol_BuildEnable(uint8_t address, bool enable, bool sync, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildVelocity(uint8_t address, int16_t rpm, uint16_t acceleration_rpm_s,
                                       bool sync, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildPosition(uint8_t address, int32_t position, uint16_t rpm,
                                       uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                       bool absolute, bool sync, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildStop(uint8_t address, bool sync, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildSync(uint8_t address, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildClearPosition(uint8_t address, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildClearProtection(uint8_t address, ZDT_Frame_t *frame);
ZDT_Result_e ZDTProtocol_BuildQuery(uint8_t address, ZDT_Command_e command, ZDT_Frame_t *frame);
uint8_t ZDTProtocol_ResponseSize(uint8_t command);
bool ZDTProtocol_IsQueryCommand(uint8_t command);

/* 总线注册、收发解析、超时轮询及 JustFrame bsp_uart 一键绑定。 */
ZDT_Result_e ZDTBus_Register(ZDT_Bus_t *bus, const ZDT_BusConfig_t *config);
ZDT_Result_e ZDTBus_InitWithBspUart(ZDT_Bus_t *bus, bsp_uart_port_t port, uint32_t baudrate,
                                    uint32_t response_timeout_ms);
ZDT_Result_e ZDTBus_AttachMotor(ZDT_Bus_t *bus, ZDT_Motor_t *motor);
ZDT_Result_e ZDTBus_SendFrame(ZDT_Bus_t *bus, const ZDT_Frame_t *frame);
ZDT_Result_e ZDTBus_Request(ZDT_Bus_t *bus, uint8_t address, ZDT_Command_e command);
ZDT_Result_e ZDTBus_TriggerSync(ZDT_Bus_t *bus);
ZDT_Result_e ZDTBus_StopAll(ZDT_Bus_t *bus);
void ZDTBus_FeedRx(ZDT_Bus_t *bus, const uint8_t *data, uint16_t size);
void ZDTBus_OnTxComplete(ZDT_Bus_t *bus);
void ZDTBus_OnTxError(ZDT_Bus_t *bus);
void ZDTBus_Poll(ZDT_Bus_t *bus, uint32_t now_ms);

/* 电机单机控制、异步查询与缓存状态读取。 */
ZDT_Result_e ZDTMotor_Register(ZDT_Motor_t *motor, ZDT_Bus_t *bus, const ZDT_MotorConfig_t *config);
ZDT_Result_e ZDTMotor_Enable(ZDT_Motor_t *motor, bool enable, bool sync);
ZDT_Result_e ZDTMotor_SetVelocity(ZDT_Motor_t *motor, int16_t rpm, uint16_t acceleration_rpm_s,
                                  bool sync);
ZDT_Result_e ZDTMotor_MoveRelative(ZDT_Motor_t *motor, int32_t position, uint16_t rpm,
                                   uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                   bool sync);
ZDT_Result_e ZDTMotor_MoveAbsolute(ZDT_Motor_t *motor, int32_t position, uint16_t rpm,
                                   uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                   bool sync);
ZDT_Result_e ZDTMotor_Stop(ZDT_Motor_t *motor, bool sync);
ZDT_Result_e ZDTMotor_ClearPosition(ZDT_Motor_t *motor);
ZDT_Result_e ZDTMotor_ClearProtection(ZDT_Motor_t *motor);
ZDT_Result_e ZDTMotor_RequestActualSpeed(ZDT_Motor_t *motor);
ZDT_Result_e ZDTMotor_RequestActualPosition(ZDT_Motor_t *motor);
ZDT_Result_e ZDTMotor_RequestStatus(ZDT_Motor_t *motor);
bool ZDTMotor_GetStatus(const ZDT_Motor_t *motor, ZDT_MotorStatus_t *status);
bool ZDTMotor_IsFresh(const ZDT_Motor_t *motor, uint32_t now_ms, uint32_t max_age_ms);


#ifdef __cplusplus
}
#endif

#endif
