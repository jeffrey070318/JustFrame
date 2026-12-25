/**
 * @file zdt_motor.hpp
 * @brief 张大头 ZDT X42S 闭环步进电机驱动（新 X 固件串口协议编码、总线流式解析、多机管理与 bsp_uart 适配）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_uart.h"

namespace jf {

/* 容量与协议常量：帧尾固定 0x6B，广播地址 0，X 固件速度上限 3000 RPM。 */
#ifdef ZDT_MAX_MOTORS
inline constexpr uint8_t kZdtMaxMotors = static_cast<uint8_t>(ZDT_MAX_MOTORS);
#else
inline constexpr uint8_t kZdtMaxMotors = 4u;
#endif

#ifdef ZDT_RX_FRAME_CAPACITY
inline constexpr uint8_t kZdtRxFrameCapacity = static_cast<uint8_t>(ZDT_RX_FRAME_CAPACITY);
#else
inline constexpr uint8_t kZdtRxFrameCapacity = 40u;
#endif

#ifdef ZDT_DEFAULT_TIMEOUT_MS
inline constexpr uint32_t kZdtDefaultTimeoutMs = static_cast<uint32_t>(ZDT_DEFAULT_TIMEOUT_MS);
#else
inline constexpr uint32_t kZdtDefaultTimeoutMs = 20u;
#endif

#ifdef ZDT_BSP_UART_DEFAULT_BAUDRATE
inline constexpr uint32_t kZdtBspUartDefaultBaudrate =
    static_cast<uint32_t>(ZDT_BSP_UART_DEFAULT_BAUDRATE);
#else
inline constexpr uint32_t kZdtBspUartDefaultBaudrate = 115200u;
#endif

inline constexpr uint8_t kZdtFrameEnd = 0x6Bu;
inline constexpr uint8_t kZdtBroadcastAddress = 0u;
inline constexpr uint16_t kZdtXMaxSpeedRpm = 3000u;
inline constexpr uint8_t kZdtXMaxFrameSize = 20u;

enum class ZdtResult : uint8_t {
    Ok = 0u,
    Pending,
    Busy,
    ErrorArgument,
    ErrorNotInitialized,
    ErrorUnsupportedPlatform,
    ErrorUnsupportedProtocol,
    ErrorIo,
    ErrorTimeout,
    ErrorFrame,
    ErrorNoSlot,
    ErrorDuplicateAddress
};

enum class ZdtProtocol : uint8_t {
    X42sXFirmware = 0u
};

enum class ZdtPortKind : uint8_t {
    Custom = 0u,
    BspUart = 1u
};

enum class ZdtIoStatus : uint8_t {
    Ok = 0u,
    Pending,
    Busy,
    Error
};

enum class ZdtCommand : uint8_t {
    ClearPosition = 0x0Au,
    ClearProtection = 0x0Eu,
    QuerySpeed = 0x35u,
    QueryPosition = 0x36u,
    QueryStatus = 0x3Au,
    Enable = 0xF3u,
    Velocity = 0xF6u,
    Position = 0xFDu,
    Stop = 0xFEu,
    Sync = 0xFFu
};

enum class ZdtEventType : uint8_t {
    Ack = 0u,
    PositionReached,
    ActualSpeed,
    ActualPosition,
    MotorStatus,
    DriverError,
    QueryTimeout,
    InvalidFrame,
    TxError
};

struct ZdtFrame {
    uint8_t data[kZdtXMaxFrameSize]{};
    uint8_t size{0u};
};

struct ZdtEvent {
    ZdtEventType type{ZdtEventType::Ack};
    uint8_t address{0u};
    uint8_t command{0u};
    uint8_t status{0u};
    int32_t value{0};
    uint32_t timestamp_ms{0u};
};

using ZdtWriteFn = ZdtIoStatus (*)(void *context, const uint8_t *data, uint16_t size);
using ZdtGetTimeMsFn = uint32_t (*)(void *context);
using ZdtEventFn = void (*)(void *context, const ZdtEvent *event);

struct ZdtBusConfig {
    ZdtPortKind port_kind{ZdtPortKind::Custom};
    ZdtProtocol protocol{ZdtProtocol::X42sXFirmware};
    void *port_handle{nullptr};
    ZdtWriteFn custom_write{nullptr};
    void *custom_write_context{nullptr};
    ZdtGetTimeMsFn get_time_ms{nullptr};
    void *time_context{nullptr};
    ZdtEventFn event_callback{nullptr};
    void *event_context{nullptr};
    uint32_t response_timeout_ms{0u};
};

struct ZdtMotorConfig {
    uint8_t address{1u};
    bool invert_direction{false};
};

struct ZdtMotorStatus {
    int16_t actual_speed_rpm{0};
    int32_t actual_position{0};
    uint8_t raw_status{0u};
    uint8_t last_ack_command{0u};
    uint8_t last_ack_status{0u};
    uint32_t last_update_ms{0u};
    bool speed_valid{false};
    bool position_valid{false};
    bool status_valid{false};
    bool ack_valid{false};
    bool enabled{false};
    bool position_reached{false};
    bool stalled{false};
    bool stall_protected{false};
    bool online{false};
};

/* 协议帧编码与响应帧长查询工具（无硬件依赖）。 */
struct ZdtCodec {
    static ZdtResult BuildEnable(uint8_t address, bool enable, bool sync, ZdtFrame &frame) noexcept;
    static ZdtResult BuildVelocity(uint8_t address, int16_t rpm, uint16_t acceleration_rpm_s,
                                   bool sync, ZdtFrame &frame) noexcept;
    static ZdtResult BuildPosition(uint8_t address, int32_t position, uint16_t rpm,
                                   uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                   bool absolute, bool sync, ZdtFrame &frame) noexcept;
    static ZdtResult BuildStop(uint8_t address, bool sync, ZdtFrame &frame) noexcept;
    static ZdtResult BuildSync(uint8_t address, ZdtFrame &frame) noexcept;
    static ZdtResult BuildClearPosition(uint8_t address, ZdtFrame &frame) noexcept;
    static ZdtResult BuildClearProtection(uint8_t address, ZdtFrame &frame) noexcept;
    static ZdtResult BuildQuery(uint8_t address, ZdtCommand command, ZdtFrame &frame) noexcept;
    static uint8_t ResponseSize(uint8_t command) noexcept;
    static bool IsQueryCommand(uint8_t command) noexcept;
};

class ZdtMotor;

class ZdtBus {
public:
    ZdtBus() noexcept = default;
    ZdtBus(const ZdtBus &) = delete;
    ZdtBus &operator=(const ZdtBus &) = delete;

    ZdtResult Register(const ZdtBusConfig &config) noexcept;
    ZdtResult InitWithBspUart(bsp_uart_port_t port, uint32_t baudrate = 0u,
                              uint32_t response_timeout_ms = 0u) noexcept;
    ZdtResult AttachMotor(ZdtMotor &motor) noexcept;
    ZdtResult SendFrame(const ZdtFrame &frame) noexcept;
    ZdtResult Request(uint8_t address, ZdtCommand command) noexcept;
    ZdtResult TriggerSync() noexcept;
    ZdtResult StopAll() noexcept;
    void FeedRx(const uint8_t *data, uint16_t size) noexcept;
    void OnTxComplete() noexcept;
    void OnTxError() noexcept;
    void Poll(uint32_t now_ms) noexcept;

    bool Initialized() const noexcept { return initialized_; }
    uint32_t ReceivedByteCount() const noexcept { return received_byte_count_; }
    uint32_t ValidFrameCount() const noexcept { return valid_frame_count_; }
    uint32_t InvalidFrameCount() const noexcept { return invalid_frame_count_; }
    uint32_t TimeoutCount() const noexcept { return timeout_count_; }
    uint32_t TxErrorCount() const noexcept { return tx_error_count_; }

private:
    struct Transport {
        ZdtWriteFn write{nullptr};
        void *write_context{nullptr};
    };

    struct PendingQuery {
        bool active{false};
        uint8_t address{0u};
        uint8_t command{0u};
        uint32_t started_ms{0u};
    };

    static ZdtIoStatus BspUartWriteThunk(void *context, const uint8_t *data,
                                         uint16_t size) noexcept;
    static uint32_t BspTimeMsThunk(void *context) noexcept;
    static void BspUartRxThunk(const uint8_t *data, uint16_t len, void *context) noexcept;

    uint32_t NowMs() const noexcept;
    ZdtMotor *FindMotor(uint8_t address) const noexcept;
    void Emit(const ZdtEvent &event) noexcept;
    void ResetParser() noexcept;
    void StartPotentialFrame(uint8_t byte) noexcept;
    void ReportInvalidFrame(uint8_t command) noexcept;
    void CompletePendingQuery(uint8_t address, uint8_t command) noexcept;
    void AcceptFrame() noexcept;
    void ConsumeByte(uint8_t byte) noexcept;
    void SyncBspTxReady() noexcept;

    Transport transport_{};
    ZdtProtocol protocol_{ZdtProtocol::X42sXFirmware};
    ZdtMotor *motors_[kZdtMaxMotors]{};
    uint8_t motor_count_{0u};
    uint8_t rx_frame_[kZdtRxFrameCapacity]{};
    uint8_t rx_index_{0u};
    uint8_t rx_expected_size_{0u};
    uint8_t tx_frame_[kZdtXMaxFrameSize]{};
    uint8_t tx_size_{0u};
    volatile bool tx_busy_{false};
    PendingQuery pending_query_{};
    ZdtGetTimeMsFn get_time_ms_{nullptr};
    void *time_context_{nullptr};
    ZdtEventFn event_callback_{nullptr};
    void *event_context_{nullptr};
    uint32_t response_timeout_ms_{kZdtDefaultTimeoutMs};
    uint32_t last_poll_ms_{0u};
    uint32_t received_byte_count_{0u};
    uint32_t valid_frame_count_{0u};
    uint32_t invalid_frame_count_{0u};
    uint32_t timeout_count_{0u};
    uint32_t tx_error_count_{0u};
    bsp_uart_dev_t *bsp_uart_{nullptr};
    bool initialized_{false};
};

class ZdtMotor {
public:
    ZdtMotor() noexcept = default;
    ZdtMotor(const ZdtMotor &) = delete;
    ZdtMotor &operator=(const ZdtMotor &) = delete;

    ZdtResult Register(ZdtBus &bus, const ZdtMotorConfig &config) noexcept;
    ZdtResult Enable(bool enable, bool sync = false) noexcept;
    ZdtResult SetVelocity(int16_t rpm, uint16_t acceleration_rpm_s, bool sync = false) noexcept;
    ZdtResult MoveRelative(int32_t position, uint16_t rpm, uint16_t acceleration_rpm_s,
                           uint16_t deceleration_rpm_s, bool sync = false) noexcept;
    ZdtResult MoveAbsolute(int32_t position, uint16_t rpm, uint16_t acceleration_rpm_s,
                           uint16_t deceleration_rpm_s, bool sync = false) noexcept;
    ZdtResult Stop(bool sync = false) noexcept;
    ZdtResult ClearPosition() noexcept;
    ZdtResult ClearProtection() noexcept;
    ZdtResult RequestActualSpeed() noexcept;
    ZdtResult RequestActualPosition() noexcept;
    ZdtResult RequestStatus() noexcept;
    bool GetStatus(ZdtMotorStatus &status) const noexcept;
    bool IsFresh(uint32_t now_ms, uint32_t max_age_ms) const noexcept;

    uint8_t Address() const noexcept { return address_; }
    uint32_t ResponseCount() const noexcept { return response_count_; }
    uint32_t ErrorCount() const noexcept { return error_count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    friend class ZdtBus;

    bool Ready() const noexcept;
    void AcceptEvent(const ZdtEvent &event) noexcept;
    ZdtResult Send(const ZdtFrame &frame) noexcept;
    ZdtResult SendPositionCmd(int32_t position, uint16_t rpm, uint16_t accel, uint16_t decel,
                              bool absolute, bool sync) noexcept;

    ZdtBus *bus_{nullptr};
    ZdtMotorStatus status_{};
    uint8_t address_{0u};
    bool invert_direction_{false};
    bool initialized_{false};
    uint32_t response_count_{0u};
    uint32_t error_count_{0u};
};

} // namespace jf
