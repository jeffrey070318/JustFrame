/**
 * @file zdt_motor.cpp
 * @brief 张大头 ZDT X42S 新 X 固件协议编码、串口总线解析、异步发送保护与单机控制实现。
 */

#include "zdt_motor.hpp"
#include <climits>
#include <cstring>
#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_ZDT_LOCK()   taskENTER_CRITICAL()
#define JF_ZDT_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_ZDT_LOCK()   ((void)0)
#define JF_ZDT_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr uint8_t kZdtResponseErrorCommand = 0x00u;
inline constexpr uint8_t kZdtResponseReached = 0x9Fu;
inline constexpr uint8_t kZdtResponseErrorStatus = 0xEEu;

inline bool AddressValid(uint8_t address, bool allow_broadcast) noexcept {
    return (address != kZdtBroadcastAddress) || allow_broadcast;
}

inline uint32_t Magnitude32(int32_t value) noexcept {
    return (value >= 0) ? static_cast<uint32_t>(value)
                        : static_cast<uint32_t>(-static_cast<int64_t>(value));
}

inline uint16_t Magnitude16(int16_t value) noexcept {
    return (value >= 0) ? static_cast<uint16_t>(value)
                        : static_cast<uint16_t>(-static_cast<int32_t>(value));
}

inline void WriteU16Be(uint8_t *target, uint16_t value) noexcept {
    target[0] = static_cast<uint8_t>(value >> 8u);
    target[1] = static_cast<uint8_t>(value);
}

inline void WriteU32Be(uint8_t *target, uint32_t value) noexcept {
    target[0] = static_cast<uint8_t>(value >> 24u);
    target[1] = static_cast<uint8_t>(value >> 16u);
    target[2] = static_cast<uint8_t>(value >> 8u);
    target[3] = static_cast<uint8_t>(value);
}

bool DecodeSigned16(const uint8_t *data, int32_t &value) noexcept {
    if (data[0] > 1u) {
        return false;
    }

    const auto mag =
        static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8u) | data[2]);
    if (mag > static_cast<uint16_t>(INT16_MAX)) {
        return false;
    }

    value = (data[0] == 0u) ? static_cast<int32_t>(mag) : -static_cast<int32_t>(mag);
    return true;
}

bool DecodeSigned32(const uint8_t *data, int32_t &value) noexcept {
    if (data[0] > 1u) {
        return false;
    }

    const uint32_t mag = (static_cast<uint32_t>(data[1]) << 24u) |
                         (static_cast<uint32_t>(data[2]) << 16u) |
                         (static_cast<uint32_t>(data[3]) << 8u) | data[4];
    if (data[0] == 0u) {
        if (mag > static_cast<uint32_t>(INT32_MAX)) {
            return false;
        }
        value = static_cast<int32_t>(mag);
        return true;
    }
    if (mag == 0x80000000u) {
        value = INT32_MIN;
        return true;
    }
    if (mag <= static_cast<uint32_t>(INT32_MAX)) {
        value = -static_cast<int32_t>(mag);
        return true;
    }
    return false;
}

} // namespace

ZdtResult ZdtCodec::BuildEnable(uint8_t address, bool enable, bool sync,
                                ZdtFrame &frame) noexcept {
    if (!AddressValid(address, true)) {
        return ZdtResult::ErrorArgument;
    }

    const uint8_t data[] = {
        address,
        static_cast<uint8_t>(ZdtCommand::Enable),
        0xABu,
        enable ? uint8_t{1u} : uint8_t{0u},
        sync ? uint8_t{1u} : uint8_t{0u},
        kZdtFrameEnd,
    };
    std::memcpy(frame.data, data, sizeof(data));
    frame.size = static_cast<uint8_t>(sizeof(data));
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildVelocity(uint8_t address, int16_t rpm, uint16_t acceleration_rpm_s,
                                  bool sync, ZdtFrame &frame) noexcept {
    const uint16_t speed = Magnitude16(rpm);
    if (speed > kZdtXMaxSpeedRpm || !AddressValid(address, true)) {
        return ZdtResult::ErrorArgument;
    }

    frame.data[0] = address;
    frame.data[1] = static_cast<uint8_t>(ZdtCommand::Velocity);
    frame.data[2] = (rpm < 0) ? 1u : 0u;
    WriteU16Be(&frame.data[3], acceleration_rpm_s);
    WriteU16Be(&frame.data[5], speed);
    frame.data[7] = sync ? 1u : 0u;
    frame.data[8] = kZdtFrameEnd;
    frame.size = 9u;
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildPosition(uint8_t address, int32_t position, uint16_t rpm,
                                  uint16_t acceleration_rpm_s, uint16_t deceleration_rpm_s,
                                  bool absolute, bool sync, ZdtFrame &frame) noexcept {
    if (rpm > kZdtXMaxSpeedRpm || !AddressValid(address, true)) {
        return ZdtResult::ErrorArgument;
    }

    frame.data[0] = address;
    frame.data[1] = static_cast<uint8_t>(ZdtCommand::Position);
    frame.data[2] = (position < 0) ? 1u : 0u;
    WriteU16Be(&frame.data[3], acceleration_rpm_s);
    WriteU16Be(&frame.data[5], deceleration_rpm_s);
    WriteU16Be(&frame.data[7], rpm);
    WriteU32Be(&frame.data[9], Magnitude32(position));
    frame.data[13] = absolute ? 1u : 0u;
    frame.data[14] = sync ? 1u : 0u;
    frame.data[15] = kZdtFrameEnd;
    frame.size = 16u;
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildStop(uint8_t address, bool sync, ZdtFrame &frame) noexcept {
    if (!AddressValid(address, true)) {
        return ZdtResult::ErrorArgument;
    }

    const uint8_t data[] = {
        address,
        static_cast<uint8_t>(ZdtCommand::Stop),
        0x98u,
        sync ? uint8_t{1u} : uint8_t{0u},
        kZdtFrameEnd,
    };
    std::memcpy(frame.data, data, sizeof(data));
    frame.size = static_cast<uint8_t>(sizeof(data));
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildSync(uint8_t address, ZdtFrame &frame) noexcept {
    if (!AddressValid(address, true)) {
        return ZdtResult::ErrorArgument;
    }

    const uint8_t data[] = {address, static_cast<uint8_t>(ZdtCommand::Sync), 0x66u, kZdtFrameEnd};
    std::memcpy(frame.data, data, sizeof(data));
    frame.size = static_cast<uint8_t>(sizeof(data));
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildClearPosition(uint8_t address, ZdtFrame &frame) noexcept {
    if (address == kZdtBroadcastAddress) {
        return ZdtResult::ErrorArgument;
    }

    const uint8_t data[] = {address, static_cast<uint8_t>(ZdtCommand::ClearPosition), 0x6Du,
                            kZdtFrameEnd};
    std::memcpy(frame.data, data, sizeof(data));
    frame.size = static_cast<uint8_t>(sizeof(data));
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildClearProtection(uint8_t address, ZdtFrame &frame) noexcept {
    if (address == kZdtBroadcastAddress) {
        return ZdtResult::ErrorArgument;
    }

    const uint8_t data[] = {address, static_cast<uint8_t>(ZdtCommand::ClearProtection), 0x52u,
                            kZdtFrameEnd};
    std::memcpy(frame.data, data, sizeof(data));
    frame.size = static_cast<uint8_t>(sizeof(data));
    return ZdtResult::Ok;
}

ZdtResult ZdtCodec::BuildQuery(uint8_t address, ZdtCommand command, ZdtFrame &frame) noexcept {
    const auto cmd = static_cast<uint8_t>(command);
    if (address == kZdtBroadcastAddress || !IsQueryCommand(cmd)) {
        return ZdtResult::ErrorArgument;
    }

    frame.data[0] = address;
    frame.data[1] = cmd;
    frame.data[2] = kZdtFrameEnd;
    frame.size = 3u;
    return ZdtResult::Ok;
}

uint8_t ZdtCodec::ResponseSize(uint8_t command) noexcept {
    switch (command) {
    case static_cast<uint8_t>(ZdtCommand::QuerySpeed):
        return 6u;
    case static_cast<uint8_t>(ZdtCommand::QueryPosition):
        return 8u;
    case static_cast<uint8_t>(ZdtCommand::QueryStatus):
    case static_cast<uint8_t>(ZdtCommand::ClearPosition):
    case static_cast<uint8_t>(ZdtCommand::ClearProtection):
    case static_cast<uint8_t>(ZdtCommand::Enable):
    case static_cast<uint8_t>(ZdtCommand::Velocity):
    case static_cast<uint8_t>(ZdtCommand::Position):
    case static_cast<uint8_t>(ZdtCommand::Stop):
    case static_cast<uint8_t>(ZdtCommand::Sync):
    case 0x00u:
        return 4u;
    default:
        return 0u;
    }
}

bool ZdtCodec::IsQueryCommand(uint8_t command) noexcept {
    return (command == static_cast<uint8_t>(ZdtCommand::QuerySpeed)) ||
           (command == static_cast<uint8_t>(ZdtCommand::QueryPosition)) ||
           (command == static_cast<uint8_t>(ZdtCommand::QueryStatus));
}

ZdtIoStatus ZdtBus::BspUartWriteThunk(void *context, const uint8_t *data, uint16_t size) noexcept {
    if (context == nullptr || data == nullptr || size == 0u) {
        return ZdtIoStatus::Error;
    }

    auto *uart = static_cast<bsp_uart_dev_t *>(context);
    if (!bsp_uart_is_tx_ready(uart)) {
        return ZdtIoStatus::Busy;
    }

    const bsp_status_t st = bsp_uart_send(uart, data, size, BSP_UART_TX_DMA);
    if (st == BSP_OK) {
        return ZdtIoStatus::Pending;
    }
    if (st == BSP_ERR_UNSUPPORTED) {
        const bsp_status_t it_st = bsp_uart_send(uart, data, size, BSP_UART_TX_IT);
        if (it_st == BSP_OK) {
            return ZdtIoStatus::Pending;
        }
        return (it_st == BSP_ERR_BUSY) ? ZdtIoStatus::Busy : ZdtIoStatus::Error;
    }
    return (st == BSP_ERR_BUSY) ? ZdtIoStatus::Busy : ZdtIoStatus::Error;
}

uint32_t ZdtBus::BspTimeMsThunk(void *context) noexcept {
    (void)context;
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

void ZdtBus::BspUartRxThunk(const uint8_t *data, uint16_t len, void *context) noexcept {
    auto *bus = static_cast<ZdtBus *>(context);
    if (bus != nullptr) {
        bus->FeedRx(data, len);
    }
}

uint32_t ZdtBus::NowMs() const noexcept {
    return (get_time_ms_ != nullptr) ? get_time_ms_(time_context_) : last_poll_ms_;
}

ZdtMotor *ZdtBus::FindMotor(uint8_t address) const noexcept {
    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if (motors_[i] != nullptr && motors_[i]->Address() == address) {
            return motors_[i];
        }
    }
    return nullptr;
}

void ZdtBus::Emit(const ZdtEvent &event) noexcept {
    ZdtMotor *motor = FindMotor(event.address);
    if (motor != nullptr) {
        motor->AcceptEvent(event);
    }
    if (event_callback_ != nullptr) {
        event_callback_(event_context_, &event);
    }
}

void ZdtBus::ResetParser() noexcept {
    rx_index_ = 0u;
    rx_expected_size_ = 0u;
}

void ZdtBus::StartPotentialFrame(uint8_t byte) noexcept {
    if (byte != kZdtBroadcastAddress) {
        rx_frame_[0] = byte;
        rx_index_ = 1u;
    }
}

void ZdtBus::ReportInvalidFrame(uint8_t command) noexcept {
    invalid_frame_count_ += 1u;
    ZdtEvent event{};
    event.type = ZdtEventType::InvalidFrame;
    event.address = (rx_index_ > 0u) ? rx_frame_[0] : 0u;
    event.command = command;
    event.timestamp_ms = NowMs();
    Emit(event);
}

void ZdtBus::CompletePendingQuery(uint8_t address, uint8_t command) noexcept {
    if (pending_query_.active && pending_query_.address == address &&
        pending_query_.command == command) {
        pending_query_.active = false;
    }
}

void ZdtBus::AcceptFrame() noexcept {
    const uint8_t address = rx_frame_[0];
    const uint8_t command = rx_frame_[1];
    const uint8_t size = rx_expected_size_;
    if (size < 4u || rx_frame_[size - 1u] != kZdtFrameEnd) {
        ReportInvalidFrame(command);
        return;
    }

    ZdtEvent event{};
    event.type = ZdtEventType::Ack;
    event.address = address;
    event.command = command;
    event.status = rx_frame_[2];
    event.timestamp_ms = NowMs();

    if (command == kZdtResponseErrorCommand && rx_frame_[2] == kZdtResponseErrorStatus) {
        event.type = ZdtEventType::DriverError;
        if (pending_query_.active && pending_query_.address == address) {
            pending_query_.active = false;
        }
    } else if (command == static_cast<uint8_t>(ZdtCommand::Position) &&
               rx_frame_[2] == kZdtResponseReached) {
        event.type = ZdtEventType::PositionReached;
    } else if (command == static_cast<uint8_t>(ZdtCommand::QuerySpeed)) {
        if (!DecodeSigned16(&rx_frame_[2], event.value)) {
            ReportInvalidFrame(command);
            return;
        }
        event.type = ZdtEventType::ActualSpeed;
        CompletePendingQuery(address, command);
    } else if (command == static_cast<uint8_t>(ZdtCommand::QueryPosition)) {
        if (!DecodeSigned32(&rx_frame_[2], event.value)) {
            ReportInvalidFrame(command);
            return;
        }
        event.type = ZdtEventType::ActualPosition;
        CompletePendingQuery(address, command);
    } else if (command == static_cast<uint8_t>(ZdtCommand::QueryStatus)) {
        event.type = ZdtEventType::MotorStatus;
        event.value = rx_frame_[2];
        CompletePendingQuery(address, command);
    }

    valid_frame_count_ += 1u;
    Emit(event);
}

void ZdtBus::ConsumeByte(uint8_t byte) noexcept {
    if (rx_index_ == 0u) {
        StartPotentialFrame(byte);
        return;
    }

    if (rx_index_ >= static_cast<uint8_t>(sizeof(rx_frame_))) {
        ReportInvalidFrame(0u);
        ResetParser();
        StartPotentialFrame(byte);
        return;
    }

    rx_frame_[rx_index_++] = byte;
    if (rx_index_ == 2u) {
        rx_expected_size_ = ZdtCodec::ResponseSize(byte);
        if (rx_expected_size_ == 0u) {
            ReportInvalidFrame(byte);
            ResetParser();
            StartPotentialFrame(byte);
        }
        return;
    }

    if (rx_expected_size_ != 0u && rx_index_ >= rx_expected_size_) {
        const uint8_t last_byte = byte;
        AcceptFrame();
        ResetParser();
        if (last_byte != kZdtFrameEnd) {
            StartPotentialFrame(last_byte);
        }
    }
}

/* bsp_uart 无 TX 完成回调，发送前与 Poll 时同步硬件就绪位即可释放 tx_busy_。 */
void ZdtBus::SyncBspTxReady() noexcept {
    if (tx_busy_ && bsp_uart_ != nullptr && bsp_uart_is_tx_ready(bsp_uart_)) {
        tx_busy_ = false;
    }
}

ZdtResult ZdtBus::Register(const ZdtBusConfig &config) noexcept {
    if (config.protocol != ZdtProtocol::X42sXFirmware) {
        return ZdtResult::ErrorUnsupportedProtocol;
    }

    Transport transport{};
    if (config.port_kind == ZdtPortKind::Custom) {
        if (config.custom_write == nullptr) {
            return ZdtResult::ErrorArgument;
        }
        transport.write = config.custom_write;
        transport.write_context = config.custom_write_context;
    } else if (config.port_kind == ZdtPortKind::BspUart) {
        if (config.port_handle == nullptr) {
            return ZdtResult::ErrorArgument;
        }
        transport.write = BspUartWriteThunk;
        transport.write_context = config.port_handle;
    } else {
        return ZdtResult::ErrorUnsupportedPlatform;
    }

    transport_ = transport;
    protocol_ = config.protocol;
    for (uint8_t i = 0u; i < kZdtMaxMotors; ++i) {
        motors_[i] = nullptr;
    }
    motor_count_ = 0u;
    std::memset(rx_frame_, 0, sizeof(rx_frame_));
    rx_index_ = 0u;
    rx_expected_size_ = 0u;
    std::memset(tx_frame_, 0, sizeof(tx_frame_));
    tx_size_ = 0u;
    tx_busy_ = false;
    pending_query_ = PendingQuery{};
    get_time_ms_ = config.get_time_ms;
    time_context_ = config.time_context;
    event_callback_ = config.event_callback;
    event_context_ = config.event_context;
    response_timeout_ms_ =
        (config.response_timeout_ms != 0u) ? config.response_timeout_ms : kZdtDefaultTimeoutMs;
    last_poll_ms_ = 0u;
    received_byte_count_ = 0u;
    valid_frame_count_ = 0u;
    invalid_frame_count_ = 0u;
    timeout_count_ = 0u;
    tx_error_count_ = 0u;
    bsp_uart_ = (config.port_kind == ZdtPortKind::BspUart)
                    ? static_cast<bsp_uart_dev_t *>(config.port_handle)
                    : nullptr;
    initialized_ = true;
    return ZdtResult::Ok;
}

ZdtResult ZdtBus::InitWithBspUart(bsp_uart_port_t port, uint32_t baudrate,
                                  uint32_t response_timeout_ms) noexcept {
    bsp_uart_cfg_t ucfg{};
    ucfg.port = port;
    ucfg.baudrate = (baudrate != 0u) ? baudrate : kZdtBspUartDefaultBaudrate;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 64u;
    ucfg.rx_cb = BspUartRxThunk;
    ucfg.ctx = this;

    bsp_uart_dev_t *uart = bsp_uart_open(&ucfg);
    if (uart == nullptr) {
        return ZdtResult::ErrorIo;
    }

    ZdtBusConfig bcfg{};
    bcfg.port_kind = ZdtPortKind::BspUart;
    bcfg.protocol = ZdtProtocol::X42sXFirmware;
    bcfg.port_handle = uart;
    bcfg.get_time_ms = BspTimeMsThunk;
    bcfg.response_timeout_ms = response_timeout_ms;
    return Register(bcfg);
}

ZdtResult ZdtBus::AttachMotor(ZdtMotor &motor) noexcept {
    if (!initialized_ || motor.Address() == kZdtBroadcastAddress) {
        return ZdtResult::ErrorArgument;
    }
    if (FindMotor(motor.Address()) != nullptr) {
        return ZdtResult::ErrorDuplicateAddress;
    }
    if (motor_count_ >= kZdtMaxMotors) {
        return ZdtResult::ErrorNoSlot;
    }

    motors_[motor_count_++] = &motor;
    return ZdtResult::Ok;
}

ZdtResult ZdtBus::SendFrame(const ZdtFrame &frame) noexcept {
    if (!initialized_) {
        return ZdtResult::ErrorNotInitialized;
    }
    if (frame.size == 0u || frame.size > static_cast<uint8_t>(sizeof(frame.data))) {
        return ZdtResult::ErrorArgument;
    }

    SyncBspTxReady();
    if (tx_busy_) {
        return ZdtResult::Busy;
    }

    std::memcpy(tx_frame_, frame.data, frame.size);
    tx_size_ = frame.size;
    tx_busy_ = true;

    const ZdtIoStatus st = transport_.write(transport_.write_context, tx_frame_, tx_size_);
    switch (st) {
    case ZdtIoStatus::Ok:
        tx_busy_ = false;
        return ZdtResult::Ok;
    case ZdtIoStatus::Pending:
        return ZdtResult::Pending;
    case ZdtIoStatus::Busy:
        tx_busy_ = false;
        return ZdtResult::Busy;
    default:
        tx_busy_ = false;
        tx_error_count_ += 1u;
        return ZdtResult::ErrorIo;
    }
}

ZdtResult ZdtBus::Request(uint8_t address, ZdtCommand command) noexcept {
    if (!initialized_) {
        return ZdtResult::ErrorNotInitialized;
    }
    if (pending_query_.active) {
        return ZdtResult::Busy;
    }

    ZdtFrame frame{};
    ZdtResult res = ZdtCodec::BuildQuery(address, command, frame);
    if (res != ZdtResult::Ok) {
        return res;
    }

    res = SendFrame(frame);
    if (res == ZdtResult::Ok || res == ZdtResult::Pending) {
        pending_query_.active = true;
        pending_query_.address = address;
        pending_query_.command = static_cast<uint8_t>(command);
        pending_query_.started_ms = NowMs();
    }
    return res;
}

ZdtResult ZdtBus::TriggerSync() noexcept {
    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildSync(kZdtBroadcastAddress, frame);
    return (res == ZdtResult::Ok) ? SendFrame(frame) : res;
}

ZdtResult ZdtBus::StopAll() noexcept {
    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildStop(kZdtBroadcastAddress, false, frame);
    return (res == ZdtResult::Ok) ? SendFrame(frame) : res;
}

void ZdtBus::FeedRx(const uint8_t *data, uint16_t size) noexcept {
    if (!initialized_ || data == nullptr || size == 0u) {
        return;
    }

    received_byte_count_ += size;
    for (uint16_t i = 0u; i < size; ++i) {
        ConsumeByte(data[i]);
    }
}

void ZdtBus::OnTxComplete() noexcept {
    if (initialized_) {
        tx_busy_ = false;
    }
}

void ZdtBus::OnTxError() noexcept {
    if (!initialized_) {
        return;
    }

    tx_busy_ = false;
    tx_error_count_ += 1u;

    const uint8_t addr = pending_query_.active ? pending_query_.address : 0u;
    const uint8_t cmd = pending_query_.active ? pending_query_.command : 0u;
    pending_query_.active = false;

    ZdtEvent event{};
    event.type = ZdtEventType::TxError;
    event.address = addr;
    event.command = cmd;
    event.timestamp_ms = NowMs();
    Emit(event);
}

void ZdtBus::Poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    SyncBspTxReady();
    last_poll_ms_ = now_ms;
    if (!pending_query_.active ||
        static_cast<uint32_t>(now_ms - pending_query_.started_ms) <= response_timeout_ms_) {
        return;
    }

    ZdtEvent event{};
    event.type = ZdtEventType::QueryTimeout;
    event.address = pending_query_.address;
    event.command = pending_query_.command;
    event.timestamp_ms = now_ms;
    pending_query_.active = false;
    timeout_count_ += 1u;
    Emit(event);
}

bool ZdtMotor::Ready() const noexcept {
    return initialized_ && bus_ != nullptr && bus_->Initialized();
}

void ZdtMotor::AcceptEvent(const ZdtEvent &event) noexcept {
    if (!Ready() || event.address != address_) {
        return;
    }

    switch (event.type) {
    case ZdtEventType::Ack:
        status_.last_ack_command = event.command;
        status_.last_ack_status = event.status;
        status_.ack_valid = true;
        status_.online = true;
        status_.last_update_ms = event.timestamp_ms;
        response_count_ += 1u;
        if (event.status != 0x02u) {
            error_count_ += 1u;
        }
        break;

    case ZdtEventType::PositionReached:
        status_.position_reached = true;
        status_.online = true;
        status_.last_update_ms = event.timestamp_ms;
        response_count_ += 1u;
        break;

    case ZdtEventType::ActualSpeed:
        status_.actual_speed_rpm = static_cast<int16_t>(event.value);
        status_.speed_valid = true;
        status_.online = true;
        status_.last_update_ms = event.timestamp_ms;
        response_count_ += 1u;
        break;

    case ZdtEventType::ActualPosition:
        status_.actual_position = event.value;
        status_.position_valid = true;
        status_.online = true;
        status_.last_update_ms = event.timestamp_ms;
        response_count_ += 1u;
        break;

    case ZdtEventType::MotorStatus:
        status_.raw_status = static_cast<uint8_t>(event.value);
        status_.enabled = (event.value & 0x01) != 0;
        status_.position_reached = (event.value & 0x02) != 0;
        status_.stalled = (event.value & 0x04) != 0;
        status_.stall_protected = (event.value & 0x08) != 0;
        status_.status_valid = true;
        status_.online = true;
        status_.last_update_ms = event.timestamp_ms;
        response_count_ += 1u;
        break;

    case ZdtEventType::DriverError:
    case ZdtEventType::InvalidFrame:
    case ZdtEventType::TxError:
        error_count_ += 1u;
        break;

    case ZdtEventType::QueryTimeout:
        status_.online = false;
        error_count_ += 1u;
        break;
    }
}

ZdtResult ZdtMotor::Send(const ZdtFrame &frame) noexcept {
    return Ready() ? bus_->SendFrame(frame) : ZdtResult::ErrorNotInitialized;
}

ZdtResult ZdtMotor::SendPositionCmd(int32_t position, uint16_t rpm, uint16_t accel, uint16_t decel,
                                    bool absolute, bool sync) noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }
    if (invert_direction_) {
        if (position == INT32_MIN) {
            return ZdtResult::ErrorArgument;
        }
        position = -position;
    }

    ZdtFrame frame{};
    ZdtResult res =
        ZdtCodec::BuildPosition(address_, position, rpm, accel, decel, absolute, sync, frame);
    if (res != ZdtResult::Ok) {
        return res;
    }

    res = Send(frame);
    if (res == ZdtResult::Ok || res == ZdtResult::Pending) {
        status_.position_reached = false;
    }
    return res;
}

ZdtResult ZdtMotor::Register(ZdtBus &bus, const ZdtMotorConfig &config) noexcept {
    if (!bus.Initialized() || config.address == kZdtBroadcastAddress) {
        return ZdtResult::ErrorArgument;
    }

    bus_ = &bus;
    status_ = ZdtMotorStatus{};
    address_ = config.address;
    invert_direction_ = config.invert_direction;
    initialized_ = false;
    response_count_ = 0u;
    error_count_ = 0u;

    const ZdtResult res = bus.AttachMotor(*this);
    if (res != ZdtResult::Ok) {
        bus_ = nullptr;
        address_ = 0u;
        invert_direction_ = false;
        return res;
    }

    initialized_ = true;
    return ZdtResult::Ok;
}

ZdtResult ZdtMotor::Enable(bool enable, bool sync) noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }

    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildEnable(address_, enable, sync, frame);
    return (res == ZdtResult::Ok) ? Send(frame) : res;
}

ZdtResult ZdtMotor::SetVelocity(int16_t rpm, uint16_t acceleration_rpm_s, bool sync) noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }

    const int32_t adj = invert_direction_ ? -static_cast<int32_t>(rpm) : static_cast<int32_t>(rpm);
    if (adj < INT16_MIN || adj > INT16_MAX) {
        return ZdtResult::ErrorArgument;
    }

    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildVelocity(address_, static_cast<int16_t>(adj),
                                                  acceleration_rpm_s, sync, frame);
    return (res == ZdtResult::Ok) ? Send(frame) : res;
}

ZdtResult ZdtMotor::MoveRelative(int32_t position, uint16_t rpm, uint16_t acceleration_rpm_s,
                                 uint16_t deceleration_rpm_s, bool sync) noexcept {
    return SendPositionCmd(position, rpm, acceleration_rpm_s, deceleration_rpm_s, false, sync);
}

ZdtResult ZdtMotor::MoveAbsolute(int32_t position, uint16_t rpm, uint16_t acceleration_rpm_s,
                                 uint16_t deceleration_rpm_s, bool sync) noexcept {
    return SendPositionCmd(position, rpm, acceleration_rpm_s, deceleration_rpm_s, true, sync);
}

ZdtResult ZdtMotor::Stop(bool sync) noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }

    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildStop(address_, sync, frame);
    return (res == ZdtResult::Ok) ? Send(frame) : res;
}

ZdtResult ZdtMotor::ClearPosition() noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }

    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildClearPosition(address_, frame);
    return (res == ZdtResult::Ok) ? Send(frame) : res;
}

ZdtResult ZdtMotor::ClearProtection() noexcept {
    if (!Ready()) {
        return ZdtResult::ErrorNotInitialized;
    }

    ZdtFrame frame{};
    const ZdtResult res = ZdtCodec::BuildClearProtection(address_, frame);
    return (res == ZdtResult::Ok) ? Send(frame) : res;
}

ZdtResult ZdtMotor::RequestActualSpeed() noexcept {
    return Ready() ? bus_->Request(address_, ZdtCommand::QuerySpeed)
                   : ZdtResult::ErrorNotInitialized;
}

ZdtResult ZdtMotor::RequestActualPosition() noexcept {
    return Ready() ? bus_->Request(address_, ZdtCommand::QueryPosition)
                   : ZdtResult::ErrorNotInitialized;
}

ZdtResult ZdtMotor::RequestStatus() noexcept {
    return Ready() ? bus_->Request(address_, ZdtCommand::QueryStatus)
                   : ZdtResult::ErrorNotInitialized;
}

bool ZdtMotor::GetStatus(ZdtMotorStatus &status) const noexcept {
    if (!Ready()) {
        return false;
    }

    JF_ZDT_LOCK();
    status = status_;
    JF_ZDT_UNLOCK();
    return true;
}

bool ZdtMotor::IsFresh(uint32_t now_ms, uint32_t max_age_ms) const noexcept {
    if (!Ready()) {
        return false;
    }

    JF_ZDT_LOCK();
    const bool online = status_.online;
    const uint32_t last_ms = status_.last_update_ms;
    JF_ZDT_UNLOCK();

    return online && (static_cast<uint32_t>(now_ms - last_ms) <= max_age_ms);
}

} // namespace jf
