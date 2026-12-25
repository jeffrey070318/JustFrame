/**
 * @file referee.cpp
 * @brief 裁判系统 0xA5 帧流式同步、CRC8/CRC16 校验与定长结构体解包实现。
 */

#include "referee.hpp"

#include <cstring>

#include "bsp_dwt.h"
#include "dji_crc.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define REFEREE_LOCK()   taskENTER_CRITICAL()
#define REFEREE_UNLOCK() taskEXIT_CRITICAL()
#else
#define REFEREE_LOCK()   ((void)0)
#define REFEREE_UNLOCK() ((void)0)
#endif

namespace jf {

void Referee::DispatchFrame(const uint8_t *frame, uint16_t payload_len, uint32_t now_ms) noexcept
{
    const uint16_t cmd_id = static_cast<uint16_t>(frame[5]) |
                            static_cast<uint16_t>(static_cast<uint16_t>(frame[6]) << 8);
    const uint8_t *payload = frame + kRefereeDataOffset;

    void *dst = nullptr;
    uint16_t dst_size = 0u;
    uint16_t min_len = 0u;
    bool handled = false;

    switch (static_cast<RefereeCmdId>(cmd_id))
    {
    case RefereeCmdId::GameStatus:
        dst = &state_.game_status;
        dst_size = static_cast<uint16_t>(sizeof(state_.game_status));
        min_len = dst_size;
        break;
    case RefereeCmdId::RobotHp:
        dst = &state_.robot_hp;
        dst_size = static_cast<uint16_t>(sizeof(state_.robot_hp));
        min_len = dst_size;
        break;
    case RefereeCmdId::RobotStatus:
        /* RM2027 为 17B（含 4B bullet_speed_limit），兼容 RM2024~2026 的 13B。 */
        if (payload_len == 13u)
        {
            state_.robot_status = {};
            std::memcpy(static_cast<void *>(&state_.robot_status), payload, 12u);
            state_.robot_status.power_output_bits = payload[12];
            state_.robot_status_seq += 1u;
            state_.robot_status_ms = now_ms;
            handled = true;
        }
        else if (payload_len >= 17u)
        {
            std::memcpy(static_cast<void *>(&state_.robot_status), payload, sizeof(state_.robot_status));
            state_.robot_status_seq += 1u;
            state_.robot_status_ms = now_ms;
            handled = true;
        }
        break;
    case RefereeCmdId::PowerHeat:
        /* 兼容 RM2025/2026/2027（14B，无第 2 路 17mm 热量）与 RM2024（16B）。 */
        if (payload_len == 14u)
        {
            state_.power_heat = {};
            std::memcpy(static_cast<void *>(&state_.power_heat), payload, 12u);
            std::memcpy(&state_.power_heat.shooter_42mm_heat, payload + 12u, 2u);
            state_.power_heat_seq += 1u;
            state_.power_heat_ms = now_ms;
            handled = true;
        }
        else if (payload_len >= 16u)
        {
            std::memcpy(static_cast<void *>(&state_.power_heat), payload, sizeof(state_.power_heat));
            state_.power_heat_seq += 1u;
            state_.power_heat_ms = now_ms;
            handled = true;
        }
        break;
    case RefereeCmdId::RobotPos:
        /* RM2025~2027 为 12B（x/y/angle），RM2024 为 16B。 */
        dst = &state_.robot_pos;
        dst_size = static_cast<uint16_t>(sizeof(state_.robot_pos));
        min_len = 12u;
        break;
    case RefereeCmdId::RobotHurt:
        /* RM2027 为 7B，兼容旧版 1B。 */
        dst = &state_.hurt;
        dst_size = static_cast<uint16_t>(sizeof(state_.hurt));
        min_len = 1u;
        break;
    case RefereeCmdId::ShootData:
        dst = &state_.shoot;
        dst_size = static_cast<uint16_t>(sizeof(state_.shoot));
        min_len = dst_size;
        break;
    case RefereeCmdId::Projectile:
        /* RM2024 为 6B，RM2025~2027 新增储备发弹量为 8B。 */
        dst = &state_.projectile;
        dst_size = static_cast<uint16_t>(sizeof(state_.projectile));
        min_len = 6u;
        break;
    case RefereeCmdId::RobotBuff:
        /* RM2024 为 6B（cooling_buff 为 u8），RM2027 为 7B，RM2025/2026 为 8B。 */
        if (payload_len == 6u)
        {
            state_.buff = {};
            state_.buff.recovery_buff = payload[0];
            state_.buff.cooling_buff = payload[1];
            state_.buff.defence_buff = payload[2];
            state_.buff.vulnerability_buff = payload[3];
            std::memcpy(&state_.buff.attack_buff, payload + 4u, 2u);
            handled = true;
        }
        else if (payload_len == 7u)
        {
            state_.buff = {};
            std::memcpy(static_cast<void *>(&state_.buff), payload, 7u);
            handled = true;
        }
        else if (payload_len >= 8u)
        {
            std::memcpy(static_cast<void *>(&state_.buff), payload, sizeof(state_.buff));
            handled = true;
        }
        break;
    case RefereeCmdId::RfidStatus:
        /* RM2024 为 4B，RM2025/2026 为 5B，RM2027 为 6B。 */
        dst = &state_.rfid;
        dst_size = static_cast<uint16_t>(sizeof(state_.rfid));
        min_len = 4u;
        break;
    case RefereeCmdId::CustomCtrl:
        dst = &state_.custom_ctrl;
        dst_size = static_cast<uint16_t>(sizeof(state_.custom_ctrl));
        min_len = dst_size;
        break;
    case RefereeCmdId::VtmRemote:
        dst = &state_.vtm_remote;
        dst_size = static_cast<uint16_t>(sizeof(state_.vtm_remote));
        min_len = dst_size;
        break;
    default:
        break;
    }

    if (!handled && dst != nullptr && payload_len >= min_len)
    {
        const uint16_t copy_len = (payload_len < dst_size) ? payload_len : dst_size;
        if (copy_len < dst_size)
            std::memset(dst, 0, dst_size);
        std::memcpy(dst, payload, copy_len);
        if (cmd_id == static_cast<uint16_t>(RefereeCmdId::GameStatus))
        {
            state_.game_status_seq += 1u;
            state_.game_status_ms = now_ms;
        }
        else if (cmd_id == static_cast<uint16_t>(RefereeCmdId::ShootData))
        {
            state_.shoot_data_seq += 1u;
            state_.shoot_data_ms = now_ms;
        }
        else if (cmd_id == static_cast<uint16_t>(RefereeCmdId::CustomCtrl))
            state_.custom_ctrl_seq += 1u;
        else if (cmd_id == static_cast<uint16_t>(RefereeCmdId::VtmRemote))
            state_.vtm_remote_seq += 1u;
    }

    state_.rx_frame_count += 1u;
    state_.last_rx_ms = now_ms;

    if (cfg_.frame_cb != nullptr)
        cfg_.frame_cb(cmd_id, payload, payload_len, cfg_.ctx);
}

uint16_t Referee::FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept
{
    if (data == nullptr || len == 0u)
        return 0u;

    uint16_t valid_frames = 0u;

    for (std::size_t i = 0u; i < len; ++i)
    {
        if (rx_len_ == 0u && data[i] != kRefereeSof)
            continue;
        if (rx_len_ >= kRefereeMaxFrameLen)
            rx_len_ = 0u;

        rx_buf_[rx_len_++] = data[i];

        while (rx_len_ >= kRefereeHeaderLen)
        {
            uint8_t *frame = rx_buf_;
            const uint16_t payload_len = static_cast<uint16_t>(frame[1]) |
                                         static_cast<uint16_t>(static_cast<uint16_t>(frame[2]) << 8);
            const uint32_t total_len = static_cast<uint32_t>(payload_len) +
                                       kRefereeDataOffset + kRefereeTailLen;
            uint16_t consumed = 1u;

            if (frame[0] == kRefereeSof &&
                DjiCrc8Verify(frame, kRefereeHeaderLen) &&
                total_len <= kRefereeMaxFrameLen)
            {
                if (rx_len_ < total_len)
                    break;
                if (DjiCrc16Verify(frame, total_len))
                {
                    DispatchFrame(frame, payload_len, now_ms);
                    valid_frames += 1u;
                    consumed = static_cast<uint16_t>(total_len);
                }
            }

            rx_len_ = static_cast<uint16_t>(rx_len_ - consumed);
            if (rx_len_ > 0u)
                std::memmove(frame, frame + consumed, rx_len_);

            while (rx_len_ > 0u && frame[0] != kRefereeSof)
            {
                rx_len_ -= 1u;
                if (rx_len_ > 0u)
                    std::memmove(frame, frame + 1u, rx_len_);
            }
        }
    }

    return valid_frames;
}

void Referee::UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<Referee *>(ctx)->OnUartRx(data, len);
}

void Referee::OnUartRx(const uint8_t *data, uint16_t len) noexcept
{
    if (data == nullptr)
        return;

    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (FeedBytes(data, len, now_ms) > 0u && daemon_ != nullptr)
        Daemon::Feed(daemon_);
}

bsp_status_t Referee::Init(const RefereeConfig &cfg) noexcept
{
    cfg_ = cfg;
    uart_ = nullptr;
    daemon_ = nullptr;
    state_ = {};
    rx_len_ = 0u;
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u)
    {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        daemon_ = Daemon::RegisterRaw(dcfg);
        if (daemon_ == nullptr)
            return BSP_ERR_NO_MEM;
    }

    bsp_uart_cfg_t ucfg{};
    ucfg.port = cfg.port;
    ucfg.baudrate = 115200u;
    ucfg.data_bits = 8u;
    ucfg.parity = BSP_UART_PARITY_NONE;
    ucfg.stop_bits = BSP_UART_STOPBITS_1;
    ucfg.rx_buf = nullptr;
    ucfg.rx_buf_size = 256u;
    ucfg.rx_cb = UartRxThunk;
    ucfg.ctx = this;

    uart_ = bsp_uart_open(&ucfg);
    if (uart_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

RefereeState Referee::State() const noexcept
{
    RefereeState out{};
    REFEREE_LOCK();
    out = state_;
    REFEREE_UNLOCK();

    out.online = (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : (out.rx_frame_count > 0u);
    return out;
}

bsp_status_t Referee::SendRaw(const uint8_t *data, uint16_t len, bsp_uart_tx_mode_t mode) noexcept
{
    if (!initialized_ || uart_ == nullptr)
        return BSP_ERR_INVALID_ARG;

    return bsp_uart_send(uart_, data, len, mode);
}

uint16_t Referee::PackInteractive(uint8_t seq, uint16_t sub_cmd_id,
                                  uint16_t sender_id, uint16_t receiver_id,
                                  const uint8_t *payload, uint16_t payload_len,
                                  uint8_t *out_buf, std::size_t out_cap) noexcept
{
    if (out_buf == nullptr || (payload_len > 0u && payload == nullptr) || payload_len > 112u)
        return 0u;

    const auto data_len = static_cast<uint16_t>(6u + payload_len);
    const auto total_len = static_cast<uint16_t>(kRefereeDataOffset + data_len + kRefereeTailLen);
    if (out_cap < total_len)
        return 0u;

    constexpr uint16_t kInteractiveCmd = static_cast<uint16_t>(RefereeCmdId::Interactive);
    out_buf[0] = kRefereeSof;
    out_buf[1] = static_cast<uint8_t>(data_len & 0xFFu);
    out_buf[2] = static_cast<uint8_t>(data_len >> 8);
    out_buf[3] = seq;
    DjiCrc8Append(out_buf, kRefereeHeaderLen);

    out_buf[5] = static_cast<uint8_t>(kInteractiveCmd & 0xFFu);
    out_buf[6] = static_cast<uint8_t>(kInteractiveCmd >> 8);
    out_buf[7] = static_cast<uint8_t>(sub_cmd_id & 0xFFu);
    out_buf[8] = static_cast<uint8_t>(sub_cmd_id >> 8);
    out_buf[9] = static_cast<uint8_t>(sender_id & 0xFFu);
    out_buf[10] = static_cast<uint8_t>(sender_id >> 8);
    out_buf[11] = static_cast<uint8_t>(receiver_id & 0xFFu);
    out_buf[12] = static_cast<uint8_t>(receiver_id >> 8);

    if (payload_len > 0u)
        std::memcpy(out_buf + 13u, payload, payload_len);

    DjiCrc16Append(out_buf, total_len);
    return total_len;
}

uint16_t Referee::PackSentryDecision(uint8_t seq, uint16_t sender_id, uint32_t decision_bits,
                                     uint8_t *out_buf, std::size_t out_cap) noexcept
{
    uint8_t payload[4]{
        static_cast<uint8_t>(decision_bits & 0xFFu),
        static_cast<uint8_t>((decision_bits >> 8) & 0xFFu),
        static_cast<uint8_t>((decision_bits >> 16) & 0xFFu),
        static_cast<uint8_t>((decision_bits >> 24) & 0xFFu),
    };
    return PackInteractive(seq, 0x0120u, sender_id, 0x8080u,
                           payload, static_cast<uint16_t>(sizeof(payload)), out_buf, out_cap);
}

} // namespace jf
