/**
 * @file camera_sync.cpp
 * @brief IMU-相机硬件触发与微秒时间戳同步状态机实现（取模零漂移、回退重基准与幂等 ACK）。
 */

#include "camera_sync.hpp"

#include "crc.hpp"

namespace jf {

void CameraSync::SetTrigPin(bool active) const noexcept
{
    if (cfg_.trig_pin == BSP_GPIO_PIN_NONE)
        return;
    const bool level = active ? cfg_.active_high : !cfg_.active_high;
    (void)bsp_gpio_write(cfg_.trig_pin, level);
}

bool CameraSync::Init(const CameraSyncConfig &cfg) noexcept
{
    if (cfg.period_us == 0u || cfg.pulse_width_us == 0u || cfg.pulse_width_us >= cfg.period_us)
        return false;

    cfg_ = cfg;
    running_ = false;
    pulse_active_ = false;
    last_now_us_ = 0u;
    next_trig_us_ = 0u;
    pulse_end_us_ = 0u;
    frame_seq_ = 0u;
    has_last_ack_ = false;
    last_cmd_ = CameraSyncCmdType::Stop;
    last_cmd_seq_ = 0u;
    last_ack_ = {};
    SetTrigPin(false);
    initialized_ = true;
    return true;
}

void CameraSync::Start(uint64_t now_us, CameraSyncEvent *evt_out) noexcept
{
    if (!initialized_)
        return;
    running_ = true;
    pulse_active_ = false;
    last_now_us_ = now_us;
    next_trig_us_ = now_us;
    frame_seq_ = 0u;
    SetTrigPin(false);

    if (evt_out != nullptr)
    {
        evt_out->type = CameraSyncEvtType::Started;
        evt_out->reserved = 0u;
        evt_out->seq = 0u;
        evt_out->timestamp_us = now_us;
    }
}

void CameraSync::Stop(uint64_t now_us, CameraSyncEvent *evt_out) noexcept
{
    if (!initialized_)
        return;
    running_ = false;
    pulse_active_ = false;
    last_now_us_ = now_us;
    SetTrigPin(false);

    if (evt_out != nullptr)
    {
        evt_out->type = CameraSyncEvtType::Stopped;
        evt_out->reserved = 0u;
        evt_out->seq = frame_seq_;
        evt_out->timestamp_us = now_us;
    }
}

bool CameraSync::HandleCmd(CameraSyncCmdType cmd, uint8_t cmd_seq, uint32_t period_us,
                           uint64_t now_us, CameraSyncEvent *ack_out) noexcept
{
    if (!initialized_)
        return false;

    if (has_last_ack_ && last_cmd_ == cmd && last_cmd_seq_ == cmd_seq)
    {
        if (ack_out != nullptr)
            *ack_out = last_ack_;
        return true;
    }

    CameraSyncEvent ack{};
    if (cmd == CameraSyncCmdType::Start)
    {
        if (period_us > 0u)
        {
            if (period_us <= cfg_.pulse_width_us)
                return false;
            cfg_.period_us = period_us;
        }
        Start(now_us, &ack);
    }
    else
    {
        Stop(now_us, &ack);
    }

    has_last_ack_ = true;
    last_cmd_ = cmd;
    last_cmd_seq_ = cmd_seq;
    last_ack_ = ack;
    if (ack_out != nullptr)
        *ack_out = ack;
    return true;
}

bool CameraSync::Step(uint64_t now_us, CameraSyncEvent *evt_out) noexcept
{
    if (!initialized_ || !running_)
        return false;

    /* 时钟回退时重设相位基准，防止无符号下溢卡死触发。 */
    if (now_us < last_now_us_)
    {
        SetTrigPin(false);
        pulse_active_ = false;
        next_trig_us_ = now_us;
    }
    last_now_us_ = now_us;

    if (pulse_active_ && now_us >= pulse_end_us_)
    {
        SetTrigPin(false);
        pulse_active_ = false;
    }

    if (now_us < next_trig_us_)
        return false;

    SetTrigPin(true);
    pulse_active_ = true;
    pulse_end_us_ = now_us + cfg_.pulse_width_us;

    /* 按采样超前余数推进下一次理论边沿，长期运行零累积相位漂移。 */
    const uint64_t overshoot = now_us - next_trig_us_;
    const auto period = static_cast<uint64_t>(cfg_.period_us);
    const uint64_t steps = (overshoot / period) + 1u;
    next_trig_us_ += steps * period;
    frame_seq_ += 1u;

    if (evt_out != nullptr)
    {
        evt_out->type = CameraSyncEvtType::Trigger;
        evt_out->reserved = 0u;
        evt_out->seq = frame_seq_;
        evt_out->timestamp_us = now_us;
    }
    return true;
}

bool CameraSync::ParseCmd(const uint8_t raw[kCameraSyncCmdLen],
                          CameraSyncCmdType *cmd_out, uint32_t *period_us_out,
                          uint8_t *cmd_seq_out) noexcept
{
    if (raw == nullptr || raw[0] != 0xCAu)
        return false;
    if (ChecksumXor8(raw, 7u) != raw[7])
        return false;

    if (cmd_out != nullptr)
        *cmd_out = (raw[1] != 0u) ? CameraSyncCmdType::Start : CameraSyncCmdType::Stop;
    if (period_us_out != nullptr)
    {
        *period_us_out = static_cast<uint32_t>(raw[2]) |
                         (static_cast<uint32_t>(raw[3]) << 8) |
                         (static_cast<uint32_t>(raw[4]) << 16) |
                         (static_cast<uint32_t>(raw[5]) << 24);
    }
    if (cmd_seq_out != nullptr)
        *cmd_seq_out = raw[6];
    return true;
}

void CameraSync::PackEvent(const CameraSyncEvent &evt, uint8_t out[kCameraSyncEventLen]) noexcept
{
    if (out == nullptr)
        return;
    out[0] = 0xCBu;
    out[1] = static_cast<uint8_t>(evt.type);
    out[2] = static_cast<uint8_t>(evt.seq & 0xFFu);
    out[3] = static_cast<uint8_t>(evt.seq >> 8);
    /* 低 56 位微秒时间戳可连续计时超过 2284 年，留第 12 字节作 XOR 校验。 */
    for (uint8_t i = 0u; i < 7u; ++i)
        out[4u + i] = static_cast<uint8_t>((evt.timestamp_us >> (i * 8u)) & 0xFFu);
    out[11] = ChecksumXor8(out, 11u);
}

} // namespace jf
