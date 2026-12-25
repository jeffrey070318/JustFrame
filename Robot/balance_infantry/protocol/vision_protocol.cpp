/**
 * @file vision_protocol.cpp
 * @brief 上位机视觉定长二进制协议（40/62B 标准与 44/78B 调试）编解码与流式解析实现。
 */

#include "vision_protocol.hpp"

#include <cmath>
#include <cstring>
#include "dji_crc.hpp"
#include "math_utils.hpp"

namespace bi {

namespace {

template <typename T>
void WriteLe(uint8_t *&p, T val) noexcept {
    std::memcpy(p, &val, sizeof(T));
    p += sizeof(T);
}

template <typename T>
T ReadLe(const uint8_t *&p) noexcept {
    T val{};
    std::memcpy(&val, p, sizeof(T));
    p += sizeof(T);
    return val;
}

} // namespace

std::size_t VisionProtocol::EncodeTx(const VisionTxPacket &tx, uint8_t *out, std::size_t cap,
                                     bool debug_mode) noexcept {
    const std::size_t total = debug_mode ? kVisionTxDbgBytes : kVisionTxStdBytes;
    if (out == nullptr || cap < total)
        return 0u;

    uint8_t *p = out;
    WriteLe<uint8_t>(p, kVisionHead0);
    WriteLe<uint8_t>(p, kVisionHead1);
    WriteLe<uint8_t>(p, tx.mode);
    WriteLe<uint8_t>(p, tx.foe_color);
    WriteLe<float>(p, tx.yaw_deg);
    WriteLe<float>(p, tx.pitch_deg);
    WriteLe<float>(p, tx.bullet_speed_m_s);
    WriteLe<float>(p, tx.big_yaw_deg);
    WriteLe<int32_t>(p, tx.current_robot_quantity);
    WriteLe<int32_t>(p, tx.blood_warn_state);
    WriteLe<int32_t>(p, tx.game_process);
    WriteLe<float>(p, tx.current_state_left_time_s);
    WriteLe<uint8_t>(p, tx.is_success_ourpreempt);
    WriteLe<uint8_t>(p, tx.is_success_enemypreempt);
    for (int i = 0; i < 4; ++i)
        WriteLe<float>(p, tx.quat[i]);
    WriteLe<uint16_t>(p, tx.bullet_count);
    WriteLe<float>(p, tx.time_s);
    if (debug_mode) {
        WriteLe<uint32_t>(p, tx.ack_seq);
        WriteLe<uint32_t>(p, tx.mcu_turnaround_us);
        WriteLe<uint32_t>(p, tx.rx_count);
        WriteLe<uint32_t>(p, tx.feedback_seq);
    }

    const uint16_t crc = jf::DjiCrc16Calc(out, total - 2u);
    WriteLe<uint16_t>(p, crc);
    return total;
}

bool VisionProtocol::DecodeRx(const uint8_t *frame, std::size_t len, VisionCommand &out,
                              uint32_t now_ms, bool debug_mode) noexcept {
    const std::size_t expected = debug_mode ? kVisionRxDbgBytes : kVisionRxStdBytes;
    if (frame == nullptr || len != expected || frame[0] != kVisionHead0 || frame[1] != kVisionHead1)
        return false;
    if (!jf::DjiCrc16Verify(frame, expected))
        return false;

    const uint8_t *p = frame + 2u;
    out = {};
    out.fire = ReadLe<uint8_t>(p) != 0u;
    out.tracking = ReadLe<uint8_t>(p) != 0u;
    out.vel_control = ReadLe<uint8_t>(p) != 0u;
    const float yaw_deg = ReadLe<float>(p);
    const float pitch_deg = ReadLe<float>(p);
    const float pitch_vel_deg_s = ReadLe<float>(p);
    const float yaw_vel_deg_s = ReadLe<float>(p);
    out.vx_m_s = ReadLe<float>(p);
    out.vy_m_s = ReadLe<float>(p);
    const float wz_deg_s = ReadLe<float>(p);
    out.gyroscope = ReadLe<uint8_t>(p) != 0u;
    out.host_time_s = ReadLe<float>(p);
    if (debug_mode)
        out.tx_seq = ReadLe<uint32_t>(p);

    if (!std::isfinite(yaw_deg + pitch_deg + pitch_vel_deg_s + yaw_vel_deg_s +
                       out.vx_m_s + out.vy_m_s + wz_deg_s + out.host_time_s))
        return false;

    out.yaw_rad = yaw_deg * jf::kDegToRad;
    out.pitch_rad = pitch_deg * jf::kDegToRad;
    out.pitch_vel_rad_s = pitch_vel_deg_s * jf::kDegToRad;
    out.yaw_vel_rad_s = yaw_vel_deg_s * jf::kDegToRad;
    out.wz_rad_s = wz_deg_s * jf::kDegToRad;
    out.timestamp_ms = now_ms;
    out.valid = true;
    return true;
}

bool VisionProtocol::FeedByte(uint8_t byte, VisionCommand &out, uint32_t now_ms) noexcept {
    const std::size_t expected = debug_mode_ ? kVisionRxDbgBytes : kVisionRxStdBytes;
    if (count_ == 0u) {
        if (byte == kVisionHead0)
            buf_[count_++] = byte;
        return false;
    }
    if (count_ == 1u) {
        if (byte == kVisionHead1) {
            buf_[count_++] = byte;
        } else {
            count_ = (byte == kVisionHead0) ? 1u : 0u;
            if (count_ == 1u)
                buf_[0] = byte;
        }
        return false;
    }

    buf_[count_++] = byte;
    if (count_ < expected)
        return false;

    if (DecodeRx(buf_, expected, out, now_ms, debug_mode_)) {
        count_ = 0u;
        return true;
    }

    crc_errors_ += 1u;
    /* 滑窗重同步至下一个 0xA5 0x00。 */
    std::size_t shift = 1u;
    while (shift < expected) {
        if (buf_[shift] == kVisionHead0 &&
            (shift + 1u == expected || buf_[shift + 1u] == kVisionHead1))
            break;
        shift += 1u;
    }
    count_ = expected - shift;
    if (count_ > 0u)
        std::memmove(buf_, buf_ + shift, count_);
    return false;
}

} // namespace bi
