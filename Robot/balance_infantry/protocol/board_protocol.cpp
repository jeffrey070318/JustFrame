/**
 * @file board_protocol.cpp
 * @brief 双板滑环 CAN v8 字节级互通协议编解码与 4 帧分片重组实现。
 */

#include "board_protocol.hpp"

#include <cmath>
#include <cstring>

namespace bi {

namespace {

uint8_t ClampAgeMs(uint32_t now_ms, uint32_t ts_ms) noexcept {
    const uint32_t diff = now_ms - ts_ms;
    return (diff > 255u) ? 255u : static_cast<uint8_t>(diff);
}

int16_t ClampI16(float v, int16_t lo, int16_t hi) noexcept {
    if (!std::isfinite(v))
        return 0;
    const float r = std::round(v);
    if (r < static_cast<float>(lo))
        return lo;
    if (r > static_cast<float>(hi))
        return hi;
    return static_cast<int16_t>(r);
}

void PutU16Le(uint8_t *p, uint16_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>(v >> 8);
}

void PutI16Le(uint8_t *p, int16_t v) noexcept {
    PutU16Le(p, static_cast<uint16_t>(v));
}

uint16_t GetU16Le(const uint8_t *p) noexcept {
    return static_cast<uint16_t>(p[0]) | static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

int16_t GetI16Le(const uint8_t *p) noexcept {
    return static_cast<int16_t>(GetU16Le(p));
}

} // namespace

uint8_t BoardProtocol::Crc8(const uint8_t *data, std::size_t len) noexcept {
    uint8_t crc = 0xFFu;
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80u) != 0u ? 0x07u : 0x00u));
        }
    }
    return crc;
}

uint16_t BoardProtocol::Crc16Ccitt(const uint8_t *data, std::size_t len) noexcept {
    uint16_t crc = 0xFFFFu;
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000u) != 0u ? 0x1021u : 0x0000u));
        }
    }
    return crc;
}

bool BoardProtocol::EncodeCommand(uint8_t packet[kBoardPacketBytes], const ChassisCommand &cmd,
                                  uint32_t now_ms) noexcept {
    std::memset(packet, 0, kBoardPacketBytes);
    packet[0] = static_cast<uint8_t>((kBoardProtoVersion << 4) | kBoardPacketCommand);
    PutU16Le(packet + 1u, cmd.sequence);
    packet[3] = ClampAgeMs(now_ms, cmd.timestamp_ms);
    packet[4] = ClampAgeMs(now_ms, cmd.remote_timestamp_ms);
    packet[5] = ClampAgeMs(now_ms, cmd.gimbal_yaw_timestamp_ms);
    packet[6] = cmd.action_seq;
    packet[7] = cmd.stop_seq;

    PutI16Le(packet + 8u, ClampI16(cmd.forward * 30000.0f, -30000, 30000));
    PutI16Le(packet + 10u, ClampI16(cmd.turn * 30000.0f, -30000, 30000));
    PutI16Le(packet + 12u, ClampI16(cmd.height * 30000.0f, -30000, 30000));
    PutI16Le(packet + 14u, ClampI16(cmd.gimbal_yaw_rad * 10000.0f, -31415, 31415));
    PutI16Le(packet + 16u, ClampI16(cmd.gimbal_pitch_rad * 10000.0f, -31415, 31415));

    packet[18] = static_cast<uint8_t>(
        (static_cast<uint8_t>(cmd.work_mode) & 0x03u) |
        ((static_cast<uint8_t>(cmd.action) & 0x0Fu) << 2) |
        ((static_cast<uint8_t>(cmd.health) & 0x03u) << 6));
    packet[19] = static_cast<uint8_t>(
        (cmd.valid ? 0x01u : 0u) | (cmd.inhibited ? 0x02u : 0u) |
        (cmd.remote_fresh ? 0x04u : 0u) | (cmd.enable ? 0x08u : 0u) |
        (cmd.step_enabled ? 0x10u : 0u) | (cmd.step_ctrl ? 0x20u : 0u) |
        (cmd.follow_sideways ? 0x40u : 0u) | (cmd.ui_redraw ? 0x80u : 0u));
    packet[20] = static_cast<uint8_t>(
        (cmd.gimbal_req ? 0x01u : 0u) | (cmd.gimbal_imu_ready ? 0x02u : 0u) |
        (cmd.gimbal_valid ? 0x04u : 0u) | (cmd.recovery_clearance ? 0x08u : 0u) |
        (cmd.gimbal_avoid_passive ? 0x10u : 0u) | (cmd.pitch_valid ? 0x20u : 0u));
    packet[21] = static_cast<uint8_t>(
        (cmd.ui_autofire & 0x03u) | ((cmd.ui_tracking & 0x03u) << 2) |
        ((cmd.ui_friction & 0x03u) << 4) | ((cmd.ui_firing & 0x03u) << 6));

    PutU16Le(packet + 26u, Crc16Ccitt(packet, 26u));
    return true;
}

bool BoardProtocol::DecodeCommand(const uint8_t packet[kBoardPacketBytes], uint32_t rx_start_ms,
                                  ChassisCommand &out) noexcept {
    if (packet[0] != static_cast<uint8_t>((kBoardProtoVersion << 4) | kBoardPacketCommand))
        return false;
    if (Crc16Ccitt(packet, 26u) != GetU16Le(packet + 26u))
        return false;

    out = {};
    out.sequence = GetU16Le(packet + 1u);
    out.timestamp_ms = rx_start_ms - packet[3];
    out.remote_timestamp_ms = rx_start_ms - packet[4];
    out.gimbal_yaw_timestamp_ms = rx_start_ms - packet[5];
    out.action_seq = packet[6];
    out.stop_seq = packet[7];
    out.forward = static_cast<float>(GetI16Le(packet + 8u)) / 30000.0f;
    out.turn = static_cast<float>(GetI16Le(packet + 10u)) / 30000.0f;
    out.height = static_cast<float>(GetI16Le(packet + 12u)) / 30000.0f;
    out.gimbal_yaw_rad = static_cast<float>(GetI16Le(packet + 14u)) / 10000.0f;
    out.gimbal_pitch_rad = static_cast<float>(GetI16Le(packet + 16u)) / 10000.0f;

    out.work_mode = static_cast<WorkMode>(packet[18] & 0x03u);
    out.action = static_cast<ActionCmd>((packet[18] >> 2) & 0x0Fu);
    out.health = static_cast<SystemHealth>((packet[18] >> 6) & 0x03u);

    out.valid = (packet[19] & 0x01u) != 0u;
    out.inhibited = (packet[19] & 0x02u) != 0u;
    out.remote_fresh = (packet[19] & 0x04u) != 0u;
    out.enable = (packet[19] & 0x08u) != 0u;
    out.step_enabled = (packet[19] & 0x10u) != 0u;
    out.step_ctrl = (packet[19] & 0x20u) != 0u;
    out.follow_sideways = (packet[19] & 0x40u) != 0u;
    out.ui_redraw = (packet[19] & 0x80u) != 0u;

    out.gimbal_req = (packet[20] & 0x01u) != 0u;
    out.gimbal_imu_ready = (packet[20] & 0x02u) != 0u;
    out.gimbal_valid = (packet[20] & 0x04u) != 0u;
    out.recovery_clearance = (packet[20] & 0x08u) != 0u;
    out.gimbal_avoid_passive = (packet[20] & 0x10u) != 0u;
    out.pitch_valid = (packet[20] & 0x20u) != 0u;

    out.ui_autofire = packet[21] & 0x03u;
    out.ui_tracking = (packet[21] >> 2) & 0x03u;
    out.ui_friction = (packet[21] >> 4) & 0x03u;
    out.ui_firing = (packet[21] >> 6) & 0x03u;
    return true;
}

bool BoardProtocol::EncodeFeedback(uint8_t packet[kBoardPacketBytes], const ChassisFeedback &fb,
                                   uint32_t now_ms) noexcept {
    std::memset(packet, 0, kBoardPacketBytes);
    packet[0] = static_cast<uint8_t>((kBoardProtoVersion << 4) | kBoardPacketFeedback);
    PutU16Le(packet + 1u, fb.sequence);
    packet[3] = ClampAgeMs(now_ms, fb.timestamp_ms);
    packet[4] = fb.faults;
    packet[5] = static_cast<uint8_t>(
        (static_cast<uint8_t>(fb.power) & 0x03u) |
        ((static_cast<uint8_t>(fb.work_mode) & 0x03u) << 2) |
        ((static_cast<uint8_t>(fb.mode) & 0x0Fu) << 4));
    packet[6] = static_cast<uint8_t>(
        (fb.valid ? 0x01u : 0u) | (fb.ready ? 0x02u : 0u) |
        (fb.enabled ? 0x04u : 0u) | (fb.output_allowed ? 0x08u : 0u) |
        (fb.take_off[0] ? 0x10u : 0u) | (fb.take_off[1] ? 0x20u : 0u) |
        (fb.ins_offline ? 0x40u : 0u) | (fb.protection_active ? 0x80u : 0u));
    packet[7] = static_cast<uint8_t>(
        (fb.phase & 0x0Fu) |
        ((static_cast<uint8_t>(fb.action_result) & 0x07u) << 4) |
        (fb.yaw_rate_valid ? 0x80u : 0u));
    packet[8] = fb.motor_offline_mask;
    packet[9] = static_cast<uint8_t>((fb.joint_fault_mask & 0x0Fu) |
                                     ((fb.joint_disabled_mask & 0x0Fu) << 4));
    packet[10] = static_cast<uint8_t>(
        (fb.joint_tx_fault_mask & 0x0Fu) |
        (fb.referee_shoot_valid ? 0x10u : 0u) |
        (fb.referee_shooter_power ? 0x20u : 0u) |
        (fb.recovery_turret_clear ? 0x40u : 0u) |
        (fb.recovery_avoid_request ? 0x80u : 0u));
    PutI16Le(packet + 11u, ClampI16(fb.yaw_rate_rad_s * 1000.0f, -32000, 32000));
    packet[13] = ClampAgeMs(now_ms, fb.yaw_rate_timestamp_ms);
    PutU16Le(packet + 14u, fb.referee_heat);
    PutU16Le(packet + 16u, fb.referee_cooling_limit);
    PutU16Le(packet + 18u, fb.referee_cooling_rate);
    packet[20] = fb.referee_heat_seq;
    const uint32_t ref_age = now_ms - fb.referee_timestamp_ms;
    const uint32_t ref_q = (ref_age + 3u) / 4u;
    packet[21] = (ref_q > 255u) ? 255u : static_cast<uint8_t>(ref_q);
    packet[22] = fb.referee_robot_id;
    const float bs = (std::isfinite(fb.referee_bullet_speed) && fb.referee_bullet_speed > 0.0f)
                         ? fb.referee_bullet_speed * 100.0f
                         : 0.0f;
    PutU16Le(packet + 23u, static_cast<uint16_t>(bs > 65535.0f ? 65535.0f : std::round(bs)));
    packet[25] = static_cast<uint8_t>((fb.referee_game_progress & 0x0Fu) |
                                      ((fb.referee_bullet_speed_seq & 0x0Fu) << 4));

    PutU16Le(packet + 26u, Crc16Ccitt(packet, 26u));
    return true;
}

bool BoardProtocol::DecodeFeedback(const uint8_t packet[kBoardPacketBytes], uint32_t rx_start_ms,
                                   ChassisFeedback &out) noexcept {
    if (packet[0] != static_cast<uint8_t>((kBoardProtoVersion << 4) | kBoardPacketFeedback))
        return false;
    if (Crc16Ccitt(packet, 26u) != GetU16Le(packet + 26u))
        return false;

    out = {};
    out.sequence = GetU16Le(packet + 1u);
    out.timestamp_ms = rx_start_ms - packet[3];
    out.faults = packet[4];
    out.power = static_cast<PowerState>(packet[5] & 0x03u);
    out.work_mode = static_cast<WorkMode>((packet[5] >> 2) & 0x03u);
    out.mode = static_cast<ChassisMode>((packet[5] >> 4) & 0x0Fu);
    out.valid = (packet[6] & 0x01u) != 0u;
    out.ready = (packet[6] & 0x02u) != 0u;
    out.enabled = (packet[6] & 0x04u) != 0u;
    out.output_allowed = (packet[6] & 0x08u) != 0u;
    out.take_off[0] = (packet[6] & 0x10u) != 0u;
    out.take_off[1] = (packet[6] & 0x20u) != 0u;
    out.ins_offline = (packet[6] & 0x40u) != 0u;
    out.protection_active = (packet[6] & 0x80u) != 0u;
    out.phase = packet[7] & 0x0Fu;
    out.action_result = static_cast<ActionResult>((packet[7] >> 4) & 0x07u);
    out.yaw_rate_valid = (packet[7] & 0x80u) != 0u;
    out.motor_offline_mask = packet[8];
    out.joint_fault_mask = packet[9] & 0x0Fu;
    out.joint_disabled_mask = (packet[9] >> 4) & 0x0Fu;
    out.joint_tx_fault_mask = packet[10] & 0x0Fu;
    out.referee_shoot_valid = (packet[10] & 0x10u) != 0u;
    out.referee_shooter_power = (packet[10] & 0x20u) != 0u;
    out.recovery_turret_clear = (packet[10] & 0x40u) != 0u;
    out.recovery_avoid_request = (packet[10] & 0x80u) != 0u;
    out.yaw_rate_rad_s = static_cast<float>(GetI16Le(packet + 11u)) / 1000.0f;
    out.yaw_rate_timestamp_ms = rx_start_ms - packet[13];
    out.referee_heat = GetU16Le(packet + 14u);
    out.referee_cooling_limit = GetU16Le(packet + 16u);
    out.referee_cooling_rate = GetU16Le(packet + 18u);
    out.referee_heat_seq = packet[20];
    out.referee_timestamp_ms = rx_start_ms - static_cast<uint32_t>(packet[21]) * 4u;
    out.referee_robot_id = packet[22];
    out.referee_bullet_speed = static_cast<float>(GetU16Le(packet + 23u)) / 100.0f;
    out.referee_game_progress = packet[25] & 0x0Fu;
    out.referee_bullet_speed_seq = (packet[25] >> 4) & 0x0Fu;
    return true;
}

void BoardProtocol::PackSlice(const uint8_t packet[kBoardPacketBytes], uint8_t generation,
                              uint8_t slice_idx, uint8_t frame[8]) noexcept {
    frame[0] = static_cast<uint8_t>(((generation & 0x0Fu) << 4) | (slice_idx & 0x0Fu));
    std::memcpy(frame + 1u, packet + static_cast<std::size_t>(slice_idx) * kBoardSlicePayloadBytes,
                kBoardSlicePayloadBytes);
}

bool BoardProtocol::ReceiveSlice(BoardReassembly &rx, const uint8_t frame[8], uint8_t len,
                                 uint8_t expected_kind, uint32_t now_ms) noexcept {
    if (len != 8u)
        return false;

    const uint8_t gen = static_cast<uint8_t>((frame[0] >> 4) & 0x0Fu);
    const uint8_t idx = static_cast<uint8_t>(frame[0] & 0x0Fu);
    if (idx >= kBoardSliceCount) {
        rx.Reset();
        return false;
    }

    if (idx == 0u) {
        if (frame[1] != static_cast<uint8_t>((kBoardProtoVersion << 4) | expected_kind)) {
            rx.Reset();
            return false;
        }
        rx.generation = gen;
        rx.next_slice = 1u;
        rx.started_ms = now_ms;
        rx.active = true;
        std::memcpy(rx.data, frame + 1u, kBoardSlicePayloadBytes);
        return false;
    }

    if (!rx.active || gen != rx.generation || idx != rx.next_slice ||
        static_cast<uint32_t>(now_ms - rx.started_ms) > kBoardReassemblyTimeoutMs) {
        rx.Reset();
        return false;
    }

    std::memcpy(rx.data + static_cast<std::size_t>(idx) * kBoardSlicePayloadBytes,
                frame + 1u, kBoardSlicePayloadBytes);
    rx.next_slice += 1u;
    if (rx.next_slice < kBoardSliceCount)
        return false;

    rx.active = false;
    return true;
}

bool BoardProtocol::EncodeFastYaw(uint8_t frame[8], const ChassisFeedback &fb, uint8_t seq,
                                  uint32_t now_ms) noexcept {
    const float rate = std::isfinite(fb.yaw_rate_rad_s) ? fb.yaw_rate_rad_s : 0.0f;
    std::memcpy(frame, &rate, 4u);
    frame[4] = ClampAgeMs(now_ms, fb.yaw_rate_timestamp_ms);
    frame[5] = static_cast<uint8_t>((kBoardProtoVersion << 4) | (fb.yaw_rate_valid ? 0x01u : 0u));
    frame[6] = seq;
    frame[7] = Crc8(frame, 7u);
    return true;
}

bool BoardProtocol::DecodeFastYaw(const uint8_t frame[8], uint8_t len, uint32_t rx_ms,
                                  ChassisFastYaw &out) noexcept {
    if (len != 8u || (frame[5] >> 4) != kBoardProtoVersion || Crc8(frame, 7u) != frame[7])
        return false;
    float rate = 0.0f;
    std::memcpy(&rate, frame, 4u);
    if (!std::isfinite(rate))
        return false;
    out.yaw_rate_rad_s = rate;
    out.timestamp_ms = rx_ms - frame[4];
    out.valid = (frame[5] & 0x01u) != 0u;
    out.seq = frame[6];
    return true;
}

bool BoardProtocol::EncodeFastGimbalYaw(uint8_t frame[8], const ChassisCommand &cmd, uint8_t seq,
                                        uint32_t now_ms) noexcept {
    const float yaw = std::isfinite(cmd.gimbal_yaw_rad) ? cmd.gimbal_yaw_rad : 0.0f;
    std::memcpy(frame, &yaw, 4u);
    frame[4] = ClampAgeMs(now_ms, cmd.gimbal_yaw_timestamp_ms);
    frame[5] = static_cast<uint8_t>(
        (kBoardProtoVersion << 4) |
        (cmd.gimbal_valid ? 0x01u : 0u) |
        (cmd.gimbal_req ? 0x02u : 0u) |
        (cmd.gimbal_imu_ready ? 0x04u : 0u) |
        (cmd.follow_sideways ? 0x08u : 0u));
    frame[6] = seq;
    frame[7] = Crc8(frame, 7u);
    return true;
}

bool BoardProtocol::DecodeFastGimbalYaw(const uint8_t frame[8], uint8_t len, uint32_t rx_ms,
                                        GimbalFastYaw &out) noexcept {
    if (len != 8u || (frame[5] >> 4) != kBoardProtoVersion || Crc8(frame, 7u) != frame[7])
        return false;
    float yaw = 0.0f;
    std::memcpy(&yaw, frame, 4u);
    if (!std::isfinite(yaw) || std::fabs(yaw) > 3.15f)
        return false;
    out.gimbal_yaw_rad = yaw;
    out.timestamp_ms = rx_ms - frame[4];
    out.valid = (frame[5] & 0x01u) != 0u;
    out.gimbal_req = (frame[5] & 0x02u) != 0u;
    out.imu_ready = (frame[5] & 0x04u) != 0u;
    out.follow_sideways = (frame[5] & 0x08u) != 0u;
    out.seq = frame[6];
    return true;
}

} // namespace bi
