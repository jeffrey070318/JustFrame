/**
 * @file vision_protocol.hpp
 * @brief 上位机视觉定长二进制协议（兼容 40B/62B 标准帧与 44B/78B 诊断调试帧，CRC-16/MCRF4XX）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "robot_topics.hpp"

namespace bi {

inline constexpr uint8_t kVisionHead0 = 0xA5u;
inline constexpr uint8_t kVisionHead1 = 0x00u;
inline constexpr std::size_t kVisionRxStdBytes = 40u;
inline constexpr std::size_t kVisionTxStdBytes = 62u;
inline constexpr std::size_t kVisionRxDbgBytes = 44u;
inline constexpr std::size_t kVisionTxDbgBytes = 78u;

struct VisionTxPacket {
    uint8_t mode{0u};
    uint8_t foe_color{0u};
    float yaw_deg{0.0f};
    float pitch_deg{0.0f};
    float bullet_speed_m_s{0.0f};
    float big_yaw_deg{0.0f};
    int32_t current_robot_quantity{0};
    int32_t blood_warn_state{0};
    int32_t game_process{0};
    float current_state_left_time_s{0.0f};
    uint8_t is_success_ourpreempt{0u};
    uint8_t is_success_enemypreempt{0u};
    float quat[4]{1.0f, 0.0f, 0.0f, 0.0f};
    uint16_t bullet_count{0u};
    float time_s{0.0f};
    /* 诊断扩展字段（debug_mode=true 时发送）。 */
    uint32_t ack_seq{0u};
    uint32_t mcu_turnaround_us{0u};
    uint32_t rx_count{0u};
    uint32_t feedback_seq{0u};
};

class VisionProtocol {
public:
    explicit VisionProtocol(bool debug_mode = false) noexcept : debug_mode_(debug_mode) {}

    void Reset() noexcept { count_ = 0u; }
    uint32_t CrcErrors() const noexcept { return crc_errors_; }

    static std::size_t EncodeTx(const VisionTxPacket &tx, uint8_t *out, std::size_t cap,
                                bool debug_mode = false) noexcept;
    static bool DecodeRx(const uint8_t *frame, std::size_t len, VisionCommand &out,
                         uint32_t now_ms, bool debug_mode = false) noexcept;

    bool FeedByte(uint8_t byte, VisionCommand &out, uint32_t now_ms) noexcept;

private:
    bool debug_mode_{false};
    uint8_t buf_[kVisionRxDbgBytes]{};
    std::size_t count_{0u};
    uint32_t crc_errors_{0u};
};

} // namespace bi
