/**
 * @file board_protocol.hpp
 * @brief 双板滑环 CAN v8 字节级互通协议（0x310/0x311 8B 快通道 + 0x312/0x313 28B 4 帧分片主包）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "robot_topics.hpp"

namespace bi {

inline constexpr uint8_t kBoardProtoVersion = 8u;
inline constexpr uint8_t kBoardPacketCommand = 1u;
inline constexpr uint8_t kBoardPacketFeedback = 2u;
inline constexpr uint8_t kBoardSlicePayloadBytes = 7u;
inline constexpr uint8_t kBoardPacketBytes = 28u;
inline constexpr uint8_t kBoardSliceCount = 4u;
inline constexpr uint32_t kBoardReassemblyTimeoutMs = 20u;

inline constexpr uint16_t kCanIdFastYaw = 0x310u;       /* 底盘 -> 云台 500 Hz */
inline constexpr uint16_t kCanIdFastGimbalYaw = 0x311u; /* 云台 -> 底盘 250 Hz */
inline constexpr uint16_t kCanIdCommand = 0x312u;       /* 云台 -> 底盘 100 Hz (28B/4帧) */
inline constexpr uint16_t kCanIdFeedback = 0x313u;      /* 底盘 -> 云台  50 Hz (28B/4帧) */

struct BoardReassembly {
    uint8_t data[kBoardPacketBytes]{};
    uint8_t generation{0u};
    uint8_t next_slice{0u};
    bool active{false};
    uint32_t started_ms{0u};

    void Reset() noexcept {
        active = false;
        next_slice = 0u;
    }
};

class BoardProtocol {
public:
    static uint8_t Crc8(const uint8_t *data, std::size_t len) noexcept;
    static uint16_t Crc16Ccitt(const uint8_t *data, std::size_t len) noexcept;

    static bool EncodeCommand(uint8_t packet[kBoardPacketBytes], const ChassisCommand &cmd,
                              uint32_t now_ms) noexcept;
    static bool DecodeCommand(const uint8_t packet[kBoardPacketBytes], uint32_t rx_start_ms,
                              ChassisCommand &out) noexcept;

    static bool EncodeFeedback(uint8_t packet[kBoardPacketBytes], const ChassisFeedback &fb,
                               uint32_t now_ms) noexcept;
    static bool DecodeFeedback(const uint8_t packet[kBoardPacketBytes], uint32_t rx_start_ms,
                               ChassisFeedback &out) noexcept;

    static void PackSlice(const uint8_t packet[kBoardPacketBytes], uint8_t generation,
                          uint8_t slice_idx, uint8_t frame[8]) noexcept;
    static bool ReceiveSlice(BoardReassembly &rx, const uint8_t frame[8], uint8_t len,
                             uint8_t expected_kind, uint32_t now_ms) noexcept;

    static bool EncodeFastYaw(uint8_t frame[8], const ChassisFeedback &fb, uint8_t seq,
                              uint32_t now_ms) noexcept;
    static bool DecodeFastYaw(const uint8_t frame[8], uint8_t len, uint32_t rx_ms,
                              ChassisFastYaw &out) noexcept;

    static bool EncodeFastGimbalYaw(uint8_t frame[8], const ChassisCommand &cmd, uint8_t seq,
                                    uint32_t now_ms) noexcept;
    static bool DecodeFastGimbalYaw(const uint8_t frame[8], uint8_t len, uint32_t rx_ms,
                                    GimbalFastYaw &out) noexcept;
};

} // namespace bi
