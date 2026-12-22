/**
 * @file protocols.hpp
 * @brief C++17 通信协议封装：CanProto、Modbus-RTU 与视觉协议族（MasterProtocol / Seasky / MaixVision）。
 */

#pragma once

#include <cstdint>
#include <type_traits>
#include "can_proto.h"
#include "maix_vision.h"
#include "master_protocol.h"
#include "modbus_rtu.h"
#include "seasky_protocol.h"

namespace jf {

class CanProto {
public:
    bsp_status_t Init(const can_proto_cfg_t &cfg) noexcept { return can_proto_init(&cp_, &cfg); }

    template <typename T>
    bsp_status_t Send(const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "CanProto 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= CAN_PROTO_MAX_PAYLOAD,
                      "CanProto 载荷超过上限");
        return can_proto_send(&cp_, &payload, static_cast<uint8_t>(sizeof(T)));
    }

    template <typename T>
    bool ReadLatest(T &out) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "CanProto 载荷须为可平凡拷贝类型");
        return can_proto_read_latest(&cp_, &out, sizeof(T)) == sizeof(T);
    }

    bool IsOnline() const noexcept { return can_proto_is_online(&cp_); }
    can_proto_t &Raw() noexcept { return cp_; }

private:
    can_proto_t cp_{};
};

class MasterParser {
public:
    void Init() noexcept { master_parser_init(&p_); }
    bool FeedByte(uint8_t b, master_frame_t &out) noexcept {
        return master_parser_feed_byte(&p_, b, &out);
    }

private:
    master_parser_t p_{};
};

} // namespace jf
