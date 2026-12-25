/**
 * @file can_proto.hpp
 * @brief 跨板经典 CAN 多帧分片重组协议（载荷上限 60B + CRC8/DJI + Daemon 在线监控）。
 *
 * 首帧布局：[(gen<<4)|0, payload_len, crc8, data[0..4]]；续帧布局：[(gen<<4)|idx, data[k..k+6]]。
 * 接收回调在 CAN 中断上下文执行，ReadLatest 使用无 RMW 序号锁保证跨上下文快照一致性。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint8_t kCanProtoMaxPayload = 60u;

/* 完整包回调；在 CAN 接收中断或 FeedFrame 调用者上下文同步执行，禁止阻塞。 */
using CanProtoRxCb = void (*)(const uint8_t *payload, uint8_t len, void *ctx);

struct CanProtoConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint32_t tx_id{0u};
    uint32_t rx_id{0u};
    uint32_t daemon_timeout_ms{0u}; /* 为 0 时不注册 Daemon，仅按收包计数判定在线 */
    DaemonGroup daemon_group{kDaemonGroupNone};
    CanProtoRxCb rx_cb{nullptr};
    void *ctx{nullptr};
};

class CanProto {
public:
    CanProto() noexcept = default;

    /* 注册 CAN 逻辑设备与可选 Daemon 监控；rx_id 非 0 时按标准帧 11 位精确过滤。 */
    bsp_status_t Init(const CanProtoConfig &cfg) noexcept;

    /* 将 [1, kCanProtoMaxPayload] 字节载荷附加 CRC8/DJI 并拆分为经典 CAN 帧发出。 */
    bsp_status_t Send(const uint8_t *payload, uint8_t len) noexcept;

    template <typename T>
    bsp_status_t Send(const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "CanProto 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kCanProtoMaxPayload,
                      "CanProto 载荷长度须在 [1, kCanProtoMaxPayload]");
        return Send(reinterpret_cast<const uint8_t *>(&payload),
                    static_cast<uint8_t>(sizeof(T)));
    }

    /* 喂入单帧经典 CAN 数据（1~8B）；重组并校验通过完整包时返回 true，支持无硬件单测。 */
    bool FeedFrame(const uint8_t *data, uint8_t len) noexcept;

    /* 读取最近一次校验通过的载荷副本，返回实际拷贝字节数（0 表示尚无有效包）。 */
    uint8_t ReadLatest(uint8_t *out, uint8_t cap) const noexcept;

    template <typename T>
    bool ReadLatest(T &out) const noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "CanProto 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kCanProtoMaxPayload,
                      "CanProto 载荷长度须在 [1, kCanProtoMaxPayload]");
        return ReadLatest(reinterpret_cast<uint8_t *>(&out),
                          static_cast<uint8_t>(sizeof(T))) == sizeof(T);
    }

    bool IsOnline() const noexcept;
    uint32_t RxOkCount() const noexcept;
    uint32_t RxErrCount() const noexcept;
    bool Initialized() const noexcept { return initialized_; }

    /* 高频 7 字节单帧快捷打包与校验（第 8 字节存放 CRC8/DJI）。 */
    static void PackFast7(const uint8_t payload7[7], uint8_t out_frame8[8]) noexcept;
    static bool UnpackFast7(const uint8_t frame8[8], uint8_t out_payload7[7]) noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;

    CanProtoConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    DaemonDev *daemon_{nullptr};
    uint8_t tx_gen_{0u};
    uint8_t rx_gen_{0u};
    uint8_t rx_expected_len_{0u};
    uint8_t rx_expected_crc_{0u};
    uint8_t rx_offset_{0u};
    uint8_t rx_next_idx_{0u};
    bool rx_active_{false};
    uint8_t rx_buf_[kCanProtoMaxPayload]{};
    uint8_t latest_buf_[kCanProtoMaxPayload]{};
    uint8_t latest_len_{0u};
    volatile uint32_t latest_seq_{0u};
    volatile uint32_t rx_ok_count_{0u};
    volatile uint32_t rx_err_count_{0u};
    bool initialized_{false};
};

} // namespace jf
