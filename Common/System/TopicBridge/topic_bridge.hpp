/**
 * @file topic_bridge.hpp
 * @brief 跨板/上下位机串口多 Topic 透明同步协议（32B 对齐发送缓冲、本机 TopicBus 双向桥接与 ISR-任务解耦轮询）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"
#include "ring_buffer.hpp"
#include "topic_bus.hpp"

namespace jf {

inline constexpr std::size_t kTopicBridgeMaxPayload = 128u;
inline constexpr std::size_t kTopicBridgeMaxRoutes = 16u;
inline constexpr std::size_t kTopicBridgeMaxTxBinds = 16u;
inline constexpr std::size_t kTopicBridgeMaxFrame = kTopicBridgeMaxPayload + 7u;
inline constexpr std::size_t kTopicBridgeRxRingCap = 512u;

using TopicBridgeTxFn = bsp_status_t (*)(const uint8_t *data, uint16_t len, void *ctx);
using TopicBridgeRxCb = void (*)(uint16_t topic_id, const uint8_t *payload, uint8_t len,
                                 void *ctx);

class TopicBridge {
public:
    TopicBridge() noexcept = default;

    bool Init(TopicBridgeTxFn tx_fn, void *tx_ctx = nullptr) noexcept;

    /* 便捷直连 bsp_uart（打开串口自动收发跨板 Topic 帧；默认回调同步解包，可调用 SetAsyncRx 改为任务轮询）。 */
    bsp_status_t InitUart(bsp_uart_port_t port, uint32_t baudrate,
                          bsp_uart_tx_mode_t tx_mode = BSP_UART_TX_DMA) noexcept;

    /* 启用/关闭中断到任务的接收环队解耦；开启后 UART ISR 仅写入 rx_ring，任务中调用 PollRx() 派发。 */
    void SetAsyncRx(bool enable) noexcept;

    /* 绑定可选 Daemon 句柄，每次收到合法跨板帧自动喂狗。 */
    void BindDaemon(DaemonDev *daemon) noexcept;
    void BindDaemon(const Daemon &daemon) noexcept { BindDaemon(daemon.Raw()); }

    bool Subscribe(uint16_t topic_id, TopicBridgeRxCb cb, void *ctx = nullptr) noexcept;

    /* 透明下行桥接：收到远端 wire_topic_id 且长度匹配 payload_len 时，自动发布到本机 TopicBus。 */
    bool BindRxTopic(uint16_t wire_topic_id, TopicId local_topic_id, uint8_t payload_len) noexcept;

    /* 透明上行桥接：订阅本机 TopicBus，调用 SyncTx() 时有新快照即自动封包外发。 */
    bool BindTxTopic(TopicId local_topic_id, uint16_t wire_topic_id, uint8_t payload_len) noexcept;

    template <typename T>
    bool BindRxTopic(uint16_t wire_topic_id, TopicId local_topic_id) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kTopicBridgeMaxPayload,
                      "跨板 Topic 载荷超过 kTopicBridgeMaxPayload");
        return BindRxTopic(wire_topic_id, local_topic_id, static_cast<uint8_t>(sizeof(T)));
    }

    template <typename T>
    bool BindTxTopic(TopicId local_topic_id, uint16_t wire_topic_id) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kTopicBridgeMaxPayload,
                      "跨板 Topic 载荷超过 kTopicBridgeMaxPayload");
        return BindTxTopic(local_topic_id, wire_topic_id, static_cast<uint8_t>(sizeof(T)));
    }

    /* 打包并经底层字节流发送一条 Topic 消息（使用实例内 32B 对齐缓冲）。 */
    bsp_status_t Publish(uint16_t topic_id, const void *payload, uint8_t len) noexcept;

    template <typename T>
    bsp_status_t Publish(uint16_t topic_id, const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) <= kTopicBridgeMaxPayload, "跨板 Topic 载荷超上限");
        return Publish(topic_id, &payload, static_cast<uint8_t>(sizeof(T)));
    }

    /* 扫描所有上行绑定主题，将本机 TopicBus 中有新更新的主题自动打包外发，返回成功发送帧数。 */
    uint16_t SyncTx() noexcept;

    /* 任务上下文消费 rx_ring 中的字节并解包派发，返回本次成功解包帧数。 */
    uint16_t PollRx() noexcept;

    /* 流式喂入远端字节流并自动路由分发至已订阅回调与本机 TopicBus，返回本次解包成功帧数。 */
    uint16_t Feed(const uint8_t *data, std::size_t len) noexcept;

    uint32_t TxFrames() const noexcept { return tx_frames_; }
    uint32_t TxDrops() const noexcept { return tx_drops_; }
    uint32_t RxFrames() const noexcept { return rx_frames_; }
    uint32_t RxErrors() const noexcept { return rx_errors_; }
    uint32_t RxRingDrops() const noexcept { return rx_ring_drops_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    struct Route {
        uint16_t topic_id{0u};
        TopicBridgeRxCb cb{nullptr};
        void *ctx{nullptr};
        TopicPubSlot *bus_pub{nullptr};
        uint8_t expected_len{0u};
    };

    struct TxBind {
        uint16_t wire_topic_id{0u};
        TopicSubSlot *bus_sub{nullptr};
        uint8_t payload_len{0u};
    };

    static bsp_status_t UartTxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void DispatchTopic(uint16_t topic_id, const uint8_t *payload, uint8_t len) noexcept;

    TopicBridgeTxFn tx_fn_{nullptr};
    void *tx_ctx_{nullptr};
    bsp_uart_dev_t *uart_{nullptr};
    bsp_uart_tx_mode_t uart_tx_mode_{BSP_UART_TX_DMA};
    DaemonDev *daemon_{nullptr};
    Route routes_[kTopicBridgeMaxRoutes]{};
    uint8_t route_count_{0u};
    TxBind tx_binds_[kTopicBridgeMaxTxBinds]{};
    uint8_t tx_bind_count_{0u};
    /* 实例内 32B 对齐发送缓冲，避免异步 DMA/IT 传栈数组产生悬空指针与 Cache 行串扰。 */
    alignas(32) uint8_t tx_frame_[(kTopicBridgeMaxFrame + 31u) & ~31u]{};
    uint8_t rx_buf_[kTopicBridgeMaxFrame]{};
    uint16_t rx_len_{0u};
    RingBuffer rx_ring_{};
    uint8_t rx_ring_storage_[kTopicBridgeRxRingCap]{};
    bool async_rx_poll_{false};
    uint32_t tx_frames_{0u};
    uint32_t tx_drops_{0u};
    uint32_t rx_frames_{0u};
    uint32_t rx_errors_{0u};
    uint32_t rx_ring_drops_{0u};
    bool initialized_{false};
};

} // namespace jf
