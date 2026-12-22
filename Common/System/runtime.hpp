/**
 * @file runtime.hpp
 * @brief C++17 运行时组件封装：Daemon 心跳、Scheduler 微秒周期调度、SoftTimer、FSM 与 TopicBridge 类型安全桥接。
 */

#pragma once

#include <cstdint>
#include <type_traits>
#include "daemon.h"
#include "fsm.h"
#include "scheduler.h"
#include "soft_timer.h"
#include "topic_bridge.h"

namespace jf {

class Daemon {
public:
    static void Init(daemon_clock_ms_fn_t clock_ms_fn) noexcept { daemon_init(clock_ms_fn); }
    static void Poll() noexcept { daemon_poll(); }
    static bool IsGroupOnline(daemon_group_t g) noexcept { return daemon_is_group_online(g); }
    static bool IsAnyOnline(daemon_group_t g) noexcept { return daemon_is_any_online(g); }
    static uint8_t GroupOnlineCount(daemon_group_t g) noexcept { return daemon_group_online_count(g); }
    static uint8_t GroupTotalCount(daemon_group_t g) noexcept { return daemon_group_total_count(g); }

    Daemon() noexcept = default;
    explicit Daemon(const daemon_cfg_t &cfg) noexcept : dev_(daemon_register(&cfg)) {}

    bool Register(const daemon_cfg_t &cfg) noexcept {
        dev_ = daemon_register(&cfg);
        return dev_ != nullptr;
    }

    void Feed() noexcept { daemon_feed(dev_); }
    bool IsOnline() const noexcept { return daemon_is_online(dev_); }
    daemon_dev_t *Raw() const noexcept { return dev_; }

private:
    daemon_dev_t *dev_{nullptr};
};

class Scheduler {
public:
    Scheduler() noexcept = default;

    bool Init(scheduler_clock_us_fn_t clock_us_fn) noexcept {
        return scheduler_init(&sched_, clock_us_fn);
    }

    int8_t AddTask(const char *name, uint32_t period_us, scheduler_task_fn_t fn,
                   void *ctx = nullptr) noexcept {
        return scheduler_add_task(&sched_, name, period_us, fn, ctx);
    }

    template <typename Obj, void (Obj::*Method)(float)>
    int8_t AddMemberTask(const char *name, uint32_t period_us, Obj *obj) noexcept {
        if (obj == nullptr) {
            return -1;
        }
        return scheduler_add_task(
            &sched_, name, period_us,
            [](float dt_s, void *ctx) { (static_cast<Obj *>(ctx)->*Method)(dt_s); }, obj);
    }

    bool SetEnabled(int8_t task_id, bool enabled) noexcept {
        return scheduler_set_enabled(&sched_, task_id, enabled);
    }

    uint8_t Poll() noexcept { return scheduler_poll(&sched_); }
    const scheduler_task_t *TaskInfo(uint8_t id) const noexcept { return scheduler_get_task(&sched_, id); }

private:
    scheduler_t sched_{};
};

class SoftTimerMgr {
public:
    SoftTimerMgr() noexcept = default;

    bool Init(soft_timer_clock_ms_fn_t clock_ms_fn) noexcept {
        return soft_timer_mgr_init(&mgr_, clock_ms_fn);
    }

    int8_t Create(uint32_t period_ms, bool periodic, soft_timer_cb_t cb, void *ctx = nullptr) noexcept {
        return soft_timer_create(&mgr_, period_ms, periodic, cb, ctx);
    }

    bool Start(int8_t id) noexcept { return soft_timer_start(&mgr_, id); }
    bool Stop(int8_t id) noexcept { return soft_timer_stop(&mgr_, id); }
    uint8_t Poll() noexcept { return soft_timer_poll(&mgr_); }

private:
    soft_timer_mgr_t mgr_{};
};

class Fsm {
public:
    Fsm() noexcept = default;

    bool Init(const fsm_state_desc_t *states, uint8_t count, uint8_t init_state,
              uint32_t now_ms, void *ctx = nullptr) noexcept {
        return fsm_init(&fsm_, states, count, init_state, now_ms, ctx);
    }

    bool Transition(uint8_t next_state, uint32_t now_ms) noexcept {
        return fsm_transition(&fsm_, next_state, now_ms);
    }

    void Update(uint32_t now_ms) noexcept { fsm_update(&fsm_, now_ms); }
    uint8_t State() const noexcept { return fsm_state(&fsm_); }
    uint32_t ElapsedMs(uint32_t now_ms) const noexcept { return fsm_elapsed_ms(&fsm_, now_ms); }

private:
    fsm_t fsm_{};
};

class TopicBridge {
public:
    TopicBridge() noexcept = default;

    bool Init(topic_bridge_tx_fn_t tx_fn, void *tx_ctx = nullptr) noexcept {
        return topic_bridge_init(&br_, tx_fn, tx_ctx);
    }

    bsp_status_t InitUart(bsp_uart_port_t port, uint32_t baudrate,
                          bsp_uart_tx_mode_t tx_mode = BSP_UART_TX_DMA) noexcept {
        return topic_bridge_init_uart(&br_, port, baudrate, tx_mode);
    }

    void SetAsyncRx(bool enable) noexcept { topic_bridge_set_async_rx(&br_, enable); }
    void BindDaemon(daemon_dev_t *daemon) noexcept { topic_bridge_bind_daemon(&br_, daemon); }

    template <typename T>
    bool BindRxTopic(uint16_t wire_topic_id, topic_id_t local_topic_id) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= TOPIC_BRIDGE_MAX_PAYLOAD,
                      "跨板 Topic 载荷超过 TOPIC_BRIDGE_MAX_PAYLOAD");
        return topic_bridge_bind_rx_topic(&br_, wire_topic_id, local_topic_id,
                                          static_cast<uint8_t>(sizeof(T)));
    }

    template <typename T>
    bool BindTxTopic(topic_id_t local_topic_id, uint16_t wire_topic_id) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= TOPIC_BRIDGE_MAX_PAYLOAD,
                      "跨板 Topic 载荷超过 TOPIC_BRIDGE_MAX_PAYLOAD");
        return topic_bridge_bind_tx_topic(&br_, local_topic_id, wire_topic_id,
                                          static_cast<uint8_t>(sizeof(T)));
    }

    template <typename T>
    bsp_status_t Publish(uint16_t topic_id, const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "跨板 Topic 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) <= TOPIC_BRIDGE_MAX_PAYLOAD, "跨板 Topic 载荷超上限");
        return topic_bridge_publish(&br_, topic_id, &payload, static_cast<uint8_t>(sizeof(T)));
    }

    uint16_t SyncTx() noexcept { return topic_bridge_sync_tx(&br_); }
    uint16_t PollRx() noexcept { return topic_bridge_poll_rx(&br_); }
    uint16_t Feed(const uint8_t *data, size_t len) noexcept { return topic_bridge_feed(&br_, data, len); }
    const topic_bridge_t &Raw() const noexcept { return br_; }

private:
    topic_bridge_t br_{};
};

} // namespace jf
