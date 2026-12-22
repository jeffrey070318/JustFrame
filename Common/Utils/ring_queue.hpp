/**
 * @file ring_queue.hpp
 * @brief 零动态分配 SPSC 类型化静态无锁环形队列（借鉴 LibXR LockFreeQueue 缓存行隔离思想，支持中断与任务并发）。
 */

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace jf {

#ifndef JF_CACHE_LINE_SIZE
#define JF_CACHE_LINE_SIZE 32u
#endif

/* 容量为 Capacity（须 >= 2，实际可存 Capacity - 1 个元素，避免 head == tail 歧义）。 */
template <typename T, std::size_t Capacity>
class RingQueue {
    static_assert(Capacity >= 2u, "RingQueue Capacity 须 >= 2");
    static_assert(std::is_trivially_copyable_v<T>, "RingQueue 元素须为可平凡拷贝类型");

public:
    RingQueue() noexcept = default;

    void Clear() noexcept {
        const std::size_t h = head_.load(std::memory_order_acquire);
        tail_.store(h, std::memory_order_release);
    }

    std::size_t Count() const noexcept {
        const std::size_t h = head_.load(std::memory_order_acquire);
        const std::size_t t = tail_.load(std::memory_order_acquire);
        return (h >= t) ? (h - t) : (Capacity - t + h);
    }

    std::size_t Free() const noexcept { return (Capacity - 1u) - Count(); }
    bool Empty() const noexcept {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }
    bool Full() const noexcept { return Free() == 0u; }
    static constexpr std::size_t MaxSize() noexcept { return Capacity - 1u; }

    bool Push(const T &item) noexcept {
        const std::size_t h = head_.load(std::memory_order_relaxed);
        const std::size_t next = (h + 1u >= Capacity) ? 0u : (h + 1u);
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        buf_[h] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool Pop(T &out) noexcept {
        const std::size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) {
            return false;
        }
        out = buf_[t];
        const std::size_t next = (t + 1u >= Capacity) ? 0u : (t + 1u);
        tail_.store(next, std::memory_order_release);
        return true;
    }

    bool Peek(T &out, std::size_t offset = 0u) const noexcept {
        if (offset >= Count()) {
            return false;
        }
        const std::size_t t = tail_.load(std::memory_order_acquire);
        out = buf_[(t + offset) % Capacity];
        return true;
    }

    std::size_t PushBatch(const T *items, std::size_t count) noexcept {
        if (items == nullptr || count == 0u) {
            return 0u;
        }
        std::size_t pushed = 0u;
        while (pushed < count && Push(items[pushed])) {
            ++pushed;
        }
        return pushed;
    }

    std::size_t PopBatch(T *out, std::size_t max_count) noexcept {
        if (out == nullptr || max_count == 0u) {
            return 0u;
        }
        std::size_t popped = 0u;
        while (popped < max_count && Pop(out[popped])) {
            ++popped;
        }
        return popped;
    }

private:
    alignas(JF_CACHE_LINE_SIZE) std::atomic<std::size_t> head_{0u};
    alignas(JF_CACHE_LINE_SIZE) std::atomic<std::size_t> tail_{0u};
    std::array<T, Capacity> buf_{};
};

} // namespace jf
