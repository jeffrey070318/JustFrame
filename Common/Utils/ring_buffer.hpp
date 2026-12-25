/**
 * @file ring_buffer.hpp
 * @brief 零动态分配的单生产者单消费者（SPSC）字节环形队列，支持中断与任务间无锁传递。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf {

class RingBuffer {
public:
    RingBuffer() noexcept = default;
    RingBuffer(uint8_t *storage, std::size_t cap) noexcept { (void)Init(storage, cap); }

    /* 绑定外部静态存储区并清零读写索引；cap 须 >= 2，可用最大容量为 cap - 1。 */
    bool Init(uint8_t *storage, std::size_t cap) noexcept;

    void Clear() noexcept;
    std::size_t Count() const noexcept;
    std::size_t Free() const noexcept;
    bool Empty() const noexcept;
    bool Full() const noexcept;
    std::size_t Capacity() const noexcept { return capacity_; }

    bool PushByte(uint8_t byte) noexcept;
    bool PopByte(uint8_t &out_byte) noexcept;

    /* 批量写入/读出，返回实际处理的字节数。 */
    std::size_t Write(const uint8_t *data, std::size_t len) noexcept;
    std::size_t Read(uint8_t *out, std::size_t len) noexcept;

    /* 查看距队头 offset 处的字节或连续片段，不移动读指针。 */
    bool PeekAt(std::size_t offset, uint8_t &out_byte) const noexcept;
    std::size_t Peek(uint8_t *out, std::size_t len) const noexcept;

    /* 丢弃队头最多 len 字节，返回实际丢弃数量。 */
    std::size_t Skip(std::size_t len) noexcept;

private:
    uint8_t *buf_{nullptr};
    std::size_t capacity_{0u};
    volatile std::size_t head_{0u};
    volatile std::size_t tail_{0u};
};

} // namespace jf
