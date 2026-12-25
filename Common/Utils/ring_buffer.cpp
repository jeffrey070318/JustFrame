/**
 * @file ring_buffer.cpp
 * @brief 零动态分配 SPSC 字节环形队列实现。
 */

#include "ring_buffer.hpp"
#include <cstring>

namespace jf {

bool RingBuffer::Init(uint8_t *storage, std::size_t cap) noexcept {
    if (storage == nullptr || cap < 2u) {
        return false;
    }
    buf_ = storage;
    capacity_ = cap;
    head_ = 0u;
    tail_ = 0u;
    return true;
}

void RingBuffer::Clear() noexcept {
    const std::size_t head = __atomic_load_n(&head_, __ATOMIC_ACQUIRE);
    __atomic_store_n(&tail_, head, __ATOMIC_RELEASE);
}

std::size_t RingBuffer::Count() const noexcept {
    if (capacity_ < 2u) {
        return 0u;
    }
    const std::size_t head = __atomic_load_n(&head_, __ATOMIC_ACQUIRE);
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_ACQUIRE);
    return (head >= tail) ? (head - tail) : (capacity_ - tail + head);
}

std::size_t RingBuffer::Free() const noexcept {
    if (capacity_ < 2u) {
        return 0u;
    }
    return (capacity_ - 1u) - Count();
}

bool RingBuffer::Empty() const noexcept {
    return __atomic_load_n(&head_, __ATOMIC_ACQUIRE) ==
           __atomic_load_n(&tail_, __ATOMIC_ACQUIRE);
}

bool RingBuffer::Full() const noexcept {
    return Free() == 0u;
}

bool RingBuffer::PushByte(uint8_t byte) noexcept {
    if (buf_ == nullptr || capacity_ < 2u) {
        return false;
    }
    const std::size_t head = __atomic_load_n(&head_, __ATOMIC_RELAXED);
    const std::size_t next = (head + 1u >= capacity_) ? 0u : (head + 1u);
    if (next == __atomic_load_n(&tail_, __ATOMIC_ACQUIRE)) {
        return false;
    }
    buf_[head] = byte;
    __atomic_store_n(&head_, next, __ATOMIC_RELEASE);
    return true;
}

bool RingBuffer::PopByte(uint8_t &out_byte) noexcept {
    if (buf_ == nullptr || capacity_ < 2u) {
        return false;
    }
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_RELAXED);
    if (tail == __atomic_load_n(&head_, __ATOMIC_ACQUIRE)) {
        return false;
    }
    out_byte = buf_[tail];
    const std::size_t next = (tail + 1u >= capacity_) ? 0u : (tail + 1u);
    __atomic_store_n(&tail_, next, __ATOMIC_RELEASE);
    return true;
}

std::size_t RingBuffer::Write(const uint8_t *data, std::size_t len) noexcept {
    if (buf_ == nullptr || data == nullptr || len == 0u) {
        return 0u;
    }
    const std::size_t avail = Free();
    const std::size_t n = (len < avail) ? len : avail;
    if (n == 0u) {
        return 0u;
    }
    const std::size_t head = __atomic_load_n(&head_, __ATOMIC_RELAXED);
    const std::size_t first = capacity_ - head;
    if (n <= first) {
        std::memcpy(&buf_[head], data, n);
    } else {
        std::memcpy(&buf_[head], data, first);
        std::memcpy(&buf_[0], data + first, n - first);
    }
    __atomic_store_n(&head_, (head + n) % capacity_, __ATOMIC_RELEASE);
    return n;
}

std::size_t RingBuffer::Read(uint8_t *out, std::size_t len) noexcept {
    if (buf_ == nullptr || out == nullptr || len == 0u) {
        return 0u;
    }
    const std::size_t avail = Count();
    const std::size_t n = (len < avail) ? len : avail;
    if (n == 0u) {
        return 0u;
    }
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_RELAXED);
    const std::size_t first = capacity_ - tail;
    if (n <= first) {
        std::memcpy(out, &buf_[tail], n);
    } else {
        std::memcpy(out, &buf_[tail], first);
        std::memcpy(out + first, &buf_[0], n - first);
    }
    __atomic_store_n(&tail_, (tail + n) % capacity_, __ATOMIC_RELEASE);
    return n;
}

bool RingBuffer::PeekAt(std::size_t offset, uint8_t &out_byte) const noexcept {
    if (buf_ == nullptr || offset >= Count()) {
        return false;
    }
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_ACQUIRE);
    out_byte = buf_[(tail + offset) % capacity_];
    return true;
}

std::size_t RingBuffer::Peek(uint8_t *out, std::size_t len) const noexcept {
    if (buf_ == nullptr || out == nullptr || len == 0u) {
        return 0u;
    }
    const std::size_t avail = Count();
    const std::size_t n = (len < avail) ? len : avail;
    if (n == 0u) {
        return 0u;
    }
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_ACQUIRE);
    const std::size_t first = capacity_ - tail;
    if (n <= first) {
        std::memcpy(out, &buf_[tail], n);
    } else {
        std::memcpy(out, &buf_[tail], first);
        std::memcpy(out + first, &buf_[0], n - first);
    }
    return n;
}

std::size_t RingBuffer::Skip(std::size_t len) noexcept {
    if (capacity_ < 2u || len == 0u) {
        return 0u;
    }
    const std::size_t avail = Count();
    const std::size_t n = (len < avail) ? len : avail;
    const std::size_t tail = __atomic_load_n(&tail_, __ATOMIC_RELAXED);
    __atomic_store_n(&tail_, (tail + n) % capacity_, __ATOMIC_RELEASE);
    return n;
}

} // namespace jf
