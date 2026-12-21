/**
 * @file ring_buffer.c
 * @brief 零动态分配 SPSC 字节环形队列实现。
 */

#include "ring_buffer.h"
#include <string.h>

static inline void rb_barrier(void)
{
#if defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_ACQ_REL);
#endif
}

bool ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, size_t cap)
{
    if (rb == NULL || storage == NULL || cap < 2u)
        return false;

    rb->buf = storage;
    rb->capacity = cap;
    rb->head = 0u;
    rb->tail = 0u;
    return true;
}

void ring_buffer_clear(ring_buffer_t *rb)
{
    if (rb == NULL)
        return;
    rb->tail = rb->head;
}

size_t ring_buffer_count(const ring_buffer_t *rb)
{
    if (rb == NULL || rb->capacity < 2u)
        return 0u;
    const size_t head = rb->head;
    const size_t tail = rb->tail;
    return (head >= tail) ? (head - tail) : (rb->capacity - tail + head);
}

size_t ring_buffer_free(const ring_buffer_t *rb)
{
    if (rb == NULL || rb->capacity < 2u)
        return 0u;
    return (rb->capacity - 1u) - ring_buffer_count(rb);
}

bool ring_buffer_is_empty(const ring_buffer_t *rb)
{
    return (rb == NULL) || (rb->head == rb->tail);
}

bool ring_buffer_is_full(const ring_buffer_t *rb)
{
    return ring_buffer_free(rb) == 0u;
}

bool ring_buffer_push_byte(ring_buffer_t *rb, uint8_t byte)
{
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2u)
        return false;

    const size_t head = rb->head;
    const size_t next = (head + 1u >= rb->capacity) ? 0u : (head + 1u);
    if (next == rb->tail)
        return false;

    rb->buf[head] = byte;
    rb_barrier();
    rb->head = next;
    return true;
}

bool ring_buffer_pop_byte(ring_buffer_t *rb, uint8_t *out_byte)
{
    if (rb == NULL || rb->buf == NULL || out_byte == NULL || rb->capacity < 2u)
        return false;

    const size_t tail = rb->tail;
    if (tail == rb->head)
        return false;

    *out_byte = rb->buf[tail];
    rb_barrier();
    rb->tail = (tail + 1u >= rb->capacity) ? 0u : (tail + 1u);
    return true;
}

size_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, size_t len)
{
    if (rb == NULL || rb->buf == NULL || data == NULL || len == 0u)
        return 0u;

    const size_t avail = ring_buffer_free(rb);
    const size_t n = (len < avail) ? len : avail;
    if (n == 0u)
        return 0u;

    const size_t head = rb->head;
    const size_t first = rb->capacity - head;
    if (n <= first)
    {
        memcpy(&rb->buf[head], data, n);
    }
    else
    {
        memcpy(&rb->buf[head], data, first);
        memcpy(&rb->buf[0], data + first, n - first);
    }

    rb_barrier();
    rb->head = (head + n) % rb->capacity;
    return n;
}

size_t ring_buffer_read(ring_buffer_t *rb, uint8_t *out, size_t len)
{
    if (rb == NULL || rb->buf == NULL || out == NULL || len == 0u)
        return 0u;

    const size_t avail = ring_buffer_count(rb);
    const size_t n = (len < avail) ? len : avail;
    if (n == 0u)
        return 0u;

    const size_t tail = rb->tail;
    const size_t first = rb->capacity - tail;
    if (n <= first)
    {
        memcpy(out, &rb->buf[tail], n);
    }
    else
    {
        memcpy(out, &rb->buf[tail], first);
        memcpy(out + first, &rb->buf[0], n - first);
    }

    rb_barrier();
    rb->tail = (tail + n) % rb->capacity;
    return n;
}

bool ring_buffer_peek_at(const ring_buffer_t *rb, size_t offset, uint8_t *out_byte)
{
    if (rb == NULL || rb->buf == NULL || out_byte == NULL)
        return false;
    if (offset >= ring_buffer_count(rb))
        return false;

    *out_byte = rb->buf[(rb->tail + offset) % rb->capacity];
    return true;
}

size_t ring_buffer_peek(const ring_buffer_t *rb, uint8_t *out, size_t len)
{
    if (rb == NULL || rb->buf == NULL || out == NULL || len == 0u)
        return 0u;

    const size_t avail = ring_buffer_count(rb);
    const size_t n = (len < avail) ? len : avail;
    if (n == 0u)
        return 0u;

    const size_t tail = rb->tail;
    const size_t first = rb->capacity - tail;
    if (n <= first)
    {
        memcpy(out, &rb->buf[tail], n);
    }
    else
    {
        memcpy(out, &rb->buf[tail], first);
        memcpy(out + first, &rb->buf[0], n - first);
    }
    return n;
}

size_t ring_buffer_skip(ring_buffer_t *rb, size_t len)
{
    if (rb == NULL || rb->capacity < 2u || len == 0u)
        return 0u;

    const size_t avail = ring_buffer_count(rb);
    const size_t n = (len < avail) ? len : avail;
    rb->tail = (rb->tail + n) % rb->capacity;
    return n;
}
