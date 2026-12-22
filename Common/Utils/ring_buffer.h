/**
 * @file ring_buffer.h
 * @brief 零动态分配的单生产者单消费者（SPSC）字节环形队列，支持中断与任务间无锁传递。
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t *buf;
    size_t capacity;       /* 缓冲区总字节数（可用最大存储为 capacity - 1） */
    volatile size_t head;  /* 写入索引，仅由生产者更新 */
    volatile size_t tail;  /* 读取索引，仅由消费者更新 */
} ring_buffer_t;

/* 绑定外部静态存储区并清零读写索引；cap 须 >= 2。 */
bool ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, size_t cap);

void ring_buffer_clear(ring_buffer_t *rb);
size_t ring_buffer_count(const ring_buffer_t *rb);
size_t ring_buffer_free(const ring_buffer_t *rb);
bool ring_buffer_is_empty(const ring_buffer_t *rb);
bool ring_buffer_is_full(const ring_buffer_t *rb);

bool ring_buffer_push_byte(ring_buffer_t *rb, uint8_t byte);
bool ring_buffer_pop_byte(ring_buffer_t *rb, uint8_t *out_byte);

/* 批量写入/读出，返回实际处理的字节数。 */
size_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, size_t len);
size_t ring_buffer_read(ring_buffer_t *rb, uint8_t *out, size_t len);

/* 查看距队头 offset 处的字节或连续片段，不移动读指针。 */
bool ring_buffer_peek_at(const ring_buffer_t *rb, size_t offset, uint8_t *out_byte);
size_t ring_buffer_peek(const ring_buffer_t *rb, uint8_t *out, size_t len);

/* 丢弃队头最多 len 字节，返回实际丢弃数量。 */
size_t ring_buffer_skip(ring_buffer_t *rb, size_t len);


#ifdef __cplusplus
}
#endif

#endif
