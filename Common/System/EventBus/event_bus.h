/**
 * @file event_bus.h
 * @brief 轻量同步离散事件总线，用于低频一对多事件通知（模式切换、故障触发、UI 重绘等）。
 *
 * 事件编号由各兵种自行枚举定义，底座不绑定具体业务事件。
 * 订阅与取消订阅使用短临界区保护；发布时在临界区外同步执行回调，默认在任务上下文调用，回调内禁止阻塞。
 */

#ifndef EVENT_BUS_H
#define EVENT_BUS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef EVENT_BUS_MAX_EVENTS
#define EVENT_BUS_MAX_EVENTS 16u
#endif

#ifndef EVENT_BUS_MAX_SUBS_PER_EVENT
#define EVENT_BUS_MAX_SUBS_PER_EVENT 8u
#endif

typedef uint16_t event_id_t;

/* 事件回调函数：payload 由发布方与订阅方约定类型且仅在回调期间有效。 */
typedef void (*event_cb_t)(event_id_t event, const void *payload, void *ctx);

/* 清空所有事件订阅表。 */
void event_bus_init(void);

/* 订阅事件；相同 (cb, ctx) 重复订阅幂等返回 true，表满或参数无效返回 false。 */
bool event_bus_subscribe(event_id_t event, event_cb_t cb, void *ctx);

/* 取消订阅；找到并移除返回 true，未找到或参数无效返回 false。 */
bool event_bus_unsubscribe(event_id_t event, event_cb_t cb, void *ctx);

/* 同步派发事件至当前全部订阅者，返回本次实际通知的订阅者数量。 */
uint8_t event_bus_publish(event_id_t event, const void *payload);


#ifdef __cplusplus
}
#endif

#endif
