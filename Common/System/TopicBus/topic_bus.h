/**
 * @file topic_bus.h
 * @brief 单发布者、多订阅者无锁双缓冲状态邮箱，用于任务间高频最新状态传递。
 *
 * 主题编号由各兵种在自有头文件中枚举定义，底座不绑定具体兵种业务。
 * 每个主题仅允许注册一个发布者；写端支持任务或中断上下文，读端快路径全程无锁。
 */

#ifndef TOPIC_BUS_H
#define TOPIC_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef TOPIC_BUS_MAX_TOPICS
#define TOPIC_BUS_MAX_TOPICS 32u
#endif

#ifndef TOPIC_BUS_MAX_SUBSCRIBERS
#define TOPIC_BUS_MAX_SUBSCRIBERS 48u
#endif

/* 覆盖整车关节诊断等较大状态快照，超容量的主题在注册时拒绝。 */
#ifndef TOPIC_BUS_MAX_PAYLOAD_SIZE
#define TOPIC_BUS_MAX_PAYLOAD_SIZE 288u
#endif

typedef uint16_t topic_id_t;

typedef struct topic_pub topic_pub_t;
typedef struct topic_sub topic_sub_t;

/* 清空所有主题与订阅槽位；须在启动调度器前或主机测试初始化时调用。 */
void topic_bus_init(void);

/* 注册主题唯一发布者；id 越界、data_size 非法、已存在发布者或尺寸不匹配时返回 NULL。 */
topic_pub_t *topic_bus_register_pub(topic_id_t id, size_t data_size);

/* 注册主题订阅者；允许先于发布者注册，但发布与订阅声明的 data_size 必须完全一致。 */
topic_sub_t *topic_bus_register_sub(topic_id_t id, size_t data_size);

/* 发布最新状态快照；非阻塞、零动态分配，仅覆盖邮箱不提供事件队列语义。 */
bool topic_bus_publish(topic_pub_t *pub, const void *data);

/* 若存在未读新快照则读出到 data 并推进订阅者序号返回 true；无更新或尚未发布返回 false。 */
bool topic_bus_read_latest(topic_sub_t *sub, void *data);

/* 读取最新快照但不依赖未读状态；只要该主题曾发布过数据即拷贝到 data 并返回 true。 */
bool topic_bus_peek_latest(const topic_sub_t *sub, void *data);


#ifdef __cplusplus
}
#endif

#endif
