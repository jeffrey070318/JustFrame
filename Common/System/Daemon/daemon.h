/**
 * @file daemon.h
 * @brief 毫秒级设备心跳监控、子系统分组在线判定与掉线回调模块。
 *
 * 时钟源通过 daemon_init 注入，不绑定具体芯片 HAL 或固定任务周期，便于主机单元测试。
 * daemon_feed 可在中断与任务上下文安全调用；daemon_poll 应在低频监控任务中周期调用。
 */

#ifndef DAEMON_H
#define DAEMON_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DAEMON_MAX_DEVS
#define DAEMON_MAX_DEVS 64u
#endif

/* 未分组标识；业务子系统分组（如底盘、云台、发射）由各兵种自 1 起递增枚举。 */
#define DAEMON_GROUP_NONE ((daemon_group_t)0u)

typedef uint8_t daemon_group_t;
typedef uint32_t (*daemon_clock_ms_fn_t)(void);
typedef void (*daemon_offline_cb_t)(void *ctx);

typedef struct daemon_dev daemon_dev_t;

/* 设备监控配置：init_grace_ms 为 0 时上电默认离线，收到真实喂狗后转在线，防止开机误报。 */
typedef struct
{
    uint32_t timeout_ms;
    uint32_t init_grace_ms;
    daemon_group_t group;
    bool repeat_offline_cb;
    daemon_offline_cb_t offline_cb;
    void *ctx;
} daemon_cfg_t;

/* 初始化监控池并绑定单调毫秒时钟源；clock_ms_fn 为 NULL 时退化为每次 poll 递增 1 ms。 */
void daemon_init(daemon_clock_ms_fn_t clock_ms_fn);

/* 注册监控实例；静态池满或 cfg 为 NULL 时返回 NULL。 */
daemon_dev_t *daemon_register(const daemon_cfg_t *cfg);

/* 喂狗并更新在线状态；中断安全、非阻塞。 */
void daemon_feed(daemon_dev_t *dev);

/* 周期巡检全部设备超时状态并派发掉线回调；回调在无锁状态下执行，禁止在回调内长时间阻塞。 */
void daemon_poll(void);

/* 查询单个设备当前是否在线。 */
bool daemon_is_online(const daemon_dev_t *dev);

/* 查询指定分组在线状态：全在线（空组返回 false）、任一在线及在线/总设备数统计。 */
bool daemon_is_group_online(daemon_group_t group);
bool daemon_is_any_online(daemon_group_t group);
uint8_t daemon_group_online_count(daemon_group_t group);
uint8_t daemon_group_total_count(daemon_group_t group);


#ifdef __cplusplus
}
#endif

#endif
