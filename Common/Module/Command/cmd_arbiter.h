/**
 * @file cmd_arbiter.h
 * @brief 多源遥控（DBUS / VT13）+ 视觉/AI 冗余仲裁与声明式事件绑定表（零堆分配纯 C）。
 */

#ifndef CMD_ARBITER_H
#define CMD_ARBITER_H

#include <stdbool.h>
#include <stdint.h>
#include "event_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    CMD_RC_SRC_NONE = 0u,
    CMD_RC_SRC_DBUS = 1u,
    CMD_RC_SRC_VT13 = 2u
} cmd_rc_source_t;

typedef enum
{
    CMD_MODE_MANUAL = 0u, /* 纯操作手控制 */
    CMD_MODE_AUTO   = 1u  /* AI/视觉协同控制（按子系统在线独立接管，开火需双授权） */
} cmd_ctrl_mode_t;

typedef struct
{
    float vx;      /* 归一化平移 X [-1, 1] */
    float vy;      /* 归一化平移 Y [-1, 1] */
    float wz;      /* 归一化旋转 Z [-1, 1] */
    float yaw;     /* 云台偏航指令（增量或绝对值由兵种约定） */
    float pitch;   /* 云台俯仰指令 */
    bool fire;     /* 发射授权/指令 */
    bool boost;    /* 加速/超电爆发 */
    bool online;   /* 本输入源在线标志 */
    bool active;   /* 额外有效输入活动标志（例如键鼠按下/拨轮动作） */
} cmd_rc_input_t;

typedef struct
{
    float vx;
    float vy;
    float wz;
    float yaw;
    float pitch;
    float yaw_dot;
    float pitch_dot;
    bool fire;
    bool chassis_online;
    bool gimbal_online;
} cmd_ai_input_t;

typedef struct
{
    float vx;
    float vy;
    float wz;
    float yaw;
    float pitch;
    float yaw_dot;
    float pitch_dot;
    bool fire;
    bool boost;
    bool ctrl_online;      /* 整机存在有效控制源 */
    bool ai_chassis_used;  /* 本拍底盘实际由 AI 接管 */
    bool ai_gimbal_used;   /* 本拍云台实际由 AI 接管 */
    cmd_rc_source_t active_rc;
} cmd_output_t;

typedef struct
{
    float active_threshold;     /* 遥控活动抢占阈值（默认 0.05，须 > 0） */
    bool emit_events;           /* 为 true 时在上线/丢控边沿向 EventBus 发布事件 */
    event_id_t event_start_ctrl;
    event_id_t event_lost_ctrl;
} cmd_arbiter_cfg_t;

typedef struct
{
    cmd_arbiter_cfg_t cfg;
    cmd_ctrl_mode_t mode;
    cmd_rc_source_t active_rc;
    bool last_online;
    bool initialized;
} cmd_arbiter_t;

/* 声明式静态事件绑定项：把输入侧事件映射到业务模块目标事件（配合 EventBus 实现零耦合改键）。 */
typedef struct
{
    event_id_t src_event;
    event_id_t dst_event;
} event_binding_t;

bool cmd_arbiter_init(cmd_arbiter_t *arb, const cmd_arbiter_cfg_t *cfg);
void cmd_arbiter_set_mode(cmd_arbiter_t *arb, cmd_ctrl_mode_t mode);

/* 执行一拍多源冗余仲裁：支持 DBUS/VT13 活动抢占与断链无缝切备源，AI 模式按子系统独立 fallback，开火采用双授权与门。 */
void cmd_arbiter_update(cmd_arbiter_t *arb, const cmd_rc_input_t *dbus_in,
                        const cmd_rc_input_t *vt13_in, const cmd_ai_input_t *ai_in,
                        cmd_output_t *out);

/* 按静态 const 表批量向 EventBus 注册源事件 -> 目标事件转发绑定，返回成功注册条数。 */
uint8_t event_binder_apply(const event_binding_t *table, uint8_t count);


#ifdef __cplusplus
}
#endif

#endif
