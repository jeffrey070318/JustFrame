/**
 * @file shoot_control.h
 * @brief 硬件无关发射机构控制与本地热量预测状态机（摩擦轮起转/掉速检弹/弹速微调 + 堵转退弹 + 热量降频/门控 + 点射计数）。
 */

#ifndef SHOOT_CONTROL_H
#define SHOOT_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SHOOT_STATE_IDLE = 0u,
    SHOOT_STATE_SPINUP,
    SHOOT_STATE_READY,
    SHOOT_STATE_FIRING,
    SHOOT_STATE_UNJAM,
    SHOOT_STATE_FAULT
} shoot_state_t;

typedef struct
{
    float fric_target_rad_s;     /* 摩擦轮基准目标转速 [rad/s] */
    float fric_ready_tol_rad_s;  /* 摩擦轮就绪容差 [rad/s] */
    float fric_ramp_rad_s2;      /* 摩擦轮斜坡加速度 [rad/s^2] */
    float feed_vel_rad_s;        /* 拨弹盘正转供弹基准转速 [rad/s] */
    float unjam_vel_rad_s;       /* 退弹反转转速 [rad/s]（取负值） */
    float jam_current_th;        /* 堵转判定电流阈值 */
    float jam_vel_th_rad_s;      /* 堵转判定低速阈值 [rad/s] */
    uint32_t jam_detect_ms;      /* 堵转持续确认时长 [ms] */
    uint32_t unjam_duration_ms;  /* 退弹持续时长 [ms] */
    uint8_t max_unjam_retries;   /* 连续退弹最大次数，超限进入 FAULT */
    float heat_per_bullet;       /* 单发热量（17mm=10, 42mm=100） */
    float heat_margin;           /* 预留安全热量裕量（如 15.0） */

    /* 可选实战增强参数（全 0 保持原有行为，零侵入兼容）： */
    float fric_drop_detect_rad_s;  /* 摩擦轮掉速检弹阈值 [rad/s]（> 0 启用，如 15 rad/s） */
    uint32_t fric_drop_cooldown_ms;/* 摩擦轮掉速检弹消抖冷却 [ms]（0 时默认 40 ms） */
    float bullet_speed_target_m_s; /* 裁判弹速闭环目标 [m/s]（> 0 启用，如 28.5） */
    float bullet_speed_kp;         /* 弹速闭环微调比例 [(rad/s) / (m/s)] */
    float fric_trim_max_rad_s;     /* 摩擦轮弹速微调最大幅值 [rad/s]（> 0 生效） */
    float heat_throttle_start;     /* 剩余可用热量低于该值时线性降供弹转速（<= 0 关闭） */
    float heat_throttle_min_ratio; /* 低余热降频最低供弹转速比例 [0.1 .. 1.0] */
} shoot_ctrl_cfg_t;

typedef struct
{
    bool fric_enable;
    bool fire_req;
    float fric_meas_rad_s;
    float feeder_vel_rad_s;
    float feeder_current;
    bool referee_heat_valid;
    float referee_heat;
    float heat_limit;
    float cooling_rate_per_s;
    bool bullet_fired_event;     /* 外部测速/拨弹一格计数触发单发热量累加 */
    bool bullet_speed_valid;     /* 裁判 0x0207 新发弹速度脉冲有效标志（仅在新帧到达该拍置 true） */
    float bullet_speed_m_s;      /* 实测弹丸初速度 [m/s] */
} shoot_ctrl_in_t;

typedef struct
{
    shoot_state_t state;
    float fric_ref_rad_s;
    float feeder_ref_rad_s;
    float local_heat;
    float fric_trim_rad_s;       /* 弹速闭环当前微调量 [rad/s] */
    bool heat_allow_fire;
    bool shot_detected;          /* 本拍检测到出弹（外部事件或摩擦轮掉速） */
    uint8_t unjam_count;
    uint16_t burst_remaining;    /* 剩余点射发数 */
    uint32_t total_fired_count;  /* 累计检测发弹数 */
} shoot_ctrl_out_t;

typedef struct
{
    shoot_ctrl_cfg_t cfg;
    shoot_state_t state;
    float fric_ref_rad_s;
    float fric_trim_rad_s;
    float local_heat;
    uint32_t jam_timer_ms;
    uint32_t unjam_timer_ms;
    uint32_t fric_drop_cool_ms;
    uint8_t unjam_retries;
    uint16_t burst_remaining;
    uint32_t total_fired_count;
    bool initialized;
} shoot_ctrl_t;

bool shoot_ctrl_init(shoot_ctrl_t *sc, const shoot_ctrl_cfg_t *cfg);
void shoot_ctrl_clear_fault(shoot_ctrl_t *sc);

/* 追加点射发数（如单发传 1、三连发传 3）；每次检测到出弹自动递减，支持与持续 fire_req 并存。 */
void shoot_ctrl_request_burst(shoot_ctrl_t *sc, uint16_t count);
void shoot_ctrl_cancel_burst(shoot_ctrl_t *sc);

bool shoot_ctrl_step(shoot_ctrl_t *sc, const shoot_ctrl_in_t *in, float dt_s, shoot_ctrl_out_t *out);

#ifdef __cplusplus
}
#endif

#endif
