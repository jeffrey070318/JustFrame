/**
 * @file shoot_control.h
 * @brief 硬件无关发射机构控制与本地热量预测状态机（摩擦轮起转确认 + 堵转退弹 + 热量门控）。
 */

#ifndef SHOOT_CONTROL_H
#define SHOOT_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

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
    float fric_target_rad_s;    /* 摩擦轮目标转速 [rad/s] */
    float fric_ready_tol_rad_s; /* 摩擦轮就绪容差 [rad/s] */
    float fric_ramp_rad_s2;     /* 摩擦轮斜坡加速度 [rad/s^2] */
    float feed_vel_rad_s;       /* 拨弹盘正转供弹转速 [rad/s] */
    float unjam_vel_rad_s;      /* 退弹反转转速 [rad/s]（取负值） */
    float jam_current_th;       /* 堵转判定电流阈值 */
    float jam_vel_th_rad_s;     /* 堵转判定低速阈值 [rad/s] */
    uint32_t jam_detect_ms;     /* 堵转持续确认时长 [ms] */
    uint32_t unjam_duration_ms; /* 退弹持续时长 [ms] */
    uint8_t max_unjam_retries;  /* 连续退弹最大次数，超限进入 FAULT */
    float heat_per_bullet;      /* 单发热量（17mm=10, 42mm=100） */
    float heat_margin;          /* 预留安全热量裕量（如 15.0） */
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
    bool bullet_fired_event; /* 外部测速/拨弹一格计数触发单发热量累加 */
} shoot_ctrl_in_t;

typedef struct
{
    shoot_state_t state;
    float fric_ref_rad_s;
    float feeder_ref_rad_s;
    float local_heat;
    bool heat_allow_fire;
    uint8_t unjam_count;
} shoot_ctrl_out_t;

typedef struct
{
    shoot_ctrl_cfg_t cfg;
    shoot_state_t state;
    float fric_ref_rad_s;
    float local_heat;
    uint32_t jam_timer_ms;
    uint32_t unjam_timer_ms;
    uint8_t unjam_retries;
    bool initialized;
} shoot_ctrl_t;

bool shoot_ctrl_init(shoot_ctrl_t *sc, const shoot_ctrl_cfg_t *cfg);
void shoot_ctrl_clear_fault(shoot_ctrl_t *sc);
bool shoot_ctrl_step(shoot_ctrl_t *sc, const shoot_ctrl_in_t *in, float dt_s, shoot_ctrl_out_t *out);

#endif
