/**
 * @file trajectory_profile.h
 * @brief 梯形速度-加速度限制器与五次多项式（Minimum-Jerk）平滑轨迹规划器。
 */

#ifndef TRAJECTORY_PROFILE_H
#define TRAJECTORY_PROFILE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 速度+加速度双约束在线梯形位置跟踪器。 */
typedef struct
{
    float max_vel;
    float max_acc;
    float pos;
    float vel;
    bool initialized;
} trap_limiter_t;

bool trap_limiter_init(trap_limiter_t *tl, float max_vel, float max_acc, float init_pos);
void trap_limiter_reset(trap_limiter_t *tl, float pos, float vel);
float trap_limiter_step(trap_limiter_t *tl, float target_pos, float dt_s);

/* 五次多项式（位置/速度/加速度端点边界平滑）轨迹生成器。 */
typedef struct
{
    float coeff[6]; /* p(t) = c0 + c1*t + ... + c5*t^5 */
    float duration_s;
    bool valid;
} quintic_traj_t;

bool quintic_traj_plan(quintic_traj_t *tr, float p0, float v0, float a0,
                       float p1, float v1, float a1, float duration_s);

void quintic_traj_eval(const quintic_traj_t *tr, float t_s,
                       float *pos_out, float *vel_out, float *acc_out);


#ifdef __cplusplus
}
#endif

#endif
