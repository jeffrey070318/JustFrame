/**
 * @file trajectory_profile.c
 * @brief 梯形轨迹限制器与五次多项式轨迹规划实现。
 */

#include "trajectory_profile.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool trap_limiter_init(trap_limiter_t *tl, float max_vel, float max_acc, float init_pos)
{
    if (tl == NULL || max_vel <= 0.0f || max_acc <= 0.0f || !isfinite(init_pos))
        return false;
    memset(tl, 0, sizeof(*tl));
    tl->max_vel = max_vel;
    tl->max_acc = max_acc;
    tl->pos = init_pos;
    tl->initialized = true;
    return true;
}

void trap_limiter_reset(trap_limiter_t *tl, float pos, float vel)
{
    if (tl == NULL)
        return;
    tl->pos = isfinite(pos) ? pos : 0.0f;
    tl->vel = isfinite(vel) ? vel : 0.0f;
}

float trap_limiter_step(trap_limiter_t *tl, float target_pos, float dt_s)
{
    if (tl == NULL || !tl->initialized || !isfinite(target_pos) || !isfinite(dt_s) || dt_s <= 0.0f)
        return (tl != NULL) ? tl->pos : 0.0f;

    const float err = target_pos - tl->pos;
    /* 依据剩余制动距离 v^2 = 2*a*|err| 确定当前期望速度上限。 */
    const float brake_v = sqrtf(2.0f * tl->max_acc * fabsf(err));
    const float v_des = math_sign(err) * fminf(tl->max_vel, brake_v);
    const float dv = math_abs_clamp(v_des - tl->vel, tl->max_acc * dt_s);
    tl->vel = math_abs_clamp(tl->vel + dv, tl->max_vel);
    const float next_pos = tl->pos + tl->vel * dt_s;

    /* 一步内即可抵达且接近零速时精确落位，防止微小振荡。 */
    if ((err * (target_pos - next_pos) <= 0.0f) && fabsf(tl->vel) <= tl->max_acc * dt_s * 1.5f)
    {
        tl->pos = target_pos;
        tl->vel = 0.0f;
    }
    else
    {
        tl->pos = next_pos;
    }
    return tl->pos;
}

bool quintic_traj_plan(quintic_traj_t *tr, float p0, float v0, float a0,
                       float p1, float v1, float a1, float duration_s)
{
    if (tr == NULL || !isfinite(duration_s) || duration_s <= 1e-5f)
        return false;

    const float T = duration_s;
    const float T2 = T * T;
    const float T3 = T2 * T;
    const float T4 = T3 * T;
    const float T5 = T4 * T;

    const float dp = p1 - p0;
    tr->coeff[0] = p0;
    tr->coeff[1] = v0;
    tr->coeff[2] = 0.5f * a0;
    tr->coeff[3] = (20.0f * dp - (8.0f * v1 + 12.0f * v0) * T - (3.0f * a0 - a1) * T2) / (2.0f * T3);
    tr->coeff[4] = (-30.0f * dp + (14.0f * v1 + 16.0f * v0) * T + (3.0f * a0 - 2.0f * a1) * T2) / (2.0f * T4);
    tr->coeff[5] = (12.0f * dp - 6.0f * (v1 + v0) * T + (a1 - a0) * T2) / (2.0f * T5);
    tr->duration_s = duration_s;
    tr->valid = true;
    return true;
}

void quintic_traj_eval(const quintic_traj_t *tr, float t_s,
                       float *pos_out, float *vel_out, float *acc_out)
{
    if (tr == NULL || !tr->valid)
        return;

    const float t = math_clamp(t_s, 0.0f, tr->duration_s);
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float t4 = t3 * t;
    const float t5 = t4 * t;
    const float *c = tr->coeff;

    if (pos_out != NULL)
        *pos_out = c[0] + c[1] * t + c[2] * t2 + c[3] * t3 + c[4] * t4 + c[5] * t5;
    if (vel_out != NULL)
        *vel_out = c[1] + 2.0f * c[2] * t + 3.0f * c[3] * t2 + 4.0f * c[4] * t3 + 5.0f * c[5] * t4;
    if (acc_out != NULL)
        *acc_out = 2.0f * c[2] + 6.0f * c[3] * t + 12.0f * c[4] * t2 + 20.0f * c[5] * t3;
}
