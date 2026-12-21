/**
 * @file differential.c
 * @brief 两轮差速底盘运动学与 2D 航位推算实现。
 */

#include "differential.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool diff_kin_init(diff_kin_t *d, const diff_cfg_t *cfg)
{
    if (d == NULL || cfg == NULL || cfg->wheel_radius_m <= 0.0f || cfg->track_width_m <= 0.0f)
        return false;
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    d->valid = true;
    return true;
}

bool diff_kin_inverse(const diff_kin_t *d, float vx_m_s, float wz_rad_s,
                      float *left_rad_s_out, float *right_rad_s_out, float *scale_out)
{
    if (d == NULL || !d->valid || left_rad_s_out == NULL || right_rad_s_out == NULL ||
        !isfinite(vx_m_s) || !isfinite(wz_rad_s))
        return false;

    const float half_b = 0.5f * d->cfg.track_width_m;
    float wl = (vx_m_s - wz_rad_s * half_b) / d->cfg.wheel_radius_m;
    float wr = (vx_m_s + wz_rad_s * half_b) / d->cfg.wheel_radius_m;

    float scale = 1.0f;
    const float max_w = fmaxf(fabsf(wl), fabsf(wr));
    if (d->cfg.max_wheel_rad_s > 0.0f && max_w > d->cfg.max_wheel_rad_s)
    {
        scale = d->cfg.max_wheel_rad_s / max_w;
        wl *= scale;
        wr *= scale;
    }

    *left_rad_s_out = wl;
    *right_rad_s_out = wr;
    if (scale_out != NULL)
        *scale_out = scale;
    return true;
}

bool diff_kin_forward(const diff_kin_t *d, float left_rad_s, float right_rad_s,
                      float *vx_out, float *wz_out)
{
    if (d == NULL || !d->valid || vx_out == NULL || wz_out == NULL ||
        !isfinite(left_rad_s) || !isfinite(right_rad_s))
        return false;

    const float vl = left_rad_s * d->cfg.wheel_radius_m;
    const float vr = right_rad_s * d->cfg.wheel_radius_m;
    *vx_out = 0.5f * (vl + vr);
    *wz_out = (vr - vl) / d->cfg.track_width_m;
    return true;
}

void odometry_2d_reset(odometry_2d_t *odom, float x_m, float y_m, float yaw_rad)
{
    if (odom == NULL)
        return;
    odom->x_m = isfinite(x_m) ? x_m : 0.0f;
    odom->y_m = isfinite(y_m) ? y_m : 0.0f;
    odom->yaw_rad = math_wrap_rad(yaw_rad);
    odom->vx_m_s = 0.0f;
    odom->wz_rad_s = 0.0f;
}

bool odometry_2d_update(odometry_2d_t *odom, const diff_kin_t *d,
                        float left_rad_s, float right_rad_s,
                        bool use_ext_yaw, float ext_yaw_rad, float dt_s)
{
    if (odom == NULL || d == NULL || !d->valid || !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    float vx = 0.0f;
    float wz = 0.0f;
    if (!diff_kin_forward(d, left_rad_s, right_rad_s, &vx, &wz))
        return false;

    const float prev_yaw = odom->yaw_rad;
    const float next_yaw = use_ext_yaw ? math_wrap_rad(ext_yaw_rad)
                                       : math_wrap_rad(prev_yaw + wz * dt_s);
    const float mid_yaw = math_wrap_rad(prev_yaw + 0.5f * math_angle_diff_rad(next_yaw, prev_yaw));

    const float ds = vx * dt_s;
    odom->x_m += ds * cosf(mid_yaw);
    odom->y_m += ds * sinf(mid_yaw);
    odom->yaw_rad = next_yaw;
    odom->vx_m_s = vx;
    odom->wz_rad_s = wz;
    return true;
}

void odometry_2d_to_goal(const odometry_2d_t *odom, float goal_x_m, float goal_y_m,
                         float *dist_m_out, float *heading_err_rad_out)
{
    if (odom == NULL)
        return;
    const float dx = goal_x_m - odom->x_m;
    const float dy = goal_y_m - odom->y_m;
    if (dist_m_out != NULL)
        *dist_m_out = hypotf(dx, dy);
    if (heading_err_rad_out != NULL)
        *heading_err_rad_out = math_angle_diff_rad(atan2f(dy, dx), odom->yaw_rad);
}
