/**
 * @file swerve.c
 * @brief 四舵轮正逆运动学实现（支持就近劣弧 + 驱动反转优化）。
 */

#include "swerve.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool swerve_init(swerve_t *s, const swerve_cfg_t *cfg)
{
    if (s == NULL || cfg == NULL ||
        cfg->wheel_radius_m <= 0.0f || cfg->half_wheelbase_m <= 0.0f || cfg->half_track_m <= 0.0f)
        return false;

    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    if (s->cfg.stop_speed_eps <= 0.0f)
        s->cfg.stop_speed_eps = 1e-3f;

    const float lx = cfg->half_wheelbase_m;
    const float ly = cfg->half_track_m;
    const float ox = cfg->center_offset_x_m;
    const float oy = cfg->center_offset_y_m;

    /* LF(+Lx,+Ly), RF(+Lx,-Ly), LB(-Lx,+Ly), RB(-Lx,-Ly)。 */
    s->wheel_pos[SWERVE_LF][0] =  lx - ox; s->wheel_pos[SWERVE_LF][1] =  ly - oy;
    s->wheel_pos[SWERVE_RF][0] =  lx - ox; s->wheel_pos[SWERVE_RF][1] = -ly - oy;
    s->wheel_pos[SWERVE_LB][0] = -lx - ox; s->wheel_pos[SWERVE_LB][1] =  ly - oy;
    s->wheel_pos[SWERVE_RB][0] = -lx - ox; s->wheel_pos[SWERVE_RB][1] = -ly - oy;

    s->valid = true;
    return true;
}

bool swerve_inverse(const swerve_t *s, float vx_m_s, float vy_m_s, float wz_rad_s,
                    const float cur_steer_rad[4],
                    float steer_rad_out[4], float drive_rad_s_out[4], float *scale_out)
{
    if (s == NULL || !s->valid || steer_rad_out == NULL || drive_rad_s_out == NULL ||
        !isfinite(vx_m_s) || !isfinite(vy_m_s) || !isfinite(wz_rad_s))
        return false;

    float max_omega = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float wx = vx_m_s - wz_rad_s * s->wheel_pos[i][1];
        const float wy = vy_m_s + wz_rad_s * s->wheel_pos[i][0];
        const float speed = hypotf(wx, wy);

        if (speed < s->cfg.stop_speed_eps)
        {
            steer_rad_out[i] = (cur_steer_rad != NULL) ? math_wrap_rad(cur_steer_rad[i]) : 0.0f;
            drive_rad_s_out[i] = 0.0f;
            continue;
        }

        float target_ang = atan2f(wy, wx);
        float omega = speed / s->cfg.wheel_radius_m;

        /* 劣弧反转优化：若目标舵角与当前舵角偏差超过 90 度，则反向 180 度并翻转驱动转速。 */
        if (cur_steer_rad != NULL)
        {
            const float diff = math_angle_diff_rad(target_ang, cur_steer_rad[i]);
            if (fabsf(diff) > MATH_HALF_PI)
            {
                target_ang = math_wrap_rad(target_ang + MATH_PI);
                omega = -omega;
            }
        }

        steer_rad_out[i] = target_ang;
        drive_rad_s_out[i] = omega;
        if (fabsf(omega) > max_omega)
            max_omega = fabsf(omega);
    }

    float scale = 1.0f;
    if (s->cfg.max_wheel_rad_s > 0.0f && max_omega > s->cfg.max_wheel_rad_s)
    {
        scale = s->cfg.max_wheel_rad_s / max_omega;
        for (uint8_t i = 0u; i < 4u; ++i)
            drive_rad_s_out[i] *= scale;
    }

    if (scale_out != NULL)
        *scale_out = scale;
    return true;
}

bool swerve_forward(const swerve_t *s, const float steer_rad[4], const float drive_rad_s[4],
                    float *vx_out, float *vy_out, float *wz_out)
{
    if (s == NULL || !s->valid || steer_rad == NULL || drive_rad_s == NULL ||
        vx_out == NULL || vy_out == NULL || wz_out == NULL)
        return false;

    float sum_vx = 0.0f;
    float sum_vy = 0.0f;
    float num_wz = 0.0f;
    float den_wz = 0.0f;

    float vwx[4];
    float vwy[4];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float v = drive_rad_s[i] * s->cfg.wheel_radius_m;
        vwx[i] = v * cosf(steer_rad[i]);
        vwy[i] = v * sinf(steer_rad[i]);
        sum_vx += vwx[i];
        sum_vy += vwy[i];
    }

    const float vx = 0.25f * sum_vx;
    const float vy = 0.25f * sum_vy;

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float rx = s->wheel_pos[i][0];
        const float ry = s->wheel_pos[i][1];
        num_wz += -ry * (vwx[i] - vx) + rx * (vwy[i] - vy);
        den_wz += rx * rx + ry * ry;
    }

    *vx_out = vx;
    *vy_out = vy;
    *wz_out = (den_wz > 1e-9f) ? (num_wz / den_wz) : 0.0f;
    return true;
}
