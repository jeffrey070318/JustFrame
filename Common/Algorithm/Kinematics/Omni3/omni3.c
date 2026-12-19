/**
 * @file omni3.c
 * @brief 三轮 120° 全向轮底盘雅可比预计算、正逆运动学与广义力分配实现。
 */

#include "omni3.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define OMNI3_DET_REL_MIN 1e-6f

static bool invert_mat3(const float m[3][3], float inv[3][3])
{
    const float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const float c10 = m[0][2] * m[2][1] - m[0][1] * m[2][2];
    const float c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    const float c12 = m[0][1] * m[2][0] - m[0][0] * m[2][1];
    const float c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    const float c21 = m[0][2] * m[1][0] - m[0][0] * m[1][2];
    const float c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];

    const float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    float scale = 1.0f;
    for (uint8_t i = 0u; i < 3u; ++i)
        scale *= sqrtf(m[i][0] * m[i][0] + m[i][1] * m[i][1] + m[i][2] * m[i][2]);

    if (!isfinite(det) || !isfinite(scale) || !(scale > 0.0f) ||
        !(fabsf(det) > OMNI3_DET_REL_MIN * scale))
        return false;

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[0][1] = c10 * inv_det;
    inv[0][2] = c20 * inv_det;
    inv[1][0] = c01 * inv_det;
    inv[1][1] = c11 * inv_det;
    inv[1][2] = c21 * inv_det;
    inv[2][0] = c02 * inv_det;
    inv[2][1] = c12 * inv_det;
    inv[2][2] = c22 * inv_det;
    return true;
}

bool omni3_init(omni3_t *o, const omni3_cfg_t *cfg)
{
    if (o == NULL)
        return false;
    memset(o, 0, sizeof(*o));

    if (cfg == NULL ||
        !isfinite(cfg->wheel_radius_m) || !(cfg->wheel_radius_m > 0.0f) ||
        !isfinite(cfg->chassis_radius_m) || !(cfg->chassis_radius_m > 0.0f) ||
        !isfinite(cfg->wheel0_azimuth_rad) ||
        !isfinite(cfg->center_offset_x_m) || !isfinite(cfg->center_offset_y_m) ||
        !isfinite(cfg->max_wheel_rad_s) || cfg->max_wheel_rad_s < 0.0f)
        return false;

    const float inv_r = 1.0f / cfg->wheel_radius_m;
    const float step = MATH_TWO_PI / 3.0f;
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const float phi = cfg->wheel0_azimuth_rad + (float)i * step;
        const float c = cosf(phi);
        const float s = sinf(phi);
        const float px = cfg->chassis_radius_m * c - cfg->center_offset_x_m;
        const float py = cfg->chassis_radius_m * s - cfg->center_offset_y_m;
        const float tx = -s;
        const float ty = c;
        o->j[i][0] = tx * inv_r;
        o->j[i][1] = ty * inv_r;
        o->j[i][2] = (px * ty - py * tx) * inv_r;
    }

    if (!invert_mat3(o->j, o->j_inv))
    {
        memset(o, 0, sizeof(*o));
        return false;
    }

    o->cfg = *cfg;
    o->valid = true;
    return true;
}

bool omni3_inverse(const omni3_t *o, float vx_m_s, float vy_m_s, float wz_rad_s,
                   float wheel_rad_s[3], float *scale_out)
{
    if (scale_out != NULL)
        *scale_out = 1.0f;

    if (o == NULL || !o->valid || wheel_rad_s == NULL ||
        !isfinite(vx_m_s) || !isfinite(vy_m_s) || !isfinite(wz_rad_s))
        return false;

    float peak = 0.0f;
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const float w = o->j[i][0] * vx_m_s + o->j[i][1] * vy_m_s + o->j[i][2] * wz_rad_s;
        if (!isfinite(w))
            return false;
        wheel_rad_s[i] = w;
        const float mag = fabsf(w);
        if (mag > peak)
            peak = mag;
    }

    float scale = 1.0f;
    if (o->cfg.max_wheel_rad_s > 0.0f && peak > o->cfg.max_wheel_rad_s)
    {
        scale = o->cfg.max_wheel_rad_s / peak;
        for (uint8_t i = 0u; i < 3u; ++i)
            wheel_rad_s[i] *= scale;
    }

    if (scale_out != NULL)
        *scale_out = scale;
    return true;
}

bool omni3_forward(const omni3_t *o, const float wheel_rad_s[3],
                   float *vx_m_s, float *vy_m_s, float *wz_rad_s)
{
    if (o == NULL || !o->valid || wheel_rad_s == NULL ||
        vx_m_s == NULL || vy_m_s == NULL || wz_rad_s == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const float w = wheel_rad_s[i];
        if (!isfinite(w))
            return false;
        out[0] += o->j_inv[0][i] * w;
        out[1] += o->j_inv[1][i] * w;
        out[2] += o->j_inv[2][i] * w;
    }

    if (!isfinite(out[0]) || !isfinite(out[1]) || !isfinite(out[2]))
        return false;

    *vx_m_s = out[0];
    *vy_m_s = out[1];
    *wz_rad_s = out[2];
    return true;
}

bool omni3_force_to_torque(const omni3_t *o, float fx_n, float fy_n, float mz_nm,
                           float wheel_torque_nm[3])
{
    if (o == NULL || !o->valid || wheel_torque_nm == NULL ||
        !isfinite(fx_n) || !isfinite(fy_n) || !isfinite(mz_nm))
        return false;

    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const float tau = o->j_inv[0][i] * fx_n + o->j_inv[1][i] * fy_n + o->j_inv[2][i] * mz_nm;
        if (!isfinite(tau))
            return false;
        wheel_torque_nm[i] = tau;
    }
    return true;
}

bool omni3_torque_to_force(const omni3_t *o, const float wheel_torque_nm[3],
                           float *fx_n, float *fy_n, float *mz_nm)
{
    if (o == NULL || !o->valid || wheel_torque_nm == NULL ||
        fx_n == NULL || fy_n == NULL || mz_nm == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const float tau = wheel_torque_nm[i];
        if (!isfinite(tau))
            return false;
        out[0] += o->j[i][0] * tau;
        out[1] += o->j[i][1] * tau;
        out[2] += o->j[i][2] * tau;
    }

    if (!isfinite(out[0]) || !isfinite(out[1]) || !isfinite(out[2]))
        return false;

    *fx_n = out[0];
    *fy_n = out[1];
    *mz_nm = out[2];
    return true;
}
