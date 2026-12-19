/**
 * @file omni4.c
 * @brief 四轮全向轮底盘雅可比预计算、正逆运动学与广义力分配实现。
 */

#include "omni4.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define OMNI4_SQRT1_2     0.70710678118654752440f
#define OMNI4_DET_REL_MIN 1e-6f

static bool invert_sym3(const float g[3][3], float inv[3][3])
{
    const float c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
    const float c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
    const float c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
    const float c11 = g[0][0] * g[2][2] - g[0][2] * g[2][0];
    const float c12 = g[0][1] * g[2][0] - g[0][0] * g[2][1];
    const float c22 = g[0][0] * g[1][1] - g[0][1] * g[1][0];

    const float det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
    const float diag_prod = g[0][0] * g[1][1] * g[2][2];
    if (!isfinite(det) || !isfinite(diag_prod) ||
        !(g[0][0] > 0.0f && g[1][1] > 0.0f && g[2][2] > 0.0f) ||
        !(det > OMNI4_DET_REL_MIN * diag_prod))
        return false;

    const float inv_det = 1.0f / det;
    inv[0][0] = c00 * inv_det;
    inv[0][1] = c01 * inv_det;
    inv[0][2] = c02 * inv_det;
    inv[1][0] = inv[0][1];
    inv[1][1] = c11 * inv_det;
    inv[1][2] = c12 * inv_det;
    inv[2][0] = inv[0][2];
    inv[2][1] = inv[1][2];
    inv[2][2] = c22 * inv_det;
    return true;
}

static void set_row(float row[3], float px, float py, float tx, float ty, float inv_r)
{
    row[0] = tx * inv_r;
    row[1] = ty * inv_r;
    row[2] = (px * ty - py * tx) * inv_r;
}

static bool build_jacobian(omni4_t *o, const omni4_cfg_t *cfg)
{
    const float inv_r = 1.0f / cfg->wheel_radius_m;
    const float lx = cfg->half_wheelbase_m;
    const float ly = cfg->half_track_m;
    const float cx = cfg->center_offset_x_m;
    const float cy = cfg->center_offset_y_m;

    if (cfg->layout == OMNI4_LAYOUT_X_45)
    {
        const float x[4] = {lx, lx, -lx, -lx};
        const float y[4] = {ly, -ly, ly, -ly};
        const float tx[4] = {-OMNI4_SQRT1_2, OMNI4_SQRT1_2, -OMNI4_SQRT1_2, OMNI4_SQRT1_2};
        const float ty[4] = {OMNI4_SQRT1_2, OMNI4_SQRT1_2, -OMNI4_SQRT1_2, -OMNI4_SQRT1_2};
        for (uint8_t i = 0u; i < 4u; ++i)
            set_row(o->j[i], x[i] - cx, y[i] - cy, tx[i], ty[i], inv_r);
        return true;
    }

    if (cfg->layout == OMNI4_LAYOUT_X_RADIAL)
    {
        const float inv_rad = 1.0f / hypotf(lx, ly);
        const float x[4] = {lx, lx, -lx, -lx};
        const float y[4] = {ly, -ly, ly, -ly};
        for (uint8_t i = 0u; i < 4u; ++i)
            set_row(o->j[i], x[i] - cx, y[i] - cy, -y[i] * inv_rad, x[i] * inv_rad, inv_r);
        return true;
    }

    if (cfg->layout == OMNI4_LAYOUT_PLUS)
    {
        const float x[4] = {lx, 0.0f, -lx, 0.0f};
        const float y[4] = {0.0f, ly, 0.0f, -ly};
        const float tx[4] = {0.0f, -1.0f, 0.0f, 1.0f};
        const float ty[4] = {1.0f, 0.0f, -1.0f, 0.0f};
        for (uint8_t i = 0u; i < 4u; ++i)
            set_row(o->j[i], x[i] - cx, y[i] - cy, tx[i], ty[i], inv_r);
        return true;
    }

    return false;
}

bool omni4_init(omni4_t *o, const omni4_cfg_t *cfg)
{
    if (o == NULL)
        return false;
    memset(o, 0, sizeof(*o));

    if (cfg == NULL ||
        !isfinite(cfg->wheel_radius_m) || !(cfg->wheel_radius_m > 0.0f) ||
        !isfinite(cfg->half_wheelbase_m) || !(cfg->half_wheelbase_m > 0.0f) ||
        !isfinite(cfg->half_track_m) || !(cfg->half_track_m > 0.0f) ||
        !isfinite(cfg->center_offset_x_m) || !isfinite(cfg->center_offset_y_m) ||
        !isfinite(cfg->max_wheel_rad_s) || cfg->max_wheel_rad_s < 0.0f)
        return false;

    if (!build_jacobian(o, cfg))
    {
        memset(o, 0, sizeof(*o));
        return false;
    }

    float g[3][3] = {{0.0f}};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        for (uint8_t a = 0u; a < 3u; ++a)
        {
            for (uint8_t b = 0u; b < 3u; ++b)
                g[a][b] += o->j[i][a] * o->j[i][b];
        }
    }

    float g_inv[3][3];
    if (!invert_sym3(g, g_inv))
    {
        memset(o, 0, sizeof(*o));
        return false;
    }

    for (uint8_t a = 0u; a < 3u; ++a)
    {
        for (uint8_t i = 0u; i < 4u; ++i)
        {
            const float val = g_inv[a][0] * o->j[i][0] +
                              g_inv[a][1] * o->j[i][1] +
                              g_inv[a][2] * o->j[i][2];
            if (!isfinite(val))
            {
                memset(o, 0, sizeof(*o));
                return false;
            }
            o->j_pinv[a][i] = val;
        }
    }

    o->cfg = *cfg;
    o->valid = true;
    return true;
}

bool omni4_inverse(const omni4_t *o, float vx_m_s, float vy_m_s, float wz_rad_s,
                   float wheel_rad_s[4], float *scale_out)
{
    if (scale_out != NULL)
        *scale_out = 1.0f;

    if (o == NULL || !o->valid || wheel_rad_s == NULL ||
        !isfinite(vx_m_s) || !isfinite(vy_m_s) || !isfinite(wz_rad_s))
        return false;

    float peak = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i)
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
        for (uint8_t i = 0u; i < 4u; ++i)
            wheel_rad_s[i] *= scale;
    }

    if (scale_out != NULL)
        *scale_out = scale;
    return true;
}

bool omni4_forward(const omni4_t *o, const float wheel_rad_s[4],
                   float *vx_m_s, float *vy_m_s, float *wz_rad_s)
{
    if (o == NULL || !o->valid || wheel_rad_s == NULL ||
        vx_m_s == NULL || vy_m_s == NULL || wz_rad_s == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float w = wheel_rad_s[i];
        if (!isfinite(w))
            return false;
        out[0] += o->j_pinv[0][i] * w;
        out[1] += o->j_pinv[1][i] * w;
        out[2] += o->j_pinv[2][i] * w;
    }

    if (!isfinite(out[0]) || !isfinite(out[1]) || !isfinite(out[2]))
        return false;

    *vx_m_s = out[0];
    *vy_m_s = out[1];
    *wz_rad_s = out[2];
    return true;
}

bool omni4_force_to_torque(const omni4_t *o, float fx_n, float fy_n, float mz_nm,
                           float wheel_torque_nm[4])
{
    if (o == NULL || !o->valid || wheel_torque_nm == NULL ||
        !isfinite(fx_n) || !isfinite(fy_n) || !isfinite(mz_nm))
        return false;

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float tau = o->j_pinv[0][i] * fx_n + o->j_pinv[1][i] * fy_n + o->j_pinv[2][i] * mz_nm;
        if (!isfinite(tau))
            return false;
        wheel_torque_nm[i] = tau;
    }
    return true;
}

bool omni4_torque_to_force(const omni4_t *o, const float wheel_torque_nm[4],
                           float *fx_n, float *fy_n, float *mz_nm)
{
    if (o == NULL || !o->valid || wheel_torque_nm == NULL ||
        fx_n == NULL || fy_n == NULL || mz_nm == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i)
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
