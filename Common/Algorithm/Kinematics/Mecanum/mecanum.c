/**
 * @file mecanum.c
 * @brief 四轮麦克纳姆轮底盘雅可比预计算、正逆运动学与广义力分配实现。
 */

#include "mecanum.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define MECANUM_DET_REL_MIN 1e-6f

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
        !(det > MECANUM_DET_REL_MIN * diag_prod))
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

bool mecanum_init(mecanum_t *m, const mecanum_cfg_t *cfg)
{
    if (m == NULL)
        return false;
    memset(m, 0, sizeof(*m));

    if (cfg == NULL ||
        !isfinite(cfg->wheel_radius_m) || !(cfg->wheel_radius_m > 0.0f) ||
        !isfinite(cfg->half_wheelbase_m) || !(cfg->half_wheelbase_m > 0.0f) ||
        !isfinite(cfg->half_track_m) || !(cfg->half_track_m > 0.0f) ||
        !isfinite(cfg->center_offset_x_m) || !isfinite(cfg->center_offset_y_m) ||
        !isfinite(cfg->max_wheel_rad_s) || cfg->max_wheel_rad_s < 0.0f)
        return false;

    /* 轮序 LF / RF / LB / RB；s_i 为各轮滚子对应的 Y 轴牵引符号。 */
    const float inv_r = 1.0f / cfg->wheel_radius_m;
    const float lx = cfg->half_wheelbase_m;
    const float ly = cfg->half_track_m;
    const float x[4] = {lx, lx, -lx, -lx};
    const float y[4] = {ly, -ly, ly, -ly};
    const float s[4] = {-1.0f, 1.0f, 1.0f, -1.0f};

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float px = x[i] - cfg->center_offset_x_m;
        const float py = y[i] - cfg->center_offset_y_m;
        m->j[i][0] = inv_r;
        m->j[i][1] = s[i] * inv_r;
        m->j[i][2] = (s[i] * px - py) * inv_r;
    }

    float g[3][3] = {{0.0f}};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        for (uint8_t a = 0u; a < 3u; ++a)
        {
            for (uint8_t b = 0u; b < 3u; ++b)
                g[a][b] += m->j[i][a] * m->j[i][b];
        }
    }

    float g_inv[3][3];
    if (!invert_sym3(g, g_inv))
    {
        memset(m, 0, sizeof(*m));
        return false;
    }

    for (uint8_t a = 0u; a < 3u; ++a)
    {
        for (uint8_t i = 0u; i < 4u; ++i)
        {
            const float val = g_inv[a][0] * m->j[i][0] +
                              g_inv[a][1] * m->j[i][1] +
                              g_inv[a][2] * m->j[i][2];
            if (!isfinite(val))
            {
                memset(m, 0, sizeof(*m));
                return false;
            }
            m->j_pinv[a][i] = val;
        }
    }

    m->cfg = *cfg;
    m->valid = true;
    return true;
}

bool mecanum_inverse(const mecanum_t *m, float vx_m_s, float vy_m_s, float wz_rad_s,
                     float wheel_rad_s[4], float *scale_out)
{
    if (scale_out != NULL)
        *scale_out = 1.0f;

    if (m == NULL || !m->valid || wheel_rad_s == NULL ||
        !isfinite(vx_m_s) || !isfinite(vy_m_s) || !isfinite(wz_rad_s))
        return false;

    float peak = 0.0f;
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float w = m->j[i][0] * vx_m_s + m->j[i][1] * vy_m_s + m->j[i][2] * wz_rad_s;
        if (!isfinite(w))
            return false;
        wheel_rad_s[i] = w;
        const float mag = fabsf(w);
        if (mag > peak)
            peak = mag;
    }

    float scale = 1.0f;
    if (m->cfg.max_wheel_rad_s > 0.0f && peak > m->cfg.max_wheel_rad_s)
    {
        scale = m->cfg.max_wheel_rad_s / peak;
        for (uint8_t i = 0u; i < 4u; ++i)
            wheel_rad_s[i] *= scale;
    }

    if (scale_out != NULL)
        *scale_out = scale;
    return true;
}

bool mecanum_forward(const mecanum_t *m, const float wheel_rad_s[4],
                     float *vx_m_s, float *vy_m_s, float *wz_rad_s)
{
    if (m == NULL || !m->valid || wheel_rad_s == NULL ||
        vx_m_s == NULL || vy_m_s == NULL || wz_rad_s == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float w = wheel_rad_s[i];
        if (!isfinite(w))
            return false;
        out[0] += m->j_pinv[0][i] * w;
        out[1] += m->j_pinv[1][i] * w;
        out[2] += m->j_pinv[2][i] * w;
    }

    if (!isfinite(out[0]) || !isfinite(out[1]) || !isfinite(out[2]))
        return false;

    *vx_m_s = out[0];
    *vy_m_s = out[1];
    *wz_rad_s = out[2];
    return true;
}

bool mecanum_force_to_torque(const mecanum_t *m, float fx_n, float fy_n, float mz_nm,
                             float wheel_torque_nm[4])
{
    if (m == NULL || !m->valid || wheel_torque_nm == NULL ||
        !isfinite(fx_n) || !isfinite(fy_n) || !isfinite(mz_nm))
        return false;

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float tau = m->j_pinv[0][i] * fx_n + m->j_pinv[1][i] * fy_n + m->j_pinv[2][i] * mz_nm;
        if (!isfinite(tau))
            return false;
        wheel_torque_nm[i] = tau;
    }
    return true;
}

bool mecanum_torque_to_force(const mecanum_t *m, const float wheel_torque_nm[4],
                             float *fx_n, float *fy_n, float *mz_nm)
{
    if (m == NULL || !m->valid || wheel_torque_nm == NULL ||
        fx_n == NULL || fy_n == NULL || mz_nm == NULL)
        return false;

    float out[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        const float tau = wheel_torque_nm[i];
        if (!isfinite(tau))
            return false;
        out[0] += m->j[i][0] * tau;
        out[1] += m->j[i][1] * tau;
        out[2] += m->j[i][2] * tau;
    }

    if (!isfinite(out[0]) || !isfinite(out[1]) || !isfinite(out[2]))
        return false;

    *fx_n = out[0];
    *fy_n = out[1];
    *mz_nm = out[2];
    return true;
}
