/**
 * @file prbs_isid.c
 * @brief 7 级 PRBS 激励器与单轴积分型最小二乘参数辨识实现。
 */

#include "prbs_isid.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool prbs_gen_init(prbs_gen_t *gen, float amplitude, uint16_t hold_ticks, uint8_t seed)
{
    if (gen == NULL || !isfinite(amplitude) || amplitude <= 0.0f || hold_ticks == 0u)
        return false;

    memset(gen, 0, sizeof(*gen));
    gen->lfsr = (uint8_t)(seed & 0x7Fu);
    if (gen->lfsr == 0u)
        gen->lfsr = 0x5Au;
    gen->hold_ticks = hold_ticks;
    gen->amplitude = amplitude;
    gen->current_out = (gen->lfsr & 1u) ? amplitude : -amplitude;
    return true;
}

float prbs_gen_step(prbs_gen_t *gen)
{
    if (gen == NULL || gen->hold_ticks == 0u)
        return 0.0f;

    gen->tick_cnt += 1u;
    if (gen->tick_cnt >= gen->hold_ticks)
    {
        gen->tick_cnt = 0u;
        const uint8_t bit = (uint8_t)(((gen->lfsr >> 6) ^ (gen->lfsr >> 5)) & 1u);
        gen->lfsr = (uint8_t)(((gen->lfsr << 1) | bit) & 0x7Fu);
        if (gen->lfsr == 0u)
            gen->lfsr = 1u;
        gen->current_out = (gen->lfsr & 1u) ? gen->amplitude : -gen->amplitude;
    }
    return gen->current_out;
}

void isid_init(isid_estimator_t *est, float coulomb_vel_eps)
{
    if (est == NULL)
        return;
    memset(est, 0, sizeof(*est));
    est->coulomb_vel_eps = (isfinite(coulomb_vel_eps) && coulomb_vel_eps > 1e-4f)
                               ? coulomb_vel_eps
                               : 0.1f;
}

bool isid_add_sample(isid_estimator_t *est, float tau_nm, float omega_rad_s, float dt_s)
{
    if (est == NULL || !isfinite(tau_nm) || !isfinite(omega_rad_s) || !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    const float s_cur = tanhf(omega_rad_s / est->coulomb_vel_eps);
    if (!est->has_prev)
    {
        est->prev_omega = omega_rad_s;
        est->prev_tau = tau_nm;
        est->prev_sign = s_cur;
        est->has_prev = true;
        return true;
    }

    /* 梯形积分消除角速度微分噪声。 */
    const double phi[4] = {
        (double)(omega_rad_s - est->prev_omega),
        0.5 * (double)(omega_rad_s + est->prev_omega) * (double)dt_s,
        0.5 * (double)(s_cur + est->prev_sign) * (double)dt_s,
        (double)dt_s,
    };
    const double y = 0.5 * (double)(tau_nm + est->prev_tau) * (double)dt_s;

    for (uint8_t r = 0u; r < 4u; ++r)
    {
        est->atb[r] += phi[r] * y;
        for (uint8_t c = 0u; c < 4u; ++c)
            est->ata[r][c] += phi[r] * phi[c];
    }
    est->sum_y += y;
    est->sum_y2 += y * y;
    est->count += 1u;

    est->prev_omega = omega_rad_s;
    est->prev_tau = tau_nm;
    est->prev_sign = s_cur;
    return true;
}

static bool solve_4x4(const double a_in[4][4], const double b_in[4], double x_out[4])
{
    double m[4][5];
    for (uint8_t r = 0u; r < 4u; ++r)
    {
        for (uint8_t c = 0u; c < 4u; ++c)
            m[r][c] = a_in[r][c];
        m[r][4] = b_in[r];
    }

    for (uint8_t col = 0u; col < 4u; ++col)
    {
        uint8_t pivot = col;
        double max_abs = fabs(m[col][col]);
        for (uint8_t r = (uint8_t)(col + 1u); r < 4u; ++r)
        {
            if (fabs(m[r][col]) > max_abs)
            {
                max_abs = fabs(m[r][col]);
                pivot = r;
            }
        }
        if (max_abs < 1e-14)
            return false;

        if (pivot != col)
        {
            for (uint8_t c = col; c < 5u; ++c)
            {
                const double tmp = m[col][c];
                m[col][c] = m[pivot][c];
                m[pivot][c] = tmp;
            }
        }

        const double div = m[col][col];
        for (uint8_t c = col; c < 5u; ++c)
            m[col][c] /= div;

        for (uint8_t r = 0u; r < 4u; ++r)
        {
            if (r == col)
                continue;
            const double factor = m[r][col];
            for (uint8_t c = col; c < 5u; ++c)
                m[r][c] -= factor * m[col][c];
        }
    }

    for (uint8_t r = 0u; r < 4u; ++r)
        x_out[r] = m[r][4];
    return true;
}

bool isid_solve(const isid_estimator_t *est, isid_result_t *out)
{
    if (est == NULL || out == NULL || est->count < 16u)
        return false;

    memset(out, 0, sizeof(*out));
    double theta[4] = {0};
    if (!solve_4x4(est->ata, est->atb, theta))
        return false;

    /* 计算残差平方和 RSS = y^T y - theta^T A^T y 与样本方差以输出 VAF 质量指标。 */
    double fitted = 0.0;
    for (uint8_t i = 0u; i < 4u; ++i)
        fitted += theta[i] * est->atb[i];

    const double rss = fmax(0.0, est->sum_y2 - fitted);
    const double mean_y = est->sum_y / (double)est->count;
    const double tss = fmax(1e-12, est->sum_y2 - (double)est->count * mean_y * mean_y);
    const double vaf = (1.0 - rss / tss) * 100.0;

    out->j_kg_m2 = (float)theta[0];
    out->b_nm_s_rad = (float)theta[1];
    out->tau_c_nm = (float)theta[2];
    out->tau_0_nm = (float)theta[3];
    out->vaf_percent = (float)fmax(0.0, fmin(100.0, vaf));
    out->sample_count = est->count;
    out->valid = isfinite(out->j_kg_m2) && isfinite(out->b_nm_s_rad);
    return out->valid;
}
