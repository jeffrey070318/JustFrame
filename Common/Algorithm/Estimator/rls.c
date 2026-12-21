/**
 * @file rls.c
 * @brief 带保护门的在线递推最小二乘（RLS）实现。
 */

#include "rls.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool rls_init(rls_t *rls, const rls_cfg_t *cfg, const float *theta_init)
{
    if (rls == NULL || cfg == NULL || cfg->dim == 0u || cfg->dim > RLS_MAX_DIM ||
        !isfinite(cfg->lambda) || cfg->lambda <= 0.0f || cfg->lambda > 1.0f ||
        !isfinite(cfg->init_p_diag) || cfg->init_p_diag <= 0.0f)
        return false;

    memset(rls, 0, sizeof(*rls));
    rls->cfg = *cfg;
    rls->initialized = true;
    rls_reset(rls, theta_init);
    return true;
}

void rls_reset(rls_t *rls, const float *theta_init)
{
    if (rls == NULL || !rls->initialized)
        return;

    memset(rls->theta, 0, sizeof(rls->theta));
    memset(rls->p, 0, sizeof(rls->p));
    for (uint8_t i = 0u; i < rls->cfg.dim; ++i)
    {
        if (theta_init != NULL && isfinite(theta_init[i]))
            rls->theta[i] = theta_init[i];
        rls->p[i][i] = rls->cfg.init_p_diag;
    }
    rls->last_innov = 0.0f;
    rls->accept_count = 0u;
    rls->reject_count = 0u;
}

float rls_predict(const rls_t *rls, const float *phi)
{
    if (rls == NULL || !rls->initialized || phi == NULL)
        return 0.0f;
    float y = 0.0f;
    for (uint8_t i = 0u; i < rls->cfg.dim; ++i)
        y += rls->theta[i] * phi[i];
    return y;
}

bool rls_update(rls_t *rls, const float *phi, float y)
{
    if (rls == NULL || !rls->initialized || phi == NULL || !isfinite(y))
        return false;

    const uint8_t n = rls->cfg.dim;
    float phi_norm2 = 0.0f;
    for (uint8_t i = 0u; i < n; ++i)
    {
        if (!isfinite(phi[i]))
        {
            rls->reject_count += 1u;
            return false;
        }
        phi_norm2 += phi[i] * phi[i];
    }

    if (rls->cfg.min_phi_norm2 > 0.0f && phi_norm2 < rls->cfg.min_phi_norm2)
    {
        rls->reject_count += 1u;
        return false;
    }

    const float y_hat = rls_predict(rls, phi);
    const float innov = y - y_hat;
    rls->last_innov = innov;

    if (rls->cfg.max_abs_innov > 0.0f && fabsf(innov) > rls->cfg.max_abs_innov)
    {
        rls->reject_count += 1u;
        return false;
    }

    /* 计算 P*phi 与增益向量 K = (P*phi) / (lambda + phi^T * P * phi)。 */
    float p_phi[RLS_MAX_DIM] = {0};
    float denom = rls->cfg.lambda;
    for (uint8_t i = 0u; i < n; ++i)
    {
        float s = 0.0f;
        for (uint8_t j = 0u; j < n; ++j)
            s += rls->p[i][j] * phi[j];
        p_phi[i] = s;
        denom += phi[i] * s;
    }

    if (!isfinite(denom) || denom <= 1e-12f)
    {
        rls->reject_count += 1u;
        return false;
    }

    float k[RLS_MAX_DIM];
    float next_theta[RLS_MAX_DIM];
    for (uint8_t i = 0u; i < n; ++i)
    {
        k[i] = p_phi[i] / denom;
        next_theta[i] = rls->theta[i] + k[i] * innov;
        if (!isfinite(next_theta[i]))
        {
            rls->reject_count += 1u;
            return false;
        }
        if (rls->cfg.use_bounds &&
            (next_theta[i] < rls->cfg.theta_min[i] || next_theta[i] > rls->cfg.theta_max[i]))
        {
            rls->reject_count += 1u;
            return false;
        }
    }

    /* 试算下一拍协方差并对称化，若迹超限则拒绝更新。 */
    float next_p[RLS_MAX_DIM][RLS_MAX_DIM];
    const float inv_lam = 1.0f / rls->cfg.lambda;
    float trace = 0.0f;
    for (uint8_t i = 0u; i < n; ++i)
    {
        for (uint8_t j = 0u; j < n; ++j)
        {
            next_p[i][j] = (rls->p[i][j] - k[i] * p_phi[j]) * inv_lam;
            if (!isfinite(next_p[i][j]))
            {
                rls->reject_count += 1u;
                return false;
            }
        }
        trace += next_p[i][i];
    }

    if (rls->cfg.max_p_trace > 0.0f && trace > rls->cfg.max_p_trace)
    {
        rls->reject_count += 1u;
        return false;
    }

    for (uint8_t i = 0u; i < n; ++i)
    {
        rls->theta[i] = next_theta[i];
        for (uint8_t j = i; j < n; ++j)
        {
            const float sym = 0.5f * (next_p[i][j] + next_p[j][i]);
            rls->p[i][j] = sym;
            rls->p[j][i] = sym;
        }
    }

    rls->accept_count += 1u;
    return true;
}
