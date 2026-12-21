/**
 * @file lqr.c
 * @brief 通用状态反馈 LQR 与 1D/2D 增益调度实现。
 */

#include "lqr.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool lqr_init(lqr_t *lqr, uint8_t nx, uint8_t nu, const float *k_row_major)
{
    if (lqr == NULL || nx == 0u || nx > LQR_MAX_STATES || nu == 0u || nu > LQR_MAX_INPUTS)
        return false;

    memset(lqr, 0, sizeof(*lqr));
    lqr->nx = nx;
    lqr->nu = nu;
    if (k_row_major != NULL)
    {
        for (uint8_t i = 0u; i < nu; ++i)
        {
            for (uint8_t j = 0u; j < nx; ++j)
                lqr->k[i][j] = k_row_major[(size_t)i * nx + j];
        }
    }
    return true;
}

void lqr_set_limits(lqr_t *lqr, const float *u_min, const float *u_max)
{
    if (lqr == NULL || u_min == NULL || u_max == NULL)
        return;
    for (uint8_t i = 0u; i < lqr->nu; ++i)
    {
        lqr->u_min[i] = u_min[i];
        lqr->u_max[i] = u_max[i];
    }
    lqr->use_limits = true;
}

bool lqr_compute(const lqr_t *lqr, const float *x, const float *x_ref,
                 const float *u_ff, float *u_out, uint32_t *sat_mask_out)
{
    if (lqr == NULL || x == NULL || u_out == NULL || lqr->nx == 0u || lqr->nu == 0u)
        return false;

    uint32_t sat_mask = 0u;
    for (uint8_t i = 0u; i < lqr->nu; ++i)
    {
        float u = (u_ff != NULL) ? u_ff[i] : 0.0f;
        for (uint8_t j = 0u; j < lqr->nx; ++j)
        {
            const float err = x[j] - ((x_ref != NULL) ? x_ref[j] : 0.0f);
            if (!isfinite(err))
                return false;
            u -= lqr->k[i][j] * err;
        }
        if (lqr->use_limits && lqr->u_min[i] <= lqr->u_max[i])
        {
            if (u < lqr->u_min[i])
            {
                u = lqr->u_min[i];
                sat_mask |= (1u << i);
            }
            else if (u > lqr->u_max[i])
            {
                u = lqr->u_max[i];
                sat_mask |= (1u << i);
            }
        }
        u_out[i] = u;
    }

    if (sat_mask_out != NULL)
        *sat_mask_out = sat_mask;
    return true;
}

static bool find_bracket(const float *grid, uint8_t n, float q, uint8_t *i0, uint8_t *i1, float *t)
{
    if (grid == NULL || n == 0u || !isfinite(q))
        return false;
    for (uint8_t i = 1u; i < n; ++i)
    {
        if (grid[i] <= grid[i - 1u])
            return false;
    }
    if (n == 1u || q <= grid[0])
    {
        *i0 = 0u;
        *i1 = 0u;
        *t = 0.0f;
        return true;
    }
    if (q >= grid[n - 1u])
    {
        *i0 = (uint8_t)(n - 1u);
        *i1 = (uint8_t)(n - 1u);
        *t = 0.0f;
        return true;
    }
    for (uint8_t i = 0u; i < (uint8_t)(n - 1u); ++i)
    {
        if (q >= grid[i] && q <= grid[i + 1u])
        {
            *i0 = i;
            *i1 = (uint8_t)(i + 1u);
            *t = (q - grid[i]) / (grid[i + 1u] - grid[i]);
            return true;
        }
    }
    return false;
}

bool lqr_interp_1d(const float *points, uint8_t count, const float *gains,
                   uint8_t stride, float query, float *out_gain)
{
    if (gains == NULL || out_gain == NULL || stride == 0u)
        return false;
    uint8_t i0 = 0u, i1 = 0u;
    float t = 0.0f;
    if (!find_bracket(points, count, query, &i0, &i1, &t))
        return false;

    const float *g0 = &gains[(size_t)i0 * stride];
    const float *g1 = &gains[(size_t)i1 * stride];
    for (uint8_t k = 0u; k < stride; ++k)
        out_gain[k] = math_lerp(g0[k], g1[k], t);
    return true;
}

bool lqr_eval_poly(const float *coeffs, uint8_t degree, uint8_t stride,
                   float query, float *out_gain)
{
    if (coeffs == NULL || out_gain == NULL || stride == 0u || !isfinite(query))
        return false;

    const uint8_t terms = (uint8_t)(degree + 1u);
    for (uint8_t s = 0u; s < stride; ++s)
    {
        const float *c = &coeffs[(size_t)s * terms];
        float acc = c[degree];
        for (int16_t d = (int16_t)degree - 1; d >= 0; --d)
            acc = acc * query + c[d];
        out_gain[s] = acc;
    }
    return true;
}

bool lqr_interp_2d(const float *grid_x, uint8_t nx_grid,
                   const float *grid_y, uint8_t ny_grid,
                   const float *table, uint8_t stride,
                   float qx, float qy, float *out_gain)
{
    if (table == NULL || out_gain == NULL || stride == 0u)
        return false;
    uint8_t ix0 = 0u, ix1 = 0u, iy0 = 0u, iy1 = 0u;
    float tx = 0.0f, ty = 0.0f;
    if (!find_bracket(grid_x, nx_grid, qx, &ix0, &ix1, &tx) ||
        !find_bracket(grid_y, ny_grid, qy, &iy0, &iy1, &ty))
        return false;

    const float *g00 = &table[((size_t)iy0 * nx_grid + ix0) * stride];
    const float *g10 = &table[((size_t)iy0 * nx_grid + ix1) * stride];
    const float *g01 = &table[((size_t)iy1 * nx_grid + ix0) * stride];
    const float *g11 = &table[((size_t)iy1 * nx_grid + ix1) * stride];

    for (uint8_t k = 0u; k < stride; ++k)
    {
        const float gx0 = math_lerp(g00[k], g10[k], tx);
        const float gx1 = math_lerp(g01[k], g11[k], tx);
        out_gain[k] = math_lerp(gx0, gx1, ty);
    }
    return true;
}
