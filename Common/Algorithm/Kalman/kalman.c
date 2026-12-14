/**
 * @file kalman.c
 * @brief 静态维度离散线性卡尔曼滤波器纯 C 实现（列主元高斯-约当求逆）。
 */

#include "kalman.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 小维度（<= 6x6）列主元高斯-约当矩阵求逆，奇异矩阵返回 false。 */
static bool mat_invert(const float in[KALMAN_MAX_DIM][KALMAN_MAX_DIM],
                       float out[KALMAN_MAX_DIM][KALMAN_MAX_DIM], uint8_t n)
{
    float aug[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    for (uint8_t i = 0u; i < n; ++i)
    {
        for (uint8_t j = 0u; j < n; ++j)
        {
            aug[i][j] = in[i][j];
            out[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }

    for (uint8_t col = 0u; col < n; ++col)
    {
        uint8_t pivot_row = col;
        float max_val = fabsf(aug[col][col]);
        for (uint8_t r = (uint8_t)(col + 1u); r < n; ++r)
        {
            const float v = fabsf(aug[r][col]);
            if (v > max_val)
            {
                max_val = v;
                pivot_row = r;
            }
        }
        if (!isfinite(max_val) || max_val < 1e-9f)
            return false;

        if (pivot_row != col)
        {
            for (uint8_t c = 0u; c < n; ++c)
            {
                float tmp = aug[col][c];
                aug[col][c] = aug[pivot_row][c];
                aug[pivot_row][c] = tmp;

                tmp = out[col][c];
                out[col][c] = out[pivot_row][c];
                out[pivot_row][c] = tmp;
            }
        }

        const float inv_pivot = 1.0f / aug[col][col];
        for (uint8_t c = 0u; c < n; ++c)
        {
            aug[col][c] *= inv_pivot;
            out[col][c] *= inv_pivot;
        }

        for (uint8_t r = 0u; r < n; ++r)
        {
            if (r == col)
                continue;
            const float factor = aug[r][col];
            if (factor == 0.0f)
                continue;
            for (uint8_t c = 0u; c < n; ++c)
            {
                aug[r][c] -= factor * aug[col][c];
                out[r][c] -= factor * out[col][c];
            }
        }
    }
    return true;
}

bool kalman_init(kalman_t *kf, uint8_t nx, uint8_t nz, uint8_t nu)
{
    if (kf == NULL || nx == 0u || nx > KALMAN_MAX_DIM ||
        nz == 0u || nz > KALMAN_MAX_DIM || nu > KALMAN_MAX_DIM)
        return false;

    memset(kf, 0, sizeof(*kf));
    kf->nx = nx;
    kf->nz = nz;
    kf->nu = nu;

    for (uint8_t i = 0u; i < nx; ++i)
    {
        kf->f[i][i] = 1.0f;
        kf->p[i][i] = 1.0f;
    }
    for (uint8_t i = 0u; i < nz && i < nx; ++i)
        kf->h[i][i] = 1.0f;

    kf->initialized = true;
    return true;
}

bool kalman_predict(kalman_t *kf, const float *u)
{
    if (kf == NULL || !kf->initialized || (kf->nu > 0u && u == NULL))
        return false;

    const uint8_t nx = kf->nx;
    const uint8_t nu = kf->nu;
    float x_next[KALMAN_MAX_DIM] = {0};
    float fp[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    float p_next[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};

    for (uint8_t i = 0u; i < nx; ++i)
    {
        float sum = 0.0f;
        for (uint8_t j = 0u; j < nx; ++j)
            sum += kf->f[i][j] * kf->x[j];
        for (uint8_t j = 0u; j < nu; ++j)
            sum += kf->b[i][j] * u[j];
        if (!isfinite(sum))
            return false;
        x_next[i] = sum;
    }

    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nx; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < nx; ++k)
                sum += kf->f[i][k] * kf->p[k][j];
            fp[i][j] = sum;
        }
    }

    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nx; ++j)
        {
            float sum = kf->q[i][j];
            for (uint8_t k = 0u; k < nx; ++k)
                sum += fp[i][k] * kf->f[j][k];
            if (!isfinite(sum))
                return false;
            p_next[i][j] = sum;
        }
    }

    memcpy(kf->x, x_next, (size_t)nx * sizeof(float));
    memcpy(kf->p, p_next, sizeof(kf->p));
    return true;
}

bool kalman_correct(kalman_t *kf, const float *z)
{
    if (kf == NULL || !kf->initialized || z == NULL)
        return false;

    const uint8_t nx = kf->nx;
    const uint8_t nz = kf->nz;

    float y[KALMAN_MAX_DIM] = {0};
    for (uint8_t i = 0u; i < nz; ++i)
    {
        if (!isfinite(z[i]))
            return false;
        float hx = 0.0f;
        for (uint8_t j = 0u; j < nx; ++j)
            hx += kf->h[i][j] * kf->x[j];
        y[i] = z[i] - hx;
    }

    /* P * H^T (nx x nz) */
    float pht[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nz; ++j)
        {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < nx; ++k)
                sum += kf->p[i][k] * kf->h[j][k];
            pht[i][j] = sum;
        }
    }

    /* S = H * P * H^T + R (nz x nz) */
    float s[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    for (uint8_t i = 0u; i < nz; ++i)
    {
        for (uint8_t j = 0u; j < nz; ++j)
        {
            float sum = kf->r[i][j];
            for (uint8_t k = 0u; k < nx; ++k)
                sum += kf->h[i][k] * pht[k][j];
            s[i][j] = sum;
        }
    }

    float s_inv[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    if (!mat_invert(s, s_inv, nz))
        return false;

    /* K = P * H^T * S^-1 (nx x nz) */
    float k_gain[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nz; ++j)
        {
            float sum = 0.0f;
            for (uint8_t m = 0u; m < nz; ++m)
                sum += pht[i][m] * s_inv[m][j];
            k_gain[i][j] = sum;
        }
    }

    float x_next[KALMAN_MAX_DIM] = {0};
    for (uint8_t i = 0u; i < nx; ++i)
    {
        float sum = kf->x[i];
        for (uint8_t j = 0u; j < nz; ++j)
            sum += k_gain[i][j] * y[j];
        if (!isfinite(sum))
            return false;
        x_next[i] = sum;
    }

    /* P = (I - K * H) * P */
    float i_kh[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nx; ++j)
        {
            float kh = 0.0f;
            for (uint8_t m = 0u; m < nz; ++m)
                kh += k_gain[i][m] * kf->h[m][j];
            i_kh[i][j] = ((i == j) ? 1.0f : 0.0f) - kh;
        }
    }

    float p_next[KALMAN_MAX_DIM][KALMAN_MAX_DIM] = {{0}};
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nx; ++j)
        {
            float sum = 0.0f;
            for (uint8_t m = 0u; m < nx; ++m)
                sum += i_kh[i][m] * kf->p[m][j];
            if (!isfinite(sum))
                return false;
            p_next[i][j] = sum;
        }
    }

    /* 保持协方差矩阵对称，抑制浮点舍入漂移。 */
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = (uint8_t)(i + 1u); j < nx; ++j)
        {
            const float avg = 0.5f * (p_next[i][j] + p_next[j][i]);
            p_next[i][j] = avg;
            p_next[j][i] = avg;
        }
    }

    memcpy(kf->x, x_next, (size_t)nx * sizeof(float));
    memcpy(kf->p, p_next, sizeof(kf->p));
    return true;
}
