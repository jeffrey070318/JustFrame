/**
 * @file mimo_leso.c
 * @brief 多变量线性扩张状态观测器实现。
 */

#include "mimo_leso.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool mimo_leso_init(mimo_leso_t *obs, uint8_t nz, uint8_t nu, uint8_t ny,
                    const float *a_rm, const float *b_rm, const float *c_rm, const float *l_rm)
{
    if (obs == NULL || nz == 0u || nz > MIMO_LESO_MAX_NZ ||
        nu == 0u || nu > MIMO_LESO_MAX_NU || ny == 0u || ny > MIMO_LESO_MAX_NY ||
        a_rm == NULL || b_rm == NULL || c_rm == NULL || l_rm == NULL)
        return false;

    memset(obs, 0, sizeof(*obs));
    obs->nz = nz;
    obs->nu = nu;
    obs->ny = ny;

    for (uint8_t i = 0u; i < nz; ++i)
    {
        for (uint8_t j = 0u; j < nz; ++j)
            obs->a[i][j] = a_rm[(size_t)i * nz + j];
        for (uint8_t j = 0u; j < nu; ++j)
            obs->b[i][j] = b_rm[(size_t)i * nu + j];
        for (uint8_t j = 0u; j < ny; ++j)
            obs->l[i][j] = l_rm[(size_t)i * ny + j];
    }
    for (uint8_t i = 0u; i < ny; ++i)
    {
        for (uint8_t j = 0u; j < nz; ++j)
            obs->c[i][j] = c_rm[(size_t)i * nz + j];
    }

    obs->initialized = true;
    return true;
}

void mimo_leso_reset(mimo_leso_t *obs, const float *z_init)
{
    if (obs == NULL || !obs->initialized)
        return;
    memset(obs->z, 0, sizeof(obs->z));
    if (z_init != NULL)
        memcpy(obs->z, z_init, (size_t)obs->nz * sizeof(float));
}

bool mimo_leso_step(mimo_leso_t *obs, const float *u, const float *y, float dt_s)
{
    if (obs == NULL || !obs->initialized || u == NULL || y == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    float innov[MIMO_LESO_MAX_NY];
    for (uint8_t i = 0u; i < obs->ny; ++i)
    {
        float cz = 0.0f;
        for (uint8_t j = 0u; j < obs->nz; ++j)
            cz += obs->c[i][j] * obs->z[j];
        innov[i] = y[i] - cz;
    }

    float z_next[MIMO_LESO_MAX_NZ];
    for (uint8_t i = 0u; i < obs->nz; ++i)
    {
        float dz = 0.0f;
        for (uint8_t j = 0u; j < obs->nz; ++j)
            dz += obs->a[i][j] * obs->z[j];
        for (uint8_t j = 0u; j < obs->nu; ++j)
            dz += obs->b[i][j] * u[j];
        for (uint8_t j = 0u; j < obs->ny; ++j)
            dz += obs->l[i][j] * innov[j];
        z_next[i] = obs->z[i] + dt_s * dz;
        if (!isfinite(z_next[i]))
            return false;
    }

    memcpy(obs->z, z_next, (size_t)obs->nz * sizeof(float));
    return true;
}
