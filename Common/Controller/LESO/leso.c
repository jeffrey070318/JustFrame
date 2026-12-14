/**
 * @file leso.c
 * @brief 全状态线性扩张状态观测器实现（含 dt 抖动容差与全步数值提交检查）。
 */

#include "leso.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool leso_cfg_valid(const leso_cfg_t *c)
{
    if (c == NULL || c->nx == 0u || c->nx > LESO_MAX_STATES ||
        c->nu == 0u || c->nu > LESO_MAX_INPUTS ||
        !isfinite(c->sample_time_s) || c->sample_time_s <= 0.0f)
        return false;

    for (uint8_t i = 0u; i < c->nx; ++i)
    {
        if (!isfinite(c->offset[i]))
            return false;
        for (uint8_t j = 0u; j < c->nx; ++j)
        {
            if (!isfinite(c->a[i][j]) || !isfinite(c->lx[i][j]))
                return false;
        }
        for (uint8_t j = 0u; j < c->nu; ++j)
        {
            if (!isfinite(c->b[i][j]))
                return false;
        }
    }

    for (uint8_t i = 0u; i < c->nu; ++i)
    {
        if (!isfinite(c->disturbance_limit[i]) || c->disturbance_limit[i] <= 0.0f)
            return false;
        for (uint8_t j = 0u; j < c->nx; ++j)
        {
            if (!isfinite(c->ld[i][j]))
                return false;
        }
    }
    return true;
}

leso_status_t leso_init(leso_t *obs, const leso_cfg_t *cfg, const float initial[LESO_MAX_STATES])
{
    if (obs == NULL)
        return LESO_ERR_ARG;

    memset(obs, 0, sizeof(*obs));
    if (cfg == NULL || initial == NULL)
        return LESO_ERR_ARG;
    if (!leso_cfg_valid(cfg))
        return LESO_ERR_CFG;

    for (uint8_t i = 0u; i < cfg->nx; ++i)
    {
        if (!isfinite(initial[i]))
            return LESO_ERR_DATA;
    }

    obs->cfg = *cfg;
    memcpy(obs->state, initial, (size_t)cfg->nx * sizeof(float));
    obs->initialized = true;
    return LESO_OK;
}

leso_status_t leso_reset(leso_t *obs, const float initial[LESO_MAX_STATES])
{
    if (obs == NULL || initial == NULL)
        return LESO_ERR_ARG;
    if (!obs->initialized)
        return LESO_ERR_NOT_INIT;

    for (uint8_t i = 0u; i < obs->cfg.nx; ++i)
    {
        if (!isfinite(initial[i]))
            return LESO_ERR_DATA;
    }

    float next[LESO_MAX_STATES] = {0};
    memcpy(next, initial, (size_t)obs->cfg.nx * sizeof(float));
    memcpy(obs->state, next, sizeof(obs->state));
    memset(obs->disturbance, 0, sizeof(obs->disturbance));
    return LESO_OK;
}

leso_status_t leso_update(leso_t *obs, const float measurement[LESO_MAX_STATES],
                          const float applied[LESO_MAX_INPUTS], float dt_s,
                          bool enabled, leso_out_t *out)
{
    if (out == NULL)
        return LESO_ERR_ARG;
    memset(out, 0, sizeof(*out));

    if (!enabled)
        return LESO_DISABLED;
    if (obs == NULL || measurement == NULL || applied == NULL)
        return LESO_ERR_ARG;
    if (!obs->initialized)
        return LESO_ERR_NOT_INIT;

    const leso_cfg_t *c = &obs->cfg;
    /* 允许 RTOS 调度 ±50% 周期抖动，拒绝大跨步以守住前向欧拉数值稳定域。 */
    if (!isfinite(dt_s) || dt_s <= 0.0f ||
        fabsf(dt_s - c->sample_time_s) > c->sample_time_s * 0.5f)
        return LESO_ERR_DATA;

    float err[LESO_MAX_STATES] = {0};
    for (uint8_t i = 0u; i < c->nx; ++i)
    {
        if (!isfinite(measurement[i]) || !isfinite(obs->state[i]))
            return LESO_ERR_DATA;
        err[i] = measurement[i] - obs->state[i];
    }
    for (uint8_t j = 0u; j < c->nu; ++j)
    {
        if (!isfinite(applied[j]) || !isfinite(obs->disturbance[j]))
            return LESO_ERR_DATA;
    }

    leso_out_t next = {0};
    for (uint8_t i = 0u; i < c->nx; ++i)
    {
        float dx = c->offset[i];
        for (uint8_t j = 0u; j < c->nx; ++j)
            dx += c->a[i][j] * obs->state[j] + c->lx[i][j] * err[j];
        for (uint8_t j = 0u; j < c->nu; ++j)
            dx += c->b[i][j] * (applied[j] + obs->disturbance[j]);

        next.state[i] = obs->state[i] + dt_s * dx;
        if (!isfinite(next.state[i]))
            return LESO_ERR_DATA;
    }

    for (uint8_t i = 0u; i < c->nu; ++i)
    {
        float dd = 0.0f;
        for (uint8_t j = 0u; j < c->nx; ++j)
            dd += c->ld[i][j] * err[j];

        float d = obs->disturbance[i] + dt_s * dd;
        if (!isfinite(d))
            return LESO_ERR_DATA;

        if (d > c->disturbance_limit[i])
            d = c->disturbance_limit[i];
        else if (d < -c->disturbance_limit[i])
            d = -c->disturbance_limit[i];
        next.disturbance[i] = d;
    }

    memcpy(obs->state, next.state, sizeof(obs->state));
    memcpy(obs->disturbance, next.disturbance, sizeof(obs->disturbance));
    *out = next;
    return LESO_OK;
}
