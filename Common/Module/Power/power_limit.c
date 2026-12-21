/**
 * @file power_limit.c
 * @brief 多电机二次功率模型估算与解析二次方程限功求解实现。
 */

#include "power_limit.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool power_limit_model_valid(const power_motor_model_t *models, uint8_t count)
{
    if (models == NULL || count == 0u || count > POWER_LIMIT_MAX_MOTORS)
        return false;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (!isfinite(models[i].k_t) || models[i].k_t < 0.0f ||
            !isfinite(models[i].k_i) || models[i].k_i < 0.0f ||
            !isfinite(models[i].k_w) || models[i].k_w < 0.0f ||
            !isfinite(models[i].p0)  || models[i].p0  < 0.0f)
            return false;
    }
    return true;
}

bool power_limit_estimate(const power_motor_model_t *models, const float *current_a,
                          const float *speed_rad_s, uint8_t count, float *power_w_out)
{
    if (power_w_out == NULL || !power_limit_model_valid(models, count) ||
        current_a == NULL || speed_rad_s == NULL)
        return false;

    float total = 0.0f;
    for (uint8_t i = 0u; i < count; ++i)
    {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!isfinite(cur) || !isfinite(spd))
            return false;
        total += models[i].k_t * cur * spd +
                 models[i].k_i * cur * cur +
                 models[i].k_w * spd * spd +
                 models[i].p0;
    }

    if (!isfinite(total))
        return false;
    *power_w_out = total;
    return true;
}

power_limit_result_t power_limit_solve(const power_motor_model_t *models, const float *current_a,
                                       const float *speed_rad_s, uint8_t count, float budget_w)
{
    power_limit_result_t res;
    memset(&res, 0, sizeof(res));

    if (!power_limit_model_valid(models, count) || current_a == NULL || speed_rad_s == NULL ||
        !isfinite(budget_w) || budget_w < 0.0f)
        return res;

    /* 构造关于缩放系数 s 的二次多项式：P(s) = a * s^2 + b * s + c <= budget_w。 */
    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;
    for (uint8_t i = 0u; i < count; ++i)
    {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!isfinite(cur) || !isfinite(spd))
            return res;
        a += models[i].k_i * cur * cur;
        b += models[i].k_t * cur * spd;
        c += models[i].k_w * spd * spd + models[i].p0;
    }

    const float req_w = a + b + c;
    if (!isfinite(req_w))
        return res;

    res.request_w = req_w;
    res.idle_w = c;

    if (req_w <= budget_w)
    {
        res.state = POWER_LIMIT_OK;
        res.scale = 1.0f;
        res.output_w = req_w;
        memcpy(res.scaled_current_a, current_a, (size_t)count * sizeof(float));
        return res;
    }

    const float rhs = budget_w - c;
    float s = 0.0f;

    if (rhs <= 0.0f)
    {
        /* 仅静态与转速损耗已超出预算，无法通过同向缩放电流满足；退化为发 0 电流。 */
        res.state = POWER_LIMIT_INFEASIBLE;
        res.scale = 0.0f;
        res.output_w = c;
        return res;
    }

    if (a > 1e-9f)
    {
        const float disc = b * b + 4.0f * a * rhs;
        if (disc < 0.0f)
        {
            res.state = POWER_LIMIT_INFEASIBLE;
            res.scale = 0.0f;
            res.output_w = c;
            return res;
        }
        s = (-b + sqrtf(disc)) / (2.0f * a);
    }
    else if (b > 1e-9f)
    {
        s = rhs / b;
    }
    else
    {
        s = 0.0f;
    }

    if (s < 0.0f)
        s = 0.0f;
    if (s > 1.0f)
        s = 1.0f;

    res.state = POWER_LIMIT_SCALED;
    res.scale = s;
    res.output_w = a * s * s + b * s + c;
    for (uint8_t i = 0u; i < count; ++i)
        res.scaled_current_a[i] = current_a[i] * s;
    return res;
}
