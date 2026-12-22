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

power_limit_result_t power_limit_solve_weighted(const power_motor_model_t *models,
                                                const float *current_a,
                                                const float *speed_rad_s,
                                                const float *err_abs,
                                                uint8_t count,
                                                float budget_w,
                                                float conf_low,
                                                float conf_high)
{
    power_limit_result_t res;
    memset(&res, 0, sizeof(res));

    if (!power_limit_model_valid(models, count) || current_a == NULL || speed_rad_s == NULL ||
        !isfinite(budget_w) || budget_w < 0.0f)
        return res;

    float req_each[POWER_LIMIT_MAX_MOTORS];
    float total_req = 0.0f;
    float idle_w = 0.0f;
    float pos_req_sum = 0.0f;
    float err_sum = 0.0f;
    float avail_pos_budget = budget_w;

    for (uint8_t i = 0u; i < count; ++i)
    {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (!isfinite(cur) || !isfinite(spd))
            return res;
        const float pi = models[i].k_t * cur * spd + models[i].k_i * cur * cur +
                         models[i].k_w * spd * spd + models[i].p0;
        req_each[i] = pi;
        total_req += pi;
        idle_w += models[i].k_w * spd * spd + models[i].p0;
        if (pi > 0.0f)
        {
            pos_req_sum += pi;
            if (err_abs != NULL && isfinite(err_abs[i]) && err_abs[i] > 0.0f)
                err_sum += err_abs[i];
        }
        else
        {
            /* 再生制动（负功率）全额保留并将回收功率叠加进正功电机可用池。 */
            avail_pos_budget -= pi;
        }
    }

    res.request_w = total_req;
    res.idle_w = idle_w;

    if (total_req <= budget_w)
    {
        res.state = POWER_LIMIT_OK;
        res.scale = 1.0f;
        res.output_w = total_req;
        memcpy(res.scaled_current_a, current_a, (size_t)count * sizeof(float));
        return res;
    }

    if (pos_req_sum <= 1e-6f || avail_pos_budget <= 0.0f)
    {
        res.state = POWER_LIMIT_INFEASIBLE;
        res.scale = 0.0f;
        res.output_w = idle_w;
        return res;
    }

    const float lo = (conf_low > 0.0f) ? conf_low : 15.0f;
    const float hi = (conf_high > lo) ? conf_high : (lo + 5.0f);
    float err_conf = 0.0f;
    if (err_abs != NULL && err_sum > 1e-6f)
    {
        if (err_sum >= hi)
            err_conf = 1.0f;
        else if (err_sum > lo)
            err_conf = (err_sum - lo) / (hi - lo);
    }

    float out_w = 0.0f;
    for (uint8_t i = 0u; i < count; ++i)
    {
        const float cur = current_a[i];
        const float spd = speed_rad_s[i];
        if (req_each[i] <= 0.0f)
        {
            res.scaled_current_a[i] = cur;
            out_w += req_each[i];
            continue;
        }

        const float w_req = req_each[i] / pos_req_sum;
        const float w_err = (err_abs != NULL && err_sum > 1e-6f && err_abs[i] > 0.0f)
                                ? (err_abs[i] / err_sum)
                                : w_req;
        const float weight = err_conf * w_err + (1.0f - err_conf) * w_req;
        const float p_alloc = avail_pos_budget * weight;

        /* 对单电机解 k_i * I^2 + (k_t * spd) * I + (k_w * spd^2 + p0 - p_alloc) = 0，保留原电流方向。 */
        const float a_i = models[i].k_i;
        const float b_i = models[i].k_t * spd;
        const float c_i = models[i].k_w * spd * spd + models[i].p0 - p_alloc;
        float i_new = 0.0f;

        if (a_i > 1e-9f)
        {
            const float disc = b_i * b_i - 4.0f * a_i * c_i;
            if (disc >= 0.0f)
            {
                const float r = sqrtf(disc);
                i_new = (cur >= 0.0f) ? ((-b_i + r) / (2.0f * a_i)) : ((-b_i - r) / (2.0f * a_i));
            }
            else
            {
                i_new = -b_i / (2.0f * a_i);
            }
        }
        else if (fabsf(b_i) > 1e-9f)
        {
            i_new = -c_i / b_i;
        }

        /* 限功只能缩减不得反向或放大超原请求电流。 */
        if (cur >= 0.0f)
        {
            if (i_new < 0.0f)
                i_new = 0.0f;
            if (i_new > cur)
                i_new = cur;
        }
        else
        {
            if (i_new > 0.0f)
                i_new = 0.0f;
            if (i_new < cur)
                i_new = cur;
        }

        res.scaled_current_a[i] = i_new;
        out_w += models[i].k_t * i_new * spd + models[i].k_i * i_new * i_new +
                 models[i].k_w * spd * spd + models[i].p0;
    }

    res.state = POWER_LIMIT_SCALED;
    res.scale = (total_req > 1e-6f) ? (out_w / total_req) : 0.0f;
    if (res.scale < 0.0f)
        res.scale = 0.0f;
    if (res.scale > 1.0f)
        res.scale = 1.0f;
    res.output_w = out_w;
    return res;
}
