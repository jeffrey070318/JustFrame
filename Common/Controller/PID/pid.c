/**
 * @file pid.c
 * @brief 通用 PID 控制器实现，零 HAL/RTOS 依赖。
 */

#include "pid.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float pid_wrap_error(float err, float period)
{
    if (period <= 0.0f)
        return err;
    const float half = 0.5f * period;
    float r = fmodf(err + half, period);
    if (r < 0.0f)
        r += period;
    return r - half;
}

static float pid_var_int_scale(float abs_err, float a, float b)
{
    if (a <= 0.0f)
        return 1.0f;
    if (abs_err <= b)
        return 1.0f;
    if (abs_err >= a + b)
        return 0.0f;
    return (a + b - abs_err) / a;
}

bool pid_init(pid_t *pid, const pid_cfg_t *cfg)
{
    if (pid == NULL || cfg == NULL)
        return false;
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
        !isfinite(cfg->max_out) || cfg->max_out < 0.0f ||
        !isfinite(cfg->integral_limit) || cfg->integral_limit < 0.0f ||
        !isfinite(cfg->derivative_limit) || cfg->derivative_limit < 0.0f ||
        !isfinite(cfg->deadband) || cfg->deadband < 0.0f ||
        !isfinite(cfg->error_period) || cfg->error_period < 0.0f ||
        !isfinite(cfg->d_lpf_tau_s) || cfg->d_lpf_tau_s < 0.0f ||
        !isfinite(cfg->out_lpf_tau_s) || cfg->out_lpf_tau_s < 0.0f)
        return false;

    memset(pid, 0, sizeof(*pid));
    pid->cfg = *cfg;
    return true;
}

void pid_reset(pid_t *pid)
{
    if (pid == NULL)
        return;

    const pid_cfg_t saved = pid->cfg;
    memset(pid, 0, sizeof(*pid));
    pid->cfg = saved;
}

float pid_update(pid_t *pid, float ref, float measure, float dt_s)
{
    return pid_update_ff(pid, ref, measure, 0.0f, dt_s);
}

float pid_update_ff(pid_t *pid, float ref, float measure, float feedforward, float dt_s)
{
    if (pid == NULL || !isfinite(ref) || !isfinite(measure) ||
        !isfinite(feedforward) || !isfinite(dt_s) || dt_s <= 0.0f)
        return 0.0f;

    const pid_cfg_t *c = &pid->cfg;
    float err = pid_wrap_error(ref - measure, c->error_period);
    if (fabsf(err) < c->deadband)
        err = 0.0f;

    if (c->mode == PID_MODE_INCREMENTAL)
    {
        const float e1 = pid->has_history ? pid->last_err : err;
        const float e2 = pid->has_history ? pid->prev_err : err;
        const float dp = c->kp * (err - e1);
        const float di = c->ki * err * dt_s;
        const float dd = c->kd * (err - 2.0f * e1 + e2) / dt_s;

        float next_out = pid->out + dp + di + dd + feedforward;
        if (c->max_out > 0.0f)
        {
            pid->saturated = fabsf(next_out) > c->max_out;
            next_out = math_abs_clamp(next_out, c->max_out);
        }
        else
        {
            pid->saturated = false;
        }

        pid->p_out = dp;
        pid->i_out = di;
        pid->d_out = dd;
        pid->prev_err = e1;
        pid->last_err = err;
        pid->err = err;
        pid->last_measure = measure;
        pid->has_history = true;
        pid->out = next_out;
        return pid->out;
    }

    /* 位置式 PID */
    const float p_out = c->kp * err;

    float d_raw = 0.0f;
    if (pid->has_history)
    {
        if (c->derivative_on_measure)
        {
            const float dm = pid_wrap_error(measure - pid->last_measure, c->error_period);
            d_raw = -c->kd * dm / dt_s;
        }
        else
        {
            const float de = pid_wrap_error(err - pid->last_err, c->error_period);
            d_raw = c->kd * de / dt_s;
        }
    }

    float d_out = d_raw;
    if (c->d_lpf_tau_s > 0.0f && pid->has_history)
    {
        const float alpha_d = dt_s / (c->d_lpf_tau_s + dt_s);
        d_out = pid->d_out + alpha_d * (d_raw - pid->d_out);
    }
    if (c->derivative_limit > 0.0f)
        d_out = math_abs_clamp(d_out, c->derivative_limit);

    float i_candidate = pid->i_out;
    const bool sep_allow = (c->integral_sep_threshold <= 0.0f) ||
                           (fabsf(err) <= c->integral_sep_threshold);
    if (sep_allow && c->ki != 0.0f)
    {
        const float base_err = (c->trapezoidal_integral && pid->has_history)
                                   ? 0.5f * (err + pid->last_err)
                                   : err;
        const float scale = pid_var_int_scale(fabsf(err), c->var_int_a, c->var_int_b);
        const float di = c->ki * base_err * dt_s * scale;

        const float pre_total = p_out + pid->i_out + d_out + feedforward;
        const bool block_windup =
            c->anti_windup && c->max_out > 0.0f &&
            ((pre_total >= c->max_out && di > 0.0f) ||
             (pre_total <= -c->max_out && di < 0.0f));

        if (!block_windup)
            i_candidate += di;
    }

    if (c->integral_limit > 0.0f)
        i_candidate = math_abs_clamp(i_candidate, c->integral_limit);

    float raw_out = p_out + i_candidate + d_out + feedforward;
    if (c->out_lpf_tau_s > 0.0f && pid->has_history)
    {
        const float alpha_o = dt_s / (c->out_lpf_tau_s + dt_s);
        raw_out = pid->out + alpha_o * (raw_out - pid->out);
    }

    float final_out = raw_out;
    if (c->max_out > 0.0f)
    {
        pid->saturated = fabsf(raw_out) > c->max_out;
        final_out = math_abs_clamp(raw_out, c->max_out);
    }
    else
    {
        pid->saturated = false;
    }

    pid->p_out = p_out;
    pid->i_out = i_candidate;
    pid->d_out = d_out;
    pid->err = err;
    pid->prev_err = pid->last_err;
    pid->last_err = err;
    pid->last_measure = measure;
    pid->has_history = true;
    pid->out = final_out;
    return pid->out;
}
