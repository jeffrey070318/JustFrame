/**
 * @file pid.c
 * @brief 全功能统一 PID 控制器实现（位置/增量、2-DOF、反算跟踪、无扰切换、查表与模糊自整定）。
 */

#include "pid.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float pid_clamp(float value, float bound)
{
    if (bound <= 0.0f)
        return value;
    if (value > bound)
        return bound;
    if (value < -bound)
        return -bound;
    return value;
}

static float pid_bound(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static float pid_wrap(float value, float period)
{
    return period > 0.0f ? remainderf(value, period) : value;
}

static bool pid_gains_finite(pid_gains_t g)
{
    return isfinite(g.kp) && isfinite(g.ki) && isfinite(g.kd);
}

static void pid_weights(const pid_cfg_t *c, float *b, float *d)
{
    *b = (c->structure == PID_STRUCT_I_PD) ? 0.0f : 1.0f;
    *d = (c->structure == PID_STRUCT_PID) ? 1.0f : 0.0f;
    if (c->structure == PID_STRUCT_TWO_DOF)
    {
        *b = c->b;
        *d = c->c;
    }
}

static float pid_limit_integral(const pid_cfg_t *c, float value)
{
    return (c->integral.limit > 0.0f) ? pid_clamp(value, c->integral.limit) : value;
}

static float pid_fail(pid_t *pid, float measure, pid_status_t status)
{
    pid_reset(pid, measure);
    if (pid != NULL)
        pid->state.status = status;
    return 0.0f;
}

static pid_gains_t pid_eval_gains(const pid_cfg_t *c, const pid_input_t *in,
                                  float error, float rate)
{
    pid_gains_t result = {c->kp, c->ki, c->kd};
    const pid_gain_cfg_t *g = &c->gain;

    if (g->source == PID_GAIN_TABLE)
    {
        const pid_gain_entry_t *t = g->table;
        if (in->schedule <= t[0].point)
            return t[0].gains;
        if (in->schedule >= t[g->count - 1u].point)
            return t[g->count - 1u].gains;

        uint16_t i = 0u;
        while ((uint16_t)(i + 1u) < g->count && in->schedule > t[i + 1u].point)
            ++i;
        float k = (in->schedule - t[i].point) / (t[i + 1u].point - t[i].point);
        if (g->smooth_interp)
            k = k * k * (3.0f - 2.0f * k);
        result.kp = t[i].gains.kp + k * (t[i + 1u].gains.kp - t[i].gains.kp);
        result.ki = t[i].gains.ki + k * (t[i + 1u].gains.ki - t[i].gains.ki);
        result.kd = t[i].gains.kd + k * (t[i + 1u].gains.kd - t[i].gains.kd);
        return result;
    }

    if (g->source == PID_GAIN_FUZZY)
    {
        const pid_fuzzy_cfg_t *f = &g->fuzzy;
        float me[5];
        float mr[5];
        float delta[3] = {0.0f, 0.0f, 0.0f};
        const float e = pid_clamp(error * f->error_scale, 1.0f);
        const float r = pid_clamp(rate * f->rate_scale, 1.0f);

        for (unsigned i = 0u; i < 5u; ++i)
        {
            const float center = -1.0f + 0.5f * (float)i;
            me[i] = fmaxf(0.0f, 1.0f - 2.0f * fabsf(e - center));
            mr[i] = fmaxf(0.0f, 1.0f - 2.0f * fabsf(r - center));
        }

        float total = 0.0f;
        for (unsigned i = 0u; i < 5u; ++i)
        {
            for (unsigned j = 0u; j < 5u; ++j)
            {
                const float w = me[i] * mr[j];
                total += w;
                for (unsigned k = 0u; k < 3u; ++k)
                    delta[k] += w * f->rules->delta[k][i][j];
            }
        }

        if (total > 0.0f)
        {
            result.kp += f->delta_scale.kp * delta[0] / total;
            result.ki += f->delta_scale.ki * delta[1] / total;
            result.kd += f->delta_scale.kd * delta[2] / total;
        }
        result.kp = pid_bound(result.kp, f->min_gains.kp, f->max_gains.kp);
        result.ki = pid_bound(result.ki, f->min_gains.ki, f->max_gains.ki);
        result.kd = pid_bound(result.kd, f->min_gains.kd, f->max_gains.kd);
    }

    return result;
}

bool pid_cfg_valid(const pid_cfg_t *c)
{
    if (c == NULL)
        return false;

    if (!isfinite(c->kp) || !isfinite(c->ki) || !isfinite(c->kd) ||
        !isfinite(c->max_out) || c->max_out < 0.0f ||
        !isfinite(c->deadband) || c->deadband < 0.0f ||
        !isfinite(c->d_limit) || c->d_limit < 0.0f ||
        !isfinite(c->d_lpf_rc_s) || c->d_lpf_rc_s < 0.0f ||
        !isfinite(c->out_lpf_rc_s) || c->out_lpf_rc_s < 0.0f ||
        !isfinite(c->error_period) || c->error_period < 0.0f ||
        !isfinite(c->max_dt_s) || c->max_dt_s < 0.0f)
        return false;

    if ((unsigned)c->form > PID_FORM_INCREMENTAL ||
        (unsigned)c->structure > PID_STRUCT_TWO_DOF ||
        (unsigned)c->integral.separation > PID_SEP_RESET ||
        (unsigned)c->integral.method > PID_INT_TRAPEZOIDAL ||
        (unsigned)c->antiwindup.mode > PID_AW_BACK_CALC ||
        (unsigned)c->gain.source > PID_GAIN_FUZZY)
        return false;

    if (!isfinite(c->integral.limit) || c->integral.limit < 0.0f ||
        !isfinite(c->integral.sep_threshold) || c->integral.sep_threshold < 0.0f ||
        (c->integral.separation != PID_SEP_OFF && c->integral.sep_threshold <= 0.0f) ||
        !isfinite(c->integral.coef_a) || c->integral.coef_a < 0.0f ||
        !isfinite(c->integral.coef_b) || c->integral.coef_b < 0.0f)
        return false;

    if (!isfinite(c->antiwindup.tracking_time_s) || c->antiwindup.tracking_time_s < 0.0f ||
        (c->antiwindup.mode == PID_AW_BACK_CALC && c->antiwindup.tracking_time_s <= 0.0f) ||
        (c->antiwindup.mode != PID_AW_NONE && c->max_out <= 0.0f))
        return false;

    if (c->structure == PID_STRUCT_TWO_DOF &&
        (!isfinite(c->b) || c->b < 0.0f || c->b > 1.0f ||
         !isfinite(c->c) || c->c < 0.0f || c->c > 1.0f))
        return false;

    float b = 1.0f;
    float d = 1.0f;
    pid_weights(c, &b, &d);
    if (c->error_period > 0.0f && b != 1.0f)
        return false;

    if (c->gain.source == PID_GAIN_TABLE)
    {
        if (c->gain.table == NULL || c->gain.count == 0u)
            return false;
        for (uint16_t i = 0u; i < c->gain.count; ++i)
        {
            if (!isfinite(c->gain.table[i].point) ||
                !pid_gains_finite(c->gain.table[i].gains) ||
                (i > 0u && c->gain.table[i].point <= c->gain.table[i - 1u].point))
                return false;
        }
    }

    if (c->gain.source == PID_GAIN_FUZZY)
    {
        const pid_fuzzy_cfg_t *f = &c->gain.fuzzy;
        if (f->rules == NULL ||
            !isfinite(f->error_scale) || f->error_scale <= 0.0f ||
            !isfinite(f->rate_scale) || f->rate_scale <= 0.0f ||
            !isfinite(f->rate_rc_s) || f->rate_rc_s < 0.0f ||
            !pid_gains_finite(f->delta_scale) ||
            !pid_gains_finite(f->min_gains) ||
            !pid_gains_finite(f->max_gains) ||
            f->min_gains.kp > f->max_gains.kp ||
            f->min_gains.ki > f->max_gains.ki ||
            f->min_gains.kd > f->max_gains.kd)
            return false;
        for (unsigned g = 0u; g < 3u; ++g)
            for (unsigned i = 0u; i < 5u; ++i)
                for (unsigned j = 0u; j < 5u; ++j)
                    if (!isfinite(f->rules->delta[g][i][j]))
                        return false;
    }

    return true;
}

void pid_reset(pid_t *pid, float measure)
{
    if (pid == NULL)
        return;

    memset(&pid->state, 0, sizeof(pid->state));
    const float m = isfinite(measure) ? measure : 0.0f;
    pid->state.measure = m;
    pid->state.last_measure = m;
    pid->state.ref = m;
    pid->state.last_ref = m;
}

bool pid_init(pid_t *pid, const pid_cfg_t *cfg)
{
    if (pid == NULL)
        return false;

    /* 允许调用方传入 &pid->cfg 重新初始化，先复制再清零。 */
    const pid_cfg_t copy = (cfg != NULL) ? *cfg : (pid_cfg_t){0};
    memset(pid, 0, sizeof(*pid));
    pid->cfg = copy;
    pid->cfg_valid = (cfg != NULL) && pid_cfg_valid(&copy);
    if (!pid->cfg_valid)
        pid->state.status = PID_STATUS_BAD_CONFIG;
    return pid->cfg_valid;
}

bool pid_set_config(pid_t *pid, const pid_cfg_t *cfg)
{
    if (pid == NULL || cfg == NULL)
        return false;

    const pid_cfg_t copy = *cfg;
    pid->cfg = copy;
    pid->cfg_valid = pid_cfg_valid(&copy);
    if (!pid->cfg_valid)
        pid->state.status = PID_STATUS_BAD_CONFIG;
    return pid->cfg_valid;
}

float pid_step(pid_t *pid, const pid_input_t *in)
{
    if (pid == NULL)
        return 0.0f;

    const pid_cfg_t *c = &pid->cfg;
    if (!pid->cfg_valid)
        return pid_fail(pid, (in != NULL) ? in->measure : 0.0f, PID_STATUS_BAD_CONFIG);

    const uint32_t known_flags =
        PID_IN_ERROR | PID_IN_MEASURE_RATE | PID_IN_REF_RATE | PID_IN_FREEZE_INTEGRAL;
    if (in == NULL || !isfinite(in->measure) || !isfinite(in->ref) ||
        !isfinite(in->dt_s) || in->dt_s <= 0.0f ||
        (c->max_dt_s > 0.0f && in->dt_s > c->max_dt_s) ||
        !isfinite(in->feedforward) || (in->flags & ~known_flags) != 0u ||
        ((in->flags & PID_IN_ERROR) != 0u && !isfinite(in->error)) ||
        ((in->flags & PID_IN_MEASURE_RATE) != 0u && !isfinite(in->measure_rate)) ||
        ((in->flags & PID_IN_REF_RATE) != 0u && !isfinite(in->ref_rate)) ||
        (c->gain.source == PID_GAIN_TABLE && !isfinite(in->schedule)))
        return pid_fail(pid, (in != NULL) ? in->measure : 0.0f, PID_STATUS_BAD_INPUT);

    float b = 1.0f;
    float weight_d = 1.0f;
    pid_weights(c, &b, &weight_d);

    if ((in->flags & PID_IN_ERROR) != 0u &&
        c->structure != PID_STRUCT_PID && c->structure != PID_STRUCT_PI_D)
        return pid_fail(pid, in->measure, PID_STATUS_BAD_INPUT);

    pid_state_t *s = &pid->state;
    const float dt = in->dt_s;
    const bool seed = s->seed_pending;
    const float raw_err = ((in->flags & PID_IN_ERROR) != 0u) ? in->error : (in->ref - in->measure);
    const float error = pid_wrap(raw_err, c->error_period);
    const float erate = s->history_valid ? (pid_wrap(error - s->last_err, c->error_period) / dt) : 0.0f;
    const float rate_rc = (c->gain.source == PID_GAIN_FUZZY) ? c->gain.fuzzy.rate_rc_s : 0.0f;
    const float fuzzy_rate = s->fuzzy_rate + (dt / (rate_rc + dt)) * (erate - s->fuzzy_rate);
    const pid_gains_t g = pid_eval_gains(c, in, error, fuzzy_rate);

    const bool separated = (c->integral.separation != PID_SEP_OFF) &&
                           (fabsf(error) > c->integral.sep_threshold);
    const bool muted = separated && (c->integral.separation == PID_SEP_MUTE);
    const bool dead = (c->deadband > 0.0f) && (fabsf(error) <= c->deadband);
    const bool frozen = separated || dead || seed || ((in->flags & PID_IN_FREEZE_INTEGRAL) != 0u);

    float scale = frozen ? 0.0f : 1.0f;
    if (c->integral.changing_rate && (error * s->i_out > 0.0f) &&
        (fabsf(error) > c->integral.coef_b))
    {
        scale *= (c->integral.coef_a > 0.0f)
                     ? pid_bound((c->integral.coef_a + c->integral.coef_b - fabsf(error)) /
                                     c->integral.coef_a,
                                 0.0f, 1.0f)
                     : 0.0f;
    }

    float delta_i = (c->integral.method == PID_INT_TRAPEZOIDAL)
                        ? (g.ki * 0.5f * (error + s->last_err) * dt)
                        : (g.ki * error * dt);
    delta_i *= scale;

    float old_i = s->i_out;
    if ((separated && c->integral.separation == PID_SEP_RESET) ||
        (g.ki == 0.0f && !c->antiwindup.allow_zero_ki_tracking))
        old_i = 0.0f;

    float candidate = pid_limit_integral(c, old_i + delta_i);
    const float p = (b == 1.0f) ? (g.kp * error) : (g.kp * (b * in->ref - in->measure));

    float d = 0.0f;
    if ((in->flags & (PID_IN_MEASURE_RATE | PID_IN_REF_RATE)) != 0u)
    {
        const float rr = ((in->flags & PID_IN_REF_RATE) != 0u)
                             ? in->ref_rate
                             : (s->history_valid
                                    ? (pid_wrap(in->ref - s->last_ref, c->error_period) / dt)
                                    : 0.0f);
        if (weight_d != 0.0f && (in->flags & PID_IN_REF_RATE) == 0u && !s->history_valid)
            return pid_fail(pid, in->measure, PID_STATUS_BAD_INPUT);

        const float yr = ((in->flags & PID_IN_MEASURE_RATE) != 0u)
                             ? in->measure_rate
                             : (s->history_valid
                                    ? (pid_wrap(in->measure - s->last_measure, c->error_period) / dt)
                                    : 0.0f);
        d = g.kd * (weight_d * rr - yr);
    }
    else if (s->history_valid)
    {
        const float dy = pid_wrap(in->measure - s->last_measure, c->error_period);
        const float dr = pid_wrap(in->ref - s->last_ref, c->error_period);
        const float diff = (weight_d == 1.0f)
                               ? pid_wrap(error - s->last_err, c->error_period)
                               : (weight_d * dr - dy);
        d = g.kd * diff / dt;
    }

    if (c->d_lpf_rc_s > 0.0f && !s->filter_seed)
        d = (dt * d + c->d_lpf_rc_s * s->last_d_out) / (dt + c->d_lpf_rc_s);
    if (c->d_limit > 0.0f)
        d = pid_clamp(d, c->d_limit);

    const float ff = in->feedforward;
    float active_i = muted ? 0.0f : candidate;
    float raw = p + active_i + d + ff;

    if (c->form == PID_FORM_INCREMENTAL && s->history_valid && !seed)
    {
        raw = s->accumulator + (p - s->last_p) + (active_i - s->last_active_i) +
              (d - s->last_d) + (ff - s->diag.feedforward);
    }

    if (c->antiwindup.mode == PID_AW_CONDITIONAL && c->max_out > 0.0f &&
        ((raw > c->max_out && delta_i > 0.0f) || (raw < -c->max_out && delta_i < 0.0f)))
    {
        raw -= muted ? 0.0f : (candidate - old_i);
        candidate = old_i;
        active_i = muted ? 0.0f : candidate;
        delta_i = 0.0f;
    }

    float filtered = raw;
    if (c->out_lpf_rc_s > 0.0f)
        filtered = (dt * raw + c->out_lpf_rc_s * s->filter_output) / (dt + c->out_lpf_rc_s);

    const float command = dead ? 0.0f : pid_clamp(filtered, c->max_out);
    const bool has_out_limit = (c->max_out > 0.0f);
    const bool project = (c->form == PID_FORM_INCREMENTAL) &&
                         (c->antiwindup.mode != PID_AW_BACK_CALC) && has_out_limit;

    /* 增量式普通模式做输出投影；反算模式保留 raw，由单一反算环节修正饱和差。 */
    float accumulator = raw;
    if (project && !muted && !(separated && c->integral.separation == PID_SEP_RESET) &&
        (g.ki != 0.0f || c->antiwindup.allow_zero_ki_tracking))
    {
        candidate = pid_limit_integral(c, candidate + (pid_clamp(raw, c->max_out) - raw));
        accumulator += candidate - active_i;
        active_i = candidate;
    }

    const float tracking_alpha =
        (c->antiwindup.mode == PID_AW_BACK_CALC &&
         !(separated && c->integral.separation == PID_SEP_RESET) &&
         (g.ki != 0.0f || c->antiwindup.allow_zero_ki_tracking))
            ? -expm1f(-dt / c->antiwindup.tracking_time_s)
            : 0.0f;

    const float next_integral = pid_limit_integral(c, candidate + tracking_alpha * (command - raw));
    if (!isfinite(filtered) || !isfinite(next_integral) || !isfinite(raw))
        return pid_fail(pid, in->measure, PID_STATUS_NUMERIC);

    const bool out_limited = has_out_limit && (filtered > c->max_out || filtered < -c->max_out);

    s->fuzzy_rate = fuzzy_rate;
    s->tracking_base = candidate;
    s->tracking_alpha = tracking_alpha;
    s->i_out = next_integral;
    s->diag = (pid_diag_t){
        .gains = g,
        .raw = raw,
        .filtered = filtered,
        .command = command,
        .applied = command,
        .feedforward = ff,
        .error_rate = fuzzy_rate,
        .integral_scale = scale,
        .separation_active = separated,
        .integral_frozen = frozen,
        .output_limited = out_limited,
        .external_limited = false,
    };
    s->accumulator = accumulator;
    s->last_p = p;
    s->last_d = d;
    s->last_active_i = active_i;
    s->filter_output = command;
    s->last_ref = in->ref;
    s->track_open = true;
    s->external_received = false;
    s->seed_pending = false;
    s->filter_seed = false;

    s->measure = s->last_measure = in->measure;
    s->ref = in->ref;
    s->err = s->last_err = error;
    s->p_out = p;
    s->d_out = s->last_d_out = d;
    s->i_term = delta_i;
    s->out = s->last_out = command;
    s->dt_s = dt;
    s->history_valid = true;
    s->saturated = out_limited;
    s->status = PID_STATUS_OK;
    return command;
}

float pid_update(pid_t *pid, float ref, float measure, float dt_s)
{
    const pid_input_t in = {.measure = measure, .ref = ref, .dt_s = dt_s};
    return pid_step(pid, &in);
}

float pid_update_ff(pid_t *pid, float ref, float measure, float feedforward, float dt_s)
{
    const pid_input_t in = {
        .measure = measure,
        .ref = ref,
        .dt_s = dt_s,
        .feedforward = feedforward,
    };
    return pid_step(pid, &in);
}

float pid_update_ext(pid_t *pid, float measure, float error, float measure_rate, float dt_s)
{
    const pid_input_t in = {
        .measure = measure,
        .ref = measure + error,
        .dt_s = dt_s,
        .error = error,
        .measure_rate = measure_rate,
        .flags = PID_IN_ERROR | PID_IN_MEASURE_RATE,
    };
    return pid_step(pid, &in);
}

bool pid_track_applied(pid_t *pid, float applied)
{
    if (pid == NULL || !pid->cfg_valid || !isfinite(applied) ||
        !pid->state.track_open || pid->state.external_received ||
        pid->state.status != PID_STATUS_OK)
        return false;

    pid_state_t *s = &pid->state;
    const float tracked = s->tracking_base + s->tracking_alpha * (applied - s->diag.raw);
    if (!isfinite(tracked))
    {
        (void)pid_fail(pid, s->measure, PID_STATUS_NUMERIC);
        return false;
    }

    s->i_out = pid_limit_integral(&pid->cfg, tracked);
    s->diag.applied = applied;
    s->diag.external_limited = (applied != s->diag.command);
    s->external_received = true;
    s->saturated = s->saturated || s->diag.external_limited;
    return true;
}

bool pid_reconfigure_tracked(pid_t *pid, const pid_cfg_t *cfg,
                             const pid_input_t *in, float target_output)
{
    if (pid == NULL)
        return false;

    const pid_cfg_t copy = (cfg != NULL) ? *cfg : (pid_cfg_t){0};
    if (!pid_init(pid, (cfg != NULL) ? &copy : NULL))
        return false;
    if (in == NULL || !isfinite(target_output))
    {
        (void)pid_fail(pid, 0.0f, PID_STATUS_BAD_INPUT);
        return false;
    }

    pid_reset(pid, in->measure);
    /* 种入当前误差与目标历史，获取本拍 P/D/FF 及有效增益并抑制切换冲击。 */
    pid->state.history_valid = true;
    pid->state.last_err = pid_wrap(((in->flags & PID_IN_ERROR) != 0u)
                                       ? in->error
                                       : (in->ref - in->measure),
                                   copy.error_period);
    pid->state.last_ref = in->ref;
    pid->state.seed_pending = true;
    pid->state.filter_seed = true;

    (void)pid_step(pid, in);
    if (pid->state.status != PID_STATUS_OK)
        return false;

    pid_state_t *s = &pid->state;
    const float needed = target_output - s->p_out - s->d_out - in->feedforward;
    const bool muted = s->diag.separation_active && (copy.integral.separation == PID_SEP_MUTE);
    const bool reset = s->diag.separation_active && (copy.integral.separation == PID_SEP_RESET);
    const bool can_bias = (s->diag.gains.ki != 0.0f) || copy.antiwindup.allow_zero_ki_tracking;

    s->i_out = (muted || reset || !can_bias) ? 0.0f : pid_limit_integral(&copy, needed);
    const float reachable_raw = s->p_out + s->i_out + s->d_out + in->feedforward;
    const float reachable = pid_clamp(reachable_raw, copy.max_out);
    const bool dead = (copy.deadband > 0.0f) && (fabsf(s->err) <= copy.deadband);

    s->out = s->last_out = dead ? 0.0f : reachable;
    s->filter_output = s->accumulator = s->out;
    s->last_active_i = s->i_out;
    s->diag.raw = s->diag.filtered = s->diag.command = s->diag.applied = s->out;
    s->diag.output_limited = (copy.max_out > 0.0f) &&
                             (reachable_raw > copy.max_out || reachable_raw < -copy.max_out);
    s->diag.external_limited = false;
    s->saturated = s->diag.output_limited;
    s->seed_pending = true;
    s->track_open = false;

    const bool ok = fabsf(s->out - target_output) <= 1e-5f * (1.0f + fabsf(target_output));
    s->status = ok ? PID_STATUS_OK : PID_STATUS_TRACK_UNREACHABLE;
    return ok;
}
