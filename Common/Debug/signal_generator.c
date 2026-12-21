/**
 * @file signal_generator.c
 * @brief 控制系统测试激励发生器实现。
 */

#include "signal_generator.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool sig_gen_init(sig_gen_t *sg, const sig_gen_cfg_t *cfg)
{
    if (sg == NULL || cfg == NULL || !isfinite(cfg->amplitude) || !isfinite(cfg->offset))
        return false;

    memset(sg, 0, sizeof(*sg));
    sg->cfg = *cfg;
    if (sg->cfg.duty_ratio <= 0.0f || sg->cfg.duty_ratio >= 1.0f)
        sg->cfg.duty_ratio = 0.5f;
    sg->initialized = true;
    return true;
}

void sig_gen_reset(sig_gen_t *sg)
{
    if (sg != NULL)
        sg->elapsed_s = 0.0f;
}

float sig_gen_eval(const sig_gen_cfg_t *cfg, float t_s)
{
    if (cfg == NULL || !isfinite(t_s) || t_s < 0.0f)
        return 0.0f;

    if (cfg->wave == SIG_GEN_STEP)
        return cfg->offset + ((t_s >= cfg->start_time_s) ? cfg->amplitude : 0.0f);

    if (cfg->wave == SIG_GEN_RAMP)
    {
        if (t_s <= cfg->start_time_s)
            return cfg->offset;
        const float dt = t_s - cfg->start_time_s;
        const float val = cfg->ramp_rate * dt;
        const float clamped = (cfg->amplitude > 0.0f) ? math_abs_clamp(val, cfg->amplitude) : val;
        return cfg->offset + clamped;
    }

    if (cfg->freq_hz <= 0.0f)
        return cfg->offset;

    const float phase_cycles = cfg->freq_hz * t_s + cfg->phase_rad / MATH_TWO_PI;
    float frac = fmodf(phase_cycles, 1.0f);
    if (frac < 0.0f)
        frac += 1.0f;

    if (cfg->wave == SIG_GEN_SINE)
        return cfg->offset + cfg->amplitude * sinf(MATH_TWO_PI * frac);

    if (cfg->wave == SIG_GEN_SQUARE)
        return cfg->offset + ((frac < cfg->duty_ratio) ? cfg->amplitude : -cfg->amplitude);

    if (cfg->wave == SIG_GEN_PULSE)
        return cfg->offset + ((frac < cfg->duty_ratio) ? cfg->amplitude : 0.0f);

    if (cfg->wave == SIG_GEN_SAWTOOTH)
        return cfg->offset + cfg->amplitude * (2.0f * frac - 1.0f);

    return cfg->offset;
}

float sig_gen_step(sig_gen_t *sg, float dt_s)
{
    if (sg == NULL || !sg->initialized)
        return 0.0f;
    if (isfinite(dt_s) && dt_s > 0.0f)
        sg->elapsed_s += dt_s;
    return sig_gen_eval(&sg->cfg, sg->elapsed_s);
}
