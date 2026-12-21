/**
 * @file agc.c
 * @brief 自动增益稳幅（AGC）闭环控制器实现。
 */

#include "agc.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

bool agc_init(agc_t *agc, const agc_cfg_t *cfg, float init_out)
{
    if (agc == NULL || cfg == NULL || cfg->min_out > cfg->max_out || cfg->step_gain <= 0.0f)
        return false;
    memset(agc, 0, sizeof(*agc));
    agc->cfg = *cfg;
    agc->out = math_clamp(init_out, cfg->min_out, cfg->max_out);
    agc->initialized = true;
    return true;
}

float agc_calc_vpp_u16(const uint16_t *samples, size_t count, float scale_per_lsb)
{
    if (samples == NULL || count == 0u || !isfinite(scale_per_lsb))
        return 0.0f;
    uint16_t vmin = samples[0];
    uint16_t vmax = samples[0];
    for (size_t i = 1u; i < count; ++i)
    {
        if (samples[i] < vmin)
            vmin = samples[i];
        if (samples[i] > vmax)
            vmax = samples[i];
    }
    return (float)(vmax - vmin) * scale_per_lsb;
}

float agc_step(agc_t *agc, float measured_vpp)
{
    if (agc == NULL || !agc->initialized || !isfinite(measured_vpp))
        return (agc != NULL) ? agc->out : 0.0f;

    agc->last_vpp = measured_vpp;
    const float err = agc->cfg.target_vpp - measured_vpp;
    if (fabsf(err) <= agc->cfg.deadband)
    {
        agc->locked = true;
        return agc->out;
    }

    agc->locked = false;
    const float dir = agc->cfg.invert_dir ? -1.0f : 1.0f;
    agc->out = math_clamp(agc->out + dir * agc->cfg.step_gain * err,
                          agc->cfg.min_out, agc->cfg.max_out);
    return agc->out;
}
