/**
 * @file iir_sos.c
 * @brief 多节二阶节级联（SOS）IIR 滤波器与双线性变换巴特沃斯在线设计实现。
 */

#include "iir_sos.h"
#include <math.h>
#include <string.h>
#include "math_utils.h"

static bool iir_sos_check_butter(uint8_t order, float sample_hz, float cutoff_hz)
{
    if (order < 2u || (order & 1u) != 0u || (order / 2u) > IIR_SOS_MAX_STAGES)
        return false;
    return isfinite(sample_hz) && isfinite(cutoff_hz) &&
           sample_hz > 0.0f && cutoff_hz > 0.0f && cutoff_hz < (0.499f * sample_hz);
}

bool iir_sos_init(iir_sos_t *f, const iir_sos_section_t *sections, uint8_t num_stages, float gain)
{
    if (f == NULL || sections == NULL || num_stages == 0u || num_stages > IIR_SOS_MAX_STAGES ||
        !isfinite(gain))
        return false;

    memset(f, 0, sizeof(*f));
    for (uint8_t i = 0u; i < num_stages; ++i)
    {
        const float a0 = sections[i].a0;
        if (!isfinite(a0) || fabsf(a0) < 1e-12f)
            return false;
        const float inv_a0 = 1.0f / a0;
        if (!biquad_init_coeffs(&f->stages[i],
                                sections[i].b0 * inv_a0,
                                sections[i].b1 * inv_a0,
                                sections[i].b2 * inv_a0,
                                sections[i].a1 * inv_a0,
                                sections[i].a2 * inv_a0))
            return false;
    }

    f->num_stages = num_stages;
    f->gain = gain;
    f->initialized = true;
    return true;
}

static bool iir_sos_design_butter(iir_sos_t *f, uint8_t order, float sample_hz,
                                  float cutoff_hz, bool highpass)
{
    if (f == NULL || !iir_sos_check_butter(order, sample_hz, cutoff_hz))
        return false;

    const uint8_t num_stages = (uint8_t)(order / 2u);
    /* 双线性变换频率预畸变，确保数字截止频率精确落在 cutoff_hz。 */
    const float k = tanf(MATH_PI * cutoff_hz / sample_hz);
    const float k2 = k * k;

    iir_sos_section_t secs[IIR_SOS_MAX_STAGES];
    for (uint8_t i = 0u; i < num_stages; ++i)
    {
        const float theta = MATH_PI * (float)(2u * i + 1u) / (float)(2u * order);
        const float damp = 2.0f * cosf(theta);
        const float a0 = 1.0f + damp * k + k2;
        const float a1 = 2.0f * (k2 - 1.0f);
        const float a2 = 1.0f - damp * k + k2;

        secs[i].a0 = a0;
        secs[i].a1 = a1;
        secs[i].a2 = a2;
        if (highpass)
        {
            secs[i].b0 = 1.0f;
            secs[i].b1 = -2.0f;
            secs[i].b2 = 1.0f;
            continue;
        }
        secs[i].b0 = k2;
        secs[i].b1 = 2.0f * k2;
        secs[i].b2 = k2;
    }

    return iir_sos_init(f, secs, num_stages, 1.0f);
}

bool iir_sos_init_butter_lpf(iir_sos_t *f, uint8_t order, float sample_hz, float cutoff_hz)
{
    return iir_sos_design_butter(f, order, sample_hz, cutoff_hz, false);
}

bool iir_sos_init_butter_hpf(iir_sos_t *f, uint8_t order, float sample_hz, float cutoff_hz)
{
    return iir_sos_design_butter(f, order, sample_hz, cutoff_hz, true);
}

void iir_sos_reset(iir_sos_t *f, float init_val)
{
    if (f == NULL || !f->initialized)
        return;

    float stage_in = isfinite(init_val) ? init_val : 0.0f;
    for (uint8_t i = 0u; i < f->num_stages; ++i)
    {
        biquad_filter_t *s = &f->stages[i];
        biquad_reset(s, stage_in);
        const float denom = 1.0f + s->a1 + s->a2;
        stage_in = (fabsf(denom) < 1e-12f)
                       ? 0.0f
                       : (stage_in * (s->b0 + s->b1 + s->b2) / denom);
    }
}

float iir_sos_update(iir_sos_t *f, float x)
{
    if (f == NULL || !f->initialized || !isfinite(x))
        return 0.0f;

    float v = x;
    for (uint8_t i = 0u; i < f->num_stages; ++i)
        v = biquad_update(&f->stages[i], v);
    return v * f->gain;
}

void iir_sos_process_block(iir_sos_t *f, const float *in, float *out, size_t len)
{
    if (f == NULL || !f->initialized || in == NULL || out == NULL)
        return;

    for (size_t i = 0u; i < len; ++i)
        out[i] = iir_sos_update(f, in[i]);
}
