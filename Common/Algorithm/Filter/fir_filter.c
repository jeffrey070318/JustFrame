/**
 * @file fir_filter.c
 * @brief 环形缓冲 FIR 卷积与窗函数法（LPF/HPF/BPF/BSF）系数生成实现。
 */

#include "fir_filter.h"
#include <math.h>
#include "math_utils.h"

static bool fir_check_freq(float sample_hz, float freq_hz)
{
    return isfinite(sample_hz) && isfinite(freq_hz) &&
           sample_hz > 0.0f && freq_hz > 0.0f && freq_hz < (0.499f * sample_hz);
}

static float fir_window_val(fir_window_t win, uint16_t n, uint16_t num_taps)
{
    const float denom = (float)(num_taps - 1u);
    const float r = (float)n / denom;
    switch (win)
    {
    case FIR_WIN_RECT:
        return 1.0f;
    case FIR_WIN_HANN:
        return 0.5f - 0.5f * cosf(MATH_TWO_PI * r);
    case FIR_WIN_HAMMING:
        return 0.54f - 0.46f * cosf(MATH_TWO_PI * r);
    case FIR_WIN_BLACKMAN:
        return 0.42f - 0.5f * cosf(MATH_TWO_PI * r) + 0.08f * cosf(2.0f * MATH_TWO_PI * r);
    default:
        return 1.0f;
    }
}

/* 理想低通脉冲响应 2*fc*sinc(2*fc*x)，x 为相对对称中心的采样偏移。 */
static float fir_ideal_lpf(float fc_norm, float x)
{
    if (fabsf(x) < 1e-6f)
        return 2.0f * fc_norm;
    return sinf(MATH_TWO_PI * fc_norm * x) / (MATH_PI * x);
}

bool fir_filter_init(fir_filter_t *f, const float *coeffs, float *state_buf, uint16_t num_taps)
{
    if (f == NULL || coeffs == NULL || state_buf == NULL || num_taps == 0u)
        return false;

    f->coeffs = coeffs;
    f->state = state_buf;
    f->num_taps = num_taps;
    f->cursor = 0u;
    f->initialized = true;
    fir_filter_reset(f, 0.0f);
    return true;
}

void fir_filter_reset(fir_filter_t *f, float init_val)
{
    if (f == NULL || !f->initialized)
        return;

    const float v = isfinite(init_val) ? init_val : 0.0f;
    for (uint16_t i = 0u; i < f->num_taps; ++i)
        f->state[i] = v;
    f->cursor = 0u;
}

float fir_filter_update(fir_filter_t *f, float x)
{
    if (f == NULL || !f->initialized || !isfinite(x))
        return 0.0f;

    f->state[f->cursor] = x;

    float acc = 0.0f;
    uint16_t idx = f->cursor;
    for (uint16_t k = 0u; k < f->num_taps; ++k)
    {
        acc += f->coeffs[k] * f->state[idx];
        idx = (idx == 0u) ? (uint16_t)(f->num_taps - 1u) : (uint16_t)(idx - 1u);
    }

    f->cursor = (uint16_t)((f->cursor + 1u) % f->num_taps);
    return acc;
}

void fir_filter_process_block(fir_filter_t *f, const float *in, float *out, size_t len)
{
    if (f == NULL || !f->initialized || in == NULL || out == NULL)
        return;

    for (size_t i = 0u; i < len; ++i)
        out[i] = fir_filter_update(f, in[i]);
}

bool fir_design_lpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float cutoff_hz, fir_window_t win)
{
    if (coeffs_out == NULL || num_taps < 3u || !fir_check_freq(sample_hz, cutoff_hz))
        return false;

    const float fc = cutoff_hz / sample_hz;
    const float mid = 0.5f * (float)(num_taps - 1u);
    float sum = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        coeffs_out[n] = fir_ideal_lpf(fc, (float)n - mid) * fir_window_val(win, n, num_taps);
        sum += coeffs_out[n];
    }

    if (fabsf(sum) < 1e-12f)
        return false;
    const float inv_sum = 1.0f / sum;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_sum;
    return true;
}

bool fir_design_hpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float cutoff_hz, fir_window_t win)
{
    if ((num_taps & 1u) == 0u || !fir_design_lpf(coeffs_out, num_taps, sample_hz, cutoff_hz, win))
        return false;

    /* 奇数阶 I 型线性相位低通做谱反转得到严格线性相位高通：h_hp[n] = delta[n - M] - h_lp[n]。 */
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] = -coeffs_out[n];
    coeffs_out[num_taps / 2u] += 1.0f;
    return true;
}

bool fir_design_bpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float low_hz, float high_hz, fir_window_t win)
{
    if (coeffs_out == NULL || num_taps < 3u ||
        !fir_check_freq(sample_hz, low_hz) || !fir_check_freq(sample_hz, high_hz) ||
        low_hz >= high_hz)
        return false;

    const float fl = low_hz / sample_hz;
    const float fh = high_hz / sample_hz;
    const float mid = 0.5f * (float)(num_taps - 1u);
    const float w_center = MATH_PI * (fl + fh);

    float re = 0.0f;
    float im = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        const float x = (float)n - mid;
        const float h = (fir_ideal_lpf(fh, x) - fir_ideal_lpf(fl, x)) *
                        fir_window_val(win, n, num_taps);
        coeffs_out[n] = h;
        const float angle = w_center * x;
        re += h * cosf(angle);
        im -= h * sinf(angle);
    }

    const float gain = sqrtf(re * re + im * im);
    if (gain < 1e-12f)
        return false;
    const float inv_gain = 1.0f / gain;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_gain;
    return true;
}

bool fir_design_bsf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float low_hz, float high_hz, fir_window_t win)
{
    if ((num_taps & 1u) == 0u ||
        !fir_design_bpf(coeffs_out, num_taps, sample_hz, low_hz, high_hz, win))
        return false;

    float dc_sum = 0.0f;
    for (uint16_t n = 0u; n < num_taps; ++n)
    {
        coeffs_out[n] = -coeffs_out[n];
        dc_sum += coeffs_out[n];
    }
    coeffs_out[num_taps / 2u] += 1.0f;
    dc_sum += 1.0f;

    if (fabsf(dc_sum) < 1e-12f)
        return false;
    const float inv_dc = 1.0f / dc_sum;
    for (uint16_t n = 0u; n < num_taps; ++n)
        coeffs_out[n] *= inv_dc;
    return true;
}
