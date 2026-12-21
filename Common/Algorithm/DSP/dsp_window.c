/**
 * @file dsp_window.c
 * @brief 频谱分析周期窗函数生成、在线加窗与窗增益统计实现。
 */

#include "dsp_window.h"
#include <math.h>
#include "math_utils.h"

/* ISO 18431-2 五项平顶窗系数（主瓣平坦度 < 0.01 dB，峰值归一化为 1）。 */
#define FLATTOP_A0 0.21557895f
#define FLATTOP_A1 0.41663158f
#define FLATTOP_A2 0.277263158f
#define FLATTOP_A3 0.083578947f
#define FLATTOP_A4 0.006947368f

float dsp_window_sample(dsp_window_type_t type, size_t n, size_t len)
{
    if (len == 0u || n >= len)
        return 0.0f;

    const float phi = MATH_TWO_PI * (float)n / (float)len;
    switch (type)
    {
    case DSP_WIN_RECT:
        return 1.0f;
    case DSP_WIN_HANN:
        return 0.5f - 0.5f * cosf(phi);
    case DSP_WIN_HAMMING:
        return 0.54f - 0.46f * cosf(phi);
    case DSP_WIN_BLACKMAN:
        return 0.42f - 0.5f * cosf(phi) + 0.08f * cosf(2.0f * phi);
    case DSP_WIN_FLATTOP:
        return FLATTOP_A0 - FLATTOP_A1 * cosf(phi) + FLATTOP_A2 * cosf(2.0f * phi) -
               FLATTOP_A3 * cosf(3.0f * phi) + FLATTOP_A4 * cosf(4.0f * phi);
    default:
        return 1.0f;
    }
}

void dsp_window_get_stats(dsp_window_type_t type, dsp_window_stats_t *stats_out)
{
    if (stats_out == NULL)
        return;

    float cg = 1.0f;
    float s2 = 1.0f;
    switch (type)
    {
    case DSP_WIN_RECT:
        cg = 1.0f;
        s2 = 1.0f;
        break;
    case DSP_WIN_HANN:
        cg = 0.5f;
        s2 = 0.375f;
        break;
    case DSP_WIN_HAMMING:
        cg = 0.54f;
        s2 = 0.54f * 0.54f + 0.5f * 0.46f * 0.46f;
        break;
    case DSP_WIN_BLACKMAN:
        cg = 0.42f;
        s2 = 0.42f * 0.42f + 0.5f * (0.5f * 0.5f + 0.08f * 0.08f);
        break;
    case DSP_WIN_FLATTOP:
        cg = FLATTOP_A0;
        s2 = FLATTOP_A0 * FLATTOP_A0 +
             0.5f * (FLATTOP_A1 * FLATTOP_A1 + FLATTOP_A2 * FLATTOP_A2 +
                     FLATTOP_A3 * FLATTOP_A3 + FLATTOP_A4 * FLATTOP_A4);
        break;
    default:
        break;
    }

    stats_out->coherent_gain = cg;
    stats_out->rms_gain = sqrtf(s2);
    stats_out->enbw_bins = s2 / (cg * cg);
}

bool dsp_window_generate(dsp_window_type_t type, float *win_out, size_t len,
                         dsp_window_stats_t *stats_out)
{
    if (win_out == NULL || len == 0u)
        return false;

    float sum = 0.0f;
    float sum_sq = 0.0f;
    for (size_t i = 0u; i < len; ++i)
    {
        const float w = dsp_window_sample(type, i, len);
        win_out[i] = w;
        sum += w;
        sum_sq += w * w;
    }

    if (stats_out != NULL)
    {
        const float inv_n = 1.0f / (float)len;
        const float cg = sum * inv_n;
        const float s2 = sum_sq * inv_n;
        stats_out->coherent_gain = cg;
        stats_out->rms_gain = sqrtf(s2);
        stats_out->enbw_bins = (fabsf(cg) > 1e-12f) ? (s2 / (cg * cg)) : 1.0f;
    }
    return true;
}

float dsp_window_apply(dsp_window_type_t type, const float *in, float *out, size_t len)
{
    if (in == NULL || out == NULL || len == 0u)
        return 0.0f;

    float sum = 0.0f;
    for (size_t i = 0u; i < len; ++i)
    {
        const float w = dsp_window_sample(type, i, len);
        out[i] = in[i] * w;
        sum += w;
    }
    return sum / (float)len;
}

bool dsp_window_apply_buf(const float *win, const float *in, float *out, size_t len)
{
    if (win == NULL || in == NULL || out == NULL || len == 0u)
        return false;

    for (size_t i = 0u; i < len; ++i)
        out[i] = in[i] * win[i];
    return true;
}
