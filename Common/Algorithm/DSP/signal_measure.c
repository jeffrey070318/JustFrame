/**
 * @file signal_measure.c
 * @brief 电赛信号时域/频域测量、正交锁相、相位差与波形识别实现。
 */

#include "signal_measure.h"
#include <math.h>
#include <string.h>
#include "dsp_fft.h"
#include "math_utils.h"

#define SIG_MEAS_EPS 1e-12f

static float sig_meas_local_amp(const float *mag, size_t half, size_t center,
                                size_t radius, float enbw_bins)
{
    const size_t lo = (center > radius) ? (center - radius) : 1u;
    const size_t hi = ((center + radius) < half) ? (center + radius) : (half - 1u);
    float sum_sq = 0.0f;
    for (size_t k = lo; k <= hi; ++k)
        sum_sq += mag[k] * mag[k];

    /* 窗函数主瓣能量跨越多根谱线，总平方和除以 ENBW 还原单音幅值平方。 */
    const float norm = (enbw_bins > 1e-6f) ? (sum_sq / enbw_bins) : sum_sq;
    return sqrtf(norm);
}

static size_t sig_meas_window_radius(dsp_window_type_t win)
{
    switch (win)
    {
    case DSP_WIN_RECT:     return 1u;
    case DSP_WIN_HANN:     return 2u;
    case DSP_WIN_HAMMING:  return 2u;
    case DSP_WIN_BLACKMAN: return 3u;
    case DSP_WIN_FLATTOP:  return 4u;
    default:               return 2u;
    }
}

bool sig_meas_time(const float *samples, size_t len, sig_time_stats_t *out)
{
    if (samples == NULL || len == 0u || out == NULL)
        return false;

    float sum = 0.0f;
    float sum_sq = 0.0f;
    float vmin = samples[0];
    float vmax = samples[0];
    for (size_t i = 0u; i < len; ++i)
    {
        const float x = samples[i];
        if (!isfinite(x))
            return false;
        sum += x;
        sum_sq += x * x;
        if (x < vmin)
            vmin = x;
        if (x > vmax)
            vmax = x;
    }

    const float inv_n = 1.0f / (float)len;
    const float dc = sum * inv_n;
    const float mid = 0.5f * (vmin + vmax);

    float ac_sq = 0.0f;
    size_t high_cnt = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        const float d = samples[i] - dc;
        ac_sq += d * d;
        if (samples[i] >= mid)
            high_cnt++;
    }

    const float ac_rms = sqrtf(ac_sq * inv_n);
    const float vpp = vmax - vmin;

    out->dc = dc;
    out->rms = sqrtf(sum_sq * inv_n);
    out->ac_rms = ac_rms;
    out->vmin = vmin;
    out->vmax = vmax;
    out->vpp = vpp;
    out->crest_factor = (ac_rms > SIG_MEAS_EPS) ? ((0.5f * vpp) / ac_rms) : 0.0f;
    out->duty_ratio = (float)high_cnt * inv_n;
    return true;
}

bool sig_meas_tone(const float *samples, size_t len, float sample_hz, float target_hz,
                   dsp_window_type_t win, sig_tone_result_t *out)
{
    if (samples == NULL || len < 4u || out == NULL ||
        !isfinite(sample_hz) || !isfinite(target_hz) ||
        sample_hz <= 0.0f || target_hz <= 0.0f || target_hz >= (0.5f * sample_hz))
        return false;

    /* 先扣直流偏置，避免直流泄漏污染低频正交相关结果。 */
    float dc = 0.0f;
    for (size_t i = 0u; i < len; ++i)
        dc += samples[i];
    dc /= (float)len;

    const float w0 = MATH_TWO_PI * target_hz / sample_hz;
    const float c_step = cosf(w0);
    const float s_step = sinf(w0);
    float c = 1.0f;
    float s = 0.0f;

    float acc_re = 0.0f;
    float acc_im = 0.0f;
    float w_sum = 0.0f;
    for (size_t i = 0u; i < len; ++i)
    {
        const float w = dsp_window_sample(win, i, len);
        const float xw = (samples[i] - dc) * w;
        /* 使用 exp(-j*w0*i) 相关，使得 A*cos(w0*i + phi) 的相位直接等于 +phi。 */
        acc_re += xw * c;
        acc_im -= xw * s;
        w_sum += w;

        const float next_c = c * c_step - s * s_step;
        s = s * c_step + c * s_step;
        c = next_c;
    }

    if (fabsf(w_sum) < SIG_MEAS_EPS)
        return false;

    const float scale = 2.0f / w_sum;
    const float re = acc_re * scale;
    const float im = acc_im * scale;
    const float amp = sqrtf(re * re + im * im);

    out->re = re;
    out->im = im;
    out->amplitude = amp;
    out->rms = amp * 0.70710678118f;
    out->phase_rad = atan2f(im, re);
    return true;
}

bool sig_meas_phase_diff(const float *ch1, const float *ch2, size_t len,
                         float sample_hz, float target_hz, dsp_window_type_t win,
                         float *phase_diff_rad_out)
{
    if (phase_diff_rad_out == NULL)
        return false;

    sig_tone_result_t t1;
    sig_tone_result_t t2;
    if (!sig_meas_tone(ch1, len, sample_hz, target_hz, win, &t1) ||
        !sig_meas_tone(ch2, len, sample_hz, target_hz, win, &t2))
        return false;

    if (t1.amplitude < 1e-6f || t2.amplitude < 1e-6f)
        return false;

    *phase_diff_rad_out = math_angle_diff_rad(t2.phase_rad, t1.phase_rad);
    return true;
}

bool sig_meas_spectrum(const float *mag, size_t n_fft, float sample_hz,
                       dsp_window_type_t win, uint8_t max_harmonics,
                       sig_spectrum_stats_t *out)
{
    if (mag == NULL || out == NULL || !dsp_fft_is_pow2(n_fft) || n_fft < 8u ||
        !isfinite(sample_hz) || sample_hz <= 0.0f)
        return false;

    memset(out, 0, sizeof(*out));
    const size_t half = n_fft >> 1u;

    size_t peak_bin = 1u;
    float peak_val = mag[1];
    for (size_t k = 2u; k < half; ++k)
    {
        if (mag[k] > peak_val)
        {
            peak_val = mag[k];
            peak_bin = k;
        }
    }

    if (!isfinite(peak_val) || peak_val <= SIG_MEAS_EPS)
        return true;

    /* 三点对数抛物线插值估计亚频点偏移 delta in [-0.5, 0.5]。 */
    float delta = 0.0f;
    if (peak_bin > 1u && (peak_bin + 1u) < half)
    {
        const float y_l = mag[peak_bin - 1u];
        const float y_c = mag[peak_bin];
        const float y_r = mag[peak_bin + 1u];
        if (y_l > SIG_MEAS_EPS && y_c > SIG_MEAS_EPS && y_r > SIG_MEAS_EPS)
        {
            const float ll = logf(y_l);
            const float lc = logf(y_c);
            const float lr = logf(y_r);
            const float denom = ll - 2.0f * lc + lr;
            if (fabsf(denom) > SIG_MEAS_EPS)
                delta = math_clamp(0.5f * (ll - lr) / denom, -0.5f, 0.5f);
        }
    }

    const float bin_df = sample_hz / (float)n_fft;
    const float exact_bin = (float)peak_bin + delta;

    dsp_window_stats_t wstats;
    dsp_window_get_stats(win, &wstats);
    const size_t radius = sig_meas_window_radius(win);

    float fund_amp = peak_val;
    if (win == DSP_WIN_FLATTOP)
        fund_amp = peak_val;
    else if (win == DSP_WIN_HANN && fabsf(delta) > 1e-4f)
        fund_amp = peak_val * (MATH_PI * delta / sinf(MATH_PI * delta)) * (1.0f - delta * delta);
    else if (win != DSP_WIN_RECT)
        fund_amp = sig_meas_local_amp(mag, half, peak_bin, radius, wstats.enbw_bins);

    out->fund_bin = peak_bin;
    out->fund_freq_hz = exact_bin * bin_df;
    out->fund_amp = fund_amp;

    uint8_t h_limit = (max_harmonics == 0u) ? 5u : max_harmonics;
    if (h_limit > SIG_MEAS_MAX_HARMONICS)
        h_limit = SIG_MEAS_MAX_HARMONICS;

    out->harmonic_amp[0] = fund_amp;
    out->harmonic_count = 1u;

    float harm_sq_sum = 0.0f;
    for (uint8_t h = 2u; h <= h_limit; ++h)
    {
        const float target_bin_f = exact_bin * (float)h;
        if (target_bin_f >= (float)(half - 1u))
            break;

        const size_t nominal = (size_t)(target_bin_f + 0.5f);
        const size_t s_lo = (nominal > 2u) ? (nominal - 2u) : 1u;
        const size_t s_hi = ((nominal + 2u) < half) ? (nominal + 2u) : (half - 1u);
        size_t best_k = nominal;
        float best_v = mag[nominal];
        for (size_t k = s_lo; k <= s_hi; ++k)
        {
            if (mag[k] > best_v)
            {
                best_v = mag[k];
                best_k = k;
            }
        }

        const float h_amp = (win == DSP_WIN_FLATTOP)
                                ? best_v
                                : sig_meas_local_amp(mag, half, best_k, radius, wstats.enbw_bins);
        out->harmonic_amp[h - 1u] = h_amp;
        out->harmonic_count = h;
        harm_sq_sum += h_amp * h_amp;
    }

    out->thd_ratio = (fund_amp > SIG_MEAS_EPS) ? (sqrtf(harm_sq_sum) / fund_amp) : 0.0f;
    out->thd_percent = out->thd_ratio * 100.0f;
    return true;
}

sig_waveform_type_t sig_meas_classify_wave(const sig_time_stats_t *time_stats,
                                           const sig_spectrum_stats_t *spec_stats)
{
    if (time_stats == NULL || spec_stats == NULL)
        return SIG_WAVE_UNKNOWN;

    if (time_stats->ac_rms < 1e-4f || spec_stats->fund_amp < 1e-4f)
        return SIG_WAVE_DC;

    const float a1 = spec_stats->fund_amp;
    const float r2 = (spec_stats->harmonic_count >= 2u) ? (spec_stats->harmonic_amp[1] / a1) : 0.0f;
    const float r3 = (spec_stats->harmonic_count >= 3u) ? (spec_stats->harmonic_amp[2] / a1) : 0.0f;

    if (spec_stats->thd_ratio < 0.06f && r2 < 0.05f && r3 < 0.05f)
        return SIG_WAVE_SINE;

    /* 锯齿波同时含强二次与三次谐波（理论 r2 = 0.50，r3 = 0.333）。 */
    if (r2 > 0.25f && r3 > 0.16f && time_stats->crest_factor > 1.45f)
        return SIG_WAVE_SAWTOOTH;

    /* 方波以奇次谐波为主（理论 r3 = 0.333，峰值因数约 1.0）。 */
    if (r2 < 0.15f && r3 > 0.20f && time_stats->crest_factor < 1.32f)
        return SIG_WAVE_SQUARE;

    /* 三角波偶次抑制、三次谐波约 1/9（理论 r3 = 0.111，峰值因数约 1.732）。 */
    if (r2 < 0.10f && r3 > 0.06f && r3 < 0.20f && time_stats->crest_factor > 1.45f)
        return SIG_WAVE_TRIANGLE;

    return SIG_WAVE_UNKNOWN;
}

bool sig_meas_analyze_frame(const float *samples, size_t n_fft, float sample_hz,
                            dsp_window_type_t win, uint8_t max_harmonics,
                            float *scratch_re, float *scratch_im, float *scratch_mag,
                            sig_time_stats_t *time_out, sig_spectrum_stats_t *spec_out,
                            sig_waveform_type_t *wave_out)
{
    if (samples == NULL || scratch_re == NULL || scratch_im == NULL || scratch_mag == NULL ||
        !dsp_fft_is_pow2(n_fft) || n_fft < 8u)
        return false;

    sig_time_stats_t tstats;
    if (!sig_meas_time(samples, n_fft, &tstats))
        return false;

    /* 去直流后加窗，抑制直流主瓣泄漏淹没低频频点。 */
    float w_sum = 0.0f;
    for (size_t i = 0u; i < n_fft; ++i)
    {
        const float w = dsp_window_sample(win, i, n_fft);
        scratch_re[i] = (samples[i] - tstats.dc) * w;
        scratch_im[i] = 0.0f;
        w_sum += w;
    }

    const float cg = w_sum / (float)n_fft;
    if (!dsp_fft_cfft(scratch_re, scratch_im, n_fft, false))
        return false;
    if (!dsp_fft_magnitude(scratch_re, scratch_im, scratch_mag, n_fft, cg))
        return false;

    sig_spectrum_stats_t sstats;
    if (!sig_meas_spectrum(scratch_mag, n_fft, sample_hz, win, max_harmonics, &sstats))
        return false;

    if (time_out != NULL)
        *time_out = tstats;
    if (spec_out != NULL)
        *spec_out = sstats;
    if (wave_out != NULL)
        *wave_out = sig_meas_classify_wave(&tstats, &sstats);
    return true;
}
