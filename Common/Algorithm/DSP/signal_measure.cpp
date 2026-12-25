/**
 * @file signal_measure.cpp
 * @brief 信号时域/频域测量、正交锁相、相位差与波形识别实现。
 */

#include "signal_measure.hpp"

#include <cmath>

#include "dsp_fft.hpp"
#include "math_utils.hpp"

namespace jf
{
namespace
{

inline constexpr float kSigMeasEps = 1e-12f;

float SigMeasLocalAmp(const float* mag, std::size_t half, std::size_t center, std::size_t radius,
                      float enbw_bins) noexcept
{
    const std::size_t lo = (center > radius) ? (center - radius) : 1u;
    const std::size_t hi = ((center + radius) < half) ? (center + radius) : (half - 1u);
    float sum_sq = 0.0f;
    for (std::size_t k = lo; k <= hi; ++k)
        sum_sq += mag[k] * mag[k];

    /* 窗函数主瓣能量跨越多根谱线，总平方和除以 ENBW 还原单音幅值平方。 */
    const float norm = (enbw_bins > 1e-6f) ? (sum_sq / enbw_bins) : sum_sq;
    return std::sqrt(norm);
}

std::size_t SigMeasWindowRadius(DspWindowType win) noexcept
{
    switch (win)
    {
    case DspWindowType::kRect:
        return 1u;
    case DspWindowType::kHann:
    case DspWindowType::kHamming:
        return 2u;
    case DspWindowType::kBlackman:
        return 3u;
    case DspWindowType::kFlattop:
        return 4u;
    }
    return 2u;
}

float ComputeFundAmp(const float* mag, std::size_t half, std::size_t peak_bin, float peak_val,
                     float delta, DspWindowType win, std::size_t radius, float enbw_bins) noexcept
{
    if (win == DspWindowType::kFlattop || win == DspWindowType::kRect)
        return peak_val;
    if (win == DspWindowType::kHann && std::fabs(delta) > 1e-4f)
        return peak_val * (kPi * delta / std::sin(kPi * delta)) * (1.0f - delta * delta);
    if (win == DspWindowType::kHann)
        return peak_val;
    return SigMeasLocalAmp(mag, half, peak_bin, radius, enbw_bins);
}

} /* namespace */

bool SigMeasTime(const float* samples, std::size_t len, SigTimeStats& out) noexcept
{
    if (samples == nullptr || len == 0u)
        return false;

    float sum = 0.0f;
    float sum_sq = 0.0f;
    float vmin = samples[0];
    float vmax = samples[0];
    for (std::size_t i = 0u; i < len; ++i)
    {
        const float x = samples[i];
        if (!std::isfinite(x))
            return false;
        sum += x;
        sum_sq += x * x;
        if (x < vmin)
            vmin = x;
        if (x > vmax)
            vmax = x;
    }

    const float inv_n = 1.0f / static_cast<float>(len);
    const float dc = sum * inv_n;
    const float mid = 0.5f * (vmin + vmax);

    float ac_sq = 0.0f;
    std::size_t high_cnt = 0u;
    for (std::size_t i = 0u; i < len; ++i)
    {
        const float d = samples[i] - dc;
        ac_sq += d * d;
        if (samples[i] >= mid)
            ++high_cnt;
    }

    const float ac_rms = std::sqrt(ac_sq * inv_n);
    const float vpp = vmax - vmin;

    out.dc = dc;
    out.rms = std::sqrt(sum_sq * inv_n);
    out.ac_rms = ac_rms;
    out.vmin = vmin;
    out.vmax = vmax;
    out.vpp = vpp;
    out.crest_factor = (ac_rms > kSigMeasEps) ? ((0.5f * vpp) / ac_rms) : 0.0f;
    out.duty_ratio = static_cast<float>(high_cnt) * inv_n;
    return true;
}

bool SigMeasTone(const float* samples, std::size_t len, float sample_hz, float target_hz,
                 DspWindowType win, SigToneResult& out) noexcept
{
    if (samples == nullptr || len < 4u || !std::isfinite(sample_hz) || !std::isfinite(target_hz) ||
        sample_hz <= 0.0f || target_hz <= 0.0f || target_hz >= (0.5f * sample_hz))
        return false;

    /* 先扣直流偏置，避免直流泄漏污染低频正交相关结果。 */
    float dc = 0.0f;
    for (std::size_t i = 0u; i < len; ++i)
        dc += samples[i];
    dc /= static_cast<float>(len);

    const float w0 = kTwoPi * target_hz / sample_hz;
    const float c_step = std::cos(w0);
    const float s_step = std::sin(w0);
    float c = 1.0f;
    float s = 0.0f;

    float acc_re = 0.0f;
    float acc_im = 0.0f;
    float w_sum = 0.0f;
    for (std::size_t i = 0u; i < len; ++i)
    {
        const float w = DspWindowSample(win, i, len);
        const float xw = (samples[i] - dc) * w;
        /* 使用 exp(-j*w0*i) 相关，使得 A*cos(w0*i + phi) 的相位直接等于 +phi。 */
        acc_re += xw * c;
        acc_im -= xw * s;
        w_sum += w;

        const float next_c = c * c_step - s * s_step;
        s = s * c_step + c * s_step;
        c = next_c;
    }

    if (std::fabs(w_sum) < kSigMeasEps)
        return false;

    const float scale = 2.0f / w_sum;
    const float re = acc_re * scale;
    const float im = acc_im * scale;
    const float amp = std::sqrt(re * re + im * im);

    out.re = re;
    out.im = im;
    out.amplitude = amp;
    out.rms = amp * 0.70710678118f;
    out.phase_rad = std::atan2(im, re);
    return true;
}

bool SigMeasPhaseDiff(const float* ch1, const float* ch2, std::size_t len, float sample_hz,
                      float target_hz, DspWindowType win, float& phase_diff_rad_out) noexcept
{
    SigToneResult t1{};
    SigToneResult t2{};
    if (!SigMeasTone(ch1, len, sample_hz, target_hz, win, t1) ||
        !SigMeasTone(ch2, len, sample_hz, target_hz, win, t2))
        return false;

    if (t1.amplitude < 1e-6f || t2.amplitude < 1e-6f)
        return false;

    phase_diff_rad_out = AngleDiffRad(t2.phase_rad, t1.phase_rad);
    return true;
}

bool SigMeasSpectrum(const float* mag, std::size_t n_fft, float sample_hz, DspWindowType win,
                     uint8_t max_harmonics, SigSpectrumStats& out) noexcept
{
    if (mag == nullptr || !DspFftIsPow2(n_fft) || n_fft < 8u || !std::isfinite(sample_hz) ||
        sample_hz <= 0.0f)
        return false;

    out = SigSpectrumStats{};
    const std::size_t half = n_fft >> 1u;

    std::size_t peak_bin = 1u;
    float peak_val = mag[1];
    for (std::size_t k = 2u; k < half; ++k)
    {
        if (mag[k] > peak_val)
        {
            peak_val = mag[k];
            peak_bin = k;
        }
    }

    if (!std::isfinite(peak_val) || peak_val <= kSigMeasEps)
        return true;

    /* 三点对数抛物线插值估计亚频点偏移 delta in [-0.5, 0.5]。 */
    float delta = 0.0f;
    if (peak_bin > 1u && (peak_bin + 1u) < half)
    {
        const float y_l = mag[peak_bin - 1u];
        const float y_c = mag[peak_bin];
        const float y_r = mag[peak_bin + 1u];
        if (y_l > kSigMeasEps && y_c > kSigMeasEps && y_r > kSigMeasEps)
        {
            const float ll = std::log(y_l);
            const float lc = std::log(y_c);
            const float lr = std::log(y_r);
            const float denom = ll - 2.0f * lc + lr;
            if (std::fabs(denom) > kSigMeasEps)
                delta = Clamp(0.5f * (ll - lr) / denom, -0.5f, 0.5f);
        }
    }

    const float bin_df = sample_hz / static_cast<float>(n_fft);
    const float exact_bin = static_cast<float>(peak_bin) + delta;

    const DspWindowStats wstats = DspWindowGetStats(win);
    const std::size_t radius = SigMeasWindowRadius(win);
    const float fund_amp =
        ComputeFundAmp(mag, half, peak_bin, peak_val, delta, win, radius, wstats.enbw_bins);

    out.fund_bin = peak_bin;
    out.fund_freq_hz = exact_bin * bin_df;
    out.fund_amp = fund_amp;

    uint8_t h_limit = (max_harmonics == 0u) ? 5u : max_harmonics;
    if (h_limit > kSigMeasMaxHarmonics)
        h_limit = static_cast<uint8_t>(kSigMeasMaxHarmonics);

    out.harmonic_amp[0] = fund_amp;
    out.harmonic_count = 1u;

    float harm_sq_sum = 0.0f;
    for (uint8_t h = 2u; h <= h_limit; ++h)
    {
        const float target_bin_f = exact_bin * static_cast<float>(h);
        if (target_bin_f >= static_cast<float>(half - 1u))
            break;

        const std::size_t nominal = static_cast<std::size_t>(target_bin_f + 0.5f);
        const std::size_t s_lo = (nominal > 2u) ? (nominal - 2u) : 1u;
        const std::size_t s_hi = ((nominal + 2u) < half) ? (nominal + 2u) : (half - 1u);
        std::size_t best_k = nominal;
        float best_v = mag[nominal];
        for (std::size_t k = s_lo; k <= s_hi; ++k)
        {
            if (mag[k] > best_v)
            {
                best_v = mag[k];
                best_k = k;
            }
        }

        const float h_amp = (win == DspWindowType::kFlattop)
                                ? best_v
                                : SigMeasLocalAmp(mag, half, best_k, radius, wstats.enbw_bins);
        out.harmonic_amp[h - 1u] = h_amp;
        out.harmonic_count = h;
        harm_sq_sum += h_amp * h_amp;
    }

    out.thd_ratio = (fund_amp > kSigMeasEps) ? (std::sqrt(harm_sq_sum) / fund_amp) : 0.0f;
    out.thd_percent = out.thd_ratio * 100.0f;
    return true;
}

SigWaveformType SigMeasClassifyWave(const SigTimeStats& time_stats,
                                    const SigSpectrumStats& spec_stats) noexcept
{
    if (time_stats.ac_rms < 1e-4f || spec_stats.fund_amp < 1e-4f)
        return SigWaveformType::kDc;

    const float a1 = spec_stats.fund_amp;
    const float r2 = (spec_stats.harmonic_count >= 2u) ? (spec_stats.harmonic_amp[1] / a1) : 0.0f;
    const float r3 = (spec_stats.harmonic_count >= 3u) ? (spec_stats.harmonic_amp[2] / a1) : 0.0f;

    if (spec_stats.thd_ratio < 0.06f && r2 < 0.05f && r3 < 0.05f)
        return SigWaveformType::kSine;

    /* 锯齿波同时含强二次与三次谐波（理论 r2 = 0.50，r3 = 0.333）。 */
    if (r2 > 0.25f && r3 > 0.16f && time_stats.crest_factor > 1.45f)
        return SigWaveformType::kSawtooth;

    /* 方波以奇次谐波为主（理论 r3 = 0.333，峰值因数约 1.0）。 */
    if (r2 < 0.15f && r3 > 0.20f && time_stats.crest_factor < 1.32f)
        return SigWaveformType::kSquare;

    /* 三角波偶次抑制、三次谐波约 1/9（理论 r3 = 0.111，峰值因数约 1.732）。 */
    if (r2 < 0.10f && r3 > 0.06f && r3 < 0.20f && time_stats.crest_factor > 1.45f)
        return SigWaveformType::kTriangle;

    return SigWaveformType::kUnknown;
}

bool SigMeasAnalyzeFrame(const float* samples, std::size_t n_fft, float sample_hz,
                         DspWindowType win, uint8_t max_harmonics, float* scratch_re,
                         float* scratch_im, float* scratch_mag, SigTimeStats* time_out,
                         SigSpectrumStats* spec_out, SigWaveformType* wave_out) noexcept
{
    if (samples == nullptr || scratch_re == nullptr || scratch_im == nullptr ||
        scratch_mag == nullptr || !DspFftIsPow2(n_fft) || n_fft < 8u)
        return false;

    SigTimeStats tstats{};
    if (!SigMeasTime(samples, n_fft, tstats))
        return false;

    /* 去直流后加窗，抑制直流主瓣泄漏淹没低频频点。 */
    float w_sum = 0.0f;
    for (std::size_t i = 0u; i < n_fft; ++i)
    {
        const float w = DspWindowSample(win, i, n_fft);
        scratch_re[i] = (samples[i] - tstats.dc) * w;
        scratch_im[i] = 0.0f;
        w_sum += w;
    }

    const float cg = w_sum / static_cast<float>(n_fft);
    if (!DspFftCfft(scratch_re, scratch_im, n_fft, false))
        return false;
    if (!DspFftMagnitude(scratch_re, scratch_im, scratch_mag, n_fft, cg))
        return false;

    SigSpectrumStats sstats{};
    if (!SigMeasSpectrum(scratch_mag, n_fft, sample_hz, win, max_harmonics, sstats))
        return false;

    if (time_out != nullptr)
        *time_out = tstats;
    if (spec_out != nullptr)
        *spec_out = sstats;
    if (wave_out != nullptr)
        *wave_out = SigMeasClassifyWave(tstats, sstats);
    return true;
}

} /* namespace jf */
