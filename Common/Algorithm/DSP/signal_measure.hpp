/**
 * @file signal_measure.hpp
 * @brief 信号测量算法集：时域统计、加窗 FFT 插值测频/测幅、谐波与 THD、单频正交锁相、双路相位差与基础波形识别。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "dsp_window.hpp"

namespace jf
{

inline constexpr std::size_t kSigMeasMaxHarmonics = 8u;

enum class SigWaveformType : uint8_t
{
    kUnknown = 0u,
    kDc,
    kSine,
    kSquare,
    kTriangle,
    kSawtooth,
};

struct SigTimeStats
{
    float dc = 0.0f;           /* 均值（直流分量） */
    float rms = 0.0f;          /* 总有效值 */
    float ac_rms = 0.0f;       /* 去直流交流有效值 */
    float vmin = 0.0f;         /* 最小值 */
    float vmax = 0.0f;         /* 最大值 */
    float vpp = 0.0f;          /* 峰峰值 vmax - vmin */
    float crest_factor = 0.0f; /* 峰值因数 (0.5 * vpp) / ac_rms */
    float duty_ratio = 0.0f;   /* 相对中值电平 (vmin + vmax) * 0.5 的高电平占比 [0, 1] */
};

struct SigToneResult
{
    float amplitude = 0.0f; /* 单音峰值幅值 A（信号形式 A*cos(w*t + phase)） */
    float rms = 0.0f;       /* 单音有效值 A / sqrt(2) */
    float phase_rad = 0.0f; /* 初相位 [rad]，范围 [-pi, pi] */
    float re = 0.0f;        /* 归一化余弦分量 */
    float im = 0.0f;        /* 归一化正弦分量 */
};

struct SigSpectrumStats
{
    std::size_t fund_bin = 0u; /* 基频所在 FFT 频点序号 */
    float fund_freq_hz = 0.0f; /* 亚频点插值基频 [Hz] */
    float fund_amp = 0.0f;     /* 基频峰值幅值 */
    uint8_t harmonic_count = 0u; /* 实际统计谐波次数（含基波，1..kSigMeasMaxHarmonics） */
    std::array<float, kSigMeasMaxHarmonics> harmonic_amp{}; /* [0] 为基波，[1] 为 2 次谐波 ... */
    float thd_ratio = 0.0f;    /* 总谐波失真比值 sqrt(sum(Ah^2)) / A1 */
    float thd_percent = 0.0f;  /* 总谐波失真百分比 [%] */
};

/* 时域基础统计（DC、RMS、去直流 AC RMS、Vpp、峰值因数与占空比）。 */
bool SigMeasTime(const float* samples, std::size_t len, SigTimeStats& out) noexcept;

/* 单频正交相关锁相（支持任意非整周期频率 target_hz，返回幅值与精确相位）。 */
bool SigMeasTone(const float* samples, std::size_t len, float sample_hz, float target_hz,
                 DspWindowType win, SigToneResult& out) noexcept;

/* 计算双路同频信号在 target_hz 处的相位差 phase(ch2) - phase(ch1) [rad]，范围 [-pi, pi)。 */
bool SigMeasPhaseDiff(const float* ch1, const float* ch2, std::size_t len, float sample_hz,
                      float target_hz, DspWindowType win, float& phase_diff_rad_out) noexcept;

/* 基于单边幅值谱 mag[0..n_fft/2] 提取基频、幅值、各次谐波与 THD。 */
bool SigMeasSpectrum(const float* mag, std::size_t n_fft, float sample_hz, DspWindowType win,
                     uint8_t max_harmonics, SigSpectrumStats& out) noexcept;

/* 联合时域与频域谐波比识别基础周期波形（正弦/方波/三角/锯齿/直流）。 */
SigWaveformType SigMeasClassifyWave(const SigTimeStats& time_stats,
                                    const SigSpectrumStats& spec_stats) noexcept;

/*
 * 整帧一键分析：时域统计 -> 去直流加窗 -> RFFT -> 单边幅值谱 -> 基频/谐波/THD -> 波形识别。
 * 调用方提供 scratch_re[n_fft]、scratch_im[n_fft] 与 scratch_mag[n_fft/2 + 1]。
 */
bool SigMeasAnalyzeFrame(const float* samples, std::size_t n_fft, float sample_hz,
                         DspWindowType win, uint8_t max_harmonics, float* scratch_re,
                         float* scratch_im, float* scratch_mag, SigTimeStats* time_out,
                         SigSpectrumStats* spec_out, SigWaveformType* wave_out) noexcept;

} /* namespace jf */
