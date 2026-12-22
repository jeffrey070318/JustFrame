/**
 * @file signal_measure.h
 * @brief 电赛信号测量算法集：时域统计、加窗 FFT 插值测频/测幅、谐波与 THD、单频正交锁相、双路相位差与基础波形识别。
 */

#ifndef SIGNAL_MEASURE_H
#define SIGNAL_MEASURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "dsp_window.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIG_MEAS_MAX_HARMONICS 8u

typedef enum
{
    SIG_WAVE_UNKNOWN = 0u,
    SIG_WAVE_DC,
    SIG_WAVE_SINE,
    SIG_WAVE_SQUARE,
    SIG_WAVE_TRIANGLE,
    SIG_WAVE_SAWTOOTH
} sig_waveform_type_t;

typedef struct
{
    float dc;           /* 均值（直流分量） */
    float rms;          /* 总有效值 */
    float ac_rms;       /* 去直流交流有效值 */
    float vmin;         /* 最小值 */
    float vmax;         /* 最大值 */
    float vpp;          /* 峰峰值 vmax - vmin */
    float crest_factor; /* 峰值因数 (0.5 * vpp) / ac_rms */
    float duty_ratio;   /* 相对中值电平 (vmin + vmax) * 0.5 的高电平占比 [0, 1] */
} sig_time_stats_t;

typedef struct
{
    float amplitude; /* 单音峰值幅值 A（信号形式 A*cos(w*t + phase)） */
    float rms;       /* 单音有效值 A / sqrt(2) */
    float phase_rad; /* 初相位 [rad]，范围 [-pi, pi] */
    float re;        /* 归一化余弦分量 */
    float im;        /* 归一化正弦分量 */
} sig_tone_result_t;

typedef struct
{
    size_t fund_bin;                              /* 基频所在 FFT 频点序号 */
    float fund_freq_hz;                           /* 亚频点插值基频 [Hz] */
    float fund_amp;                               /* 基频峰值幅值 */
    uint8_t harmonic_count;                       /* 实际统计谐波次数（含基波，1..SIG_MEAS_MAX_HARMONICS） */
    float harmonic_amp[SIG_MEAS_MAX_HARMONICS];   /* harmonic_amp[0] 为基波，[1] 为 2 次谐波 ... */
    float thd_ratio;                              /* 总谐波失真比值 sqrt(sum(Ah^2)) / A1 */
    float thd_percent;                            /* 总谐波失真百分比 [%] */
} sig_spectrum_stats_t;

/* 时域基础统计（DC、RMS、去直流 AC RMS、Vpp、峰值因数与占空比）。 */
bool sig_meas_time(const float *samples, size_t len, sig_time_stats_t *out);

/* 单频正交相关锁相（支持任意非整周期频率 target_hz，返回幅值与精确相位）。 */
bool sig_meas_tone(const float *samples, size_t len, float sample_hz, float target_hz,
                   dsp_window_type_t win, sig_tone_result_t *out);

/* 计算双路同频信号在 target_hz 处的相位差 phase(ch2) - phase(ch1) [rad]，范围 [-pi, pi)。 */
bool sig_meas_phase_diff(const float *ch1, const float *ch2, size_t len,
                         float sample_hz, float target_hz, dsp_window_type_t win,
                         float *phase_diff_rad_out);

/* 基于单边幅值谱 mag[0..n_fft/2] 提取基频、幅值、各次谐波与 THD。 */
bool sig_meas_spectrum(const float *mag, size_t n_fft, float sample_hz,
                       dsp_window_type_t win, uint8_t max_harmonics,
                       sig_spectrum_stats_t *out);

/* 联合时域与频域谐波比识别基础周期波形（正弦/方波/三角/锯齿/直流）。 */
sig_waveform_type_t sig_meas_classify_wave(const sig_time_stats_t *time_stats,
                                           const sig_spectrum_stats_t *spec_stats);

/*
 * 整帧一键分析：时域统计 -> 去直流加窗 -> RFFT -> 单边幅值谱 -> 基频/谐波/THD -> 波形识别。
 * 调用方提供 scratch_re[n_fft]、scratch_im[n_fft] 与 scratch_mag[n_fft/2 + 1]。
 */
bool sig_meas_analyze_frame(const float *samples, size_t n_fft, float sample_hz,
                            dsp_window_type_t win, uint8_t max_harmonics,
                            float *scratch_re, float *scratch_im, float *scratch_mag,
                            sig_time_stats_t *time_out, sig_spectrum_stats_t *spec_out,
                            sig_waveform_type_t *wave_out);


#ifdef __cplusplus
}
#endif

#endif
