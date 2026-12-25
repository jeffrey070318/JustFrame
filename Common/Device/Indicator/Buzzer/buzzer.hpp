/**
 * @file buzzer.hpp
 * @brief 多优先级无源蜂鸣器驱动，支持 2 字节紧凑 Flash 曲谱、零堆流式 RTTTL、周期滴滴与原始频率序列。
 */

#pragma once

#include <cstdint>
#include "bsp_pwm.h"
#include "bsp_status.h"

namespace jf {

inline constexpr uint8_t kBuzzerLevelCount = 5u;
inline constexpr uint8_t kBuzzerDefaultGatePct = 85u;
inline constexpr uint16_t kBuzzerMinBpm = 20u;
inline constexpr uint16_t kBuzzerMaxBpm = 600u;
inline constexpr uint16_t kBuzzerMinTempoPct = 25u;
inline constexpr uint16_t kBuzzerMaxTempoPct = 400u;
inline constexpr int8_t kBuzzerMaxTranspose = 36;
inline constexpr uint8_t kBuzzerMinMidi = 21u;
inline constexpr uint8_t kBuzzerMaxMidi = 127u;

using BuzzerClockMsFn = uint32_t (*)();

/* 报警与乐曲通道优先级，数值越小优先级越高。 */
enum class BuzzerLevel : uint8_t {
    High = 0u,
    AboveMedium = 1u,
    Medium = 2u,
    BelowMedium = 3u,
    Low = 4u
};

/* 被更高优先级通道抢占时的行为策略。 */
enum class BuzzerPreemptPolicy : uint8_t {
    Pause = 0u,
    Stop = 1u
};

/* 2 字节紧凑音符编码：[6:0] MIDI 音高（0=休止，12~127=C0~G9），[14:7] 时值 tick（1~255），[15] 连音标志。 */
struct BuzzerNote {
    uint16_t raw{0u};

    static constexpr BuzzerNote Make(uint8_t midi_note, uint8_t ticks,
                                     bool legato = false) noexcept {
        return BuzzerNote{static_cast<uint16_t>(
            (static_cast<uint16_t>(midi_note & 0x7Fu)) |
            (static_cast<uint16_t>(ticks) << 7u) |
            (legato ? 0x8000u : 0x0000u))};
    }

    static constexpr BuzzerNote Rest(uint8_t ticks) noexcept {
        return Make(0u, ticks, false);
    }

    constexpr uint8_t Midi() const noexcept {
        return static_cast<uint8_t>(raw & 0x7Fu);
    }

    constexpr uint8_t Ticks() const noexcept {
        return static_cast<uint8_t>((raw >> 7u) & 0xFFu);
    }

    constexpr bool Legato() const noexcept {
        return (raw & 0x8000u) != 0u;
    }

    constexpr bool IsRest() const noexcept {
        return Midi() == 0u;
    }
};

static_assert(sizeof(BuzzerNote) == 2u, "BuzzerNote must stay 2 bytes");

/* 紧凑曲谱只读描述符；notes 指向常驻 Flash 或外部静态表，驱动不拷贝音符数据。 */
struct BuzzerScore {
    const BuzzerNote *notes{nullptr};
    uint16_t count{0u};
    uint16_t bpm{120u};
    uint8_t ticks_per_beat{12u};
    uint8_t default_gate_pct{kBuzzerDefaultGatePct};
};

/* 原始频率时值音符，用于非十二平均律扫频或定制提示音（freq_hz=0 表示静音休止）。 */
struct BuzzerRawNote {
    uint16_t freq_hz{0u};
    uint16_t duration_ms{0u};
};

/* 周期滴滴节拍描述符：每组连续发声 pulse_count 次，组间附加停顿 pause_ms。 */
struct BuzzerBeep {
    float freq_hz{2700.0f};
    uint16_t on_ms{100u};
    uint16_t off_ms{100u};
    uint8_t pulse_count{1u};
    uint16_t pause_ms{0u};
};

/* RTTTL 曲谱只读元数据，由 Buzzer::ParseRtttlMeta 填充。 */
struct BuzzerRtttlMeta {
    uint16_t note_count{0u};
    uint16_t bpm{63u};
    uint8_t default_duration{4u};
    uint8_t default_octave{6u};
    uint32_t duration_ms{0u};
};

/* 蜂鸣器设备初始化配置；无源蜂鸣器在 0.5 占空比响度最大，常用 0.1~0.5 调节音量。 */
struct BuzzerConfig {
    uint8_t timer_id{0u};
    uint8_t channel{1u};
    BuzzerClockMsFn clock_ms_fn{nullptr};
    float default_loudness{0.5f};
    int8_t global_transpose{0};
};

/* MIDI 音名常量（十二平均律，A4 = 69 = 440 Hz），用于手工或脚本构造紧凑 BuzzerNote。 */
namespace note {

inline constexpr uint8_t kRest = 0u;

inline constexpr uint8_t kC3 = 48u;
inline constexpr uint8_t kCs3 = 49u;
inline constexpr uint8_t kDb3 = 49u;
inline constexpr uint8_t kD3 = 50u;
inline constexpr uint8_t kDs3 = 51u;
inline constexpr uint8_t kEb3 = 51u;
inline constexpr uint8_t kE3 = 52u;
inline constexpr uint8_t kF3 = 53u;
inline constexpr uint8_t kFs3 = 54u;
inline constexpr uint8_t kGb3 = 54u;
inline constexpr uint8_t kG3 = 55u;
inline constexpr uint8_t kGs3 = 56u;
inline constexpr uint8_t kAb3 = 56u;
inline constexpr uint8_t kA3 = 57u;
inline constexpr uint8_t kAs3 = 58u;
inline constexpr uint8_t kBb3 = 58u;
inline constexpr uint8_t kB3 = 59u;

inline constexpr uint8_t kC4 = 60u;
inline constexpr uint8_t kCs4 = 61u;
inline constexpr uint8_t kDb4 = 61u;
inline constexpr uint8_t kD4 = 62u;
inline constexpr uint8_t kDs4 = 63u;
inline constexpr uint8_t kEb4 = 63u;
inline constexpr uint8_t kE4 = 64u;
inline constexpr uint8_t kF4 = 65u;
inline constexpr uint8_t kFs4 = 66u;
inline constexpr uint8_t kGb4 = 66u;
inline constexpr uint8_t kG4 = 67u;
inline constexpr uint8_t kGs4 = 68u;
inline constexpr uint8_t kAb4 = 68u;
inline constexpr uint8_t kA4 = 69u;
inline constexpr uint8_t kAs4 = 70u;
inline constexpr uint8_t kBb4 = 70u;
inline constexpr uint8_t kB4 = 71u;

inline constexpr uint8_t kC5 = 72u;
inline constexpr uint8_t kCs5 = 73u;
inline constexpr uint8_t kDb5 = 73u;
inline constexpr uint8_t kD5 = 74u;
inline constexpr uint8_t kDs5 = 75u;
inline constexpr uint8_t kEb5 = 75u;
inline constexpr uint8_t kE5 = 76u;
inline constexpr uint8_t kF5 = 77u;
inline constexpr uint8_t kFs5 = 78u;
inline constexpr uint8_t kGb5 = 78u;
inline constexpr uint8_t kG5 = 79u;
inline constexpr uint8_t kGs5 = 80u;
inline constexpr uint8_t kAb5 = 80u;
inline constexpr uint8_t kA5 = 81u;
inline constexpr uint8_t kAs5 = 82u;
inline constexpr uint8_t kBb5 = 82u;
inline constexpr uint8_t kB5 = 83u;

inline constexpr uint8_t kC6 = 84u;
inline constexpr uint8_t kCs6 = 85u;
inline constexpr uint8_t kDb6 = 85u;
inline constexpr uint8_t kD6 = 86u;
inline constexpr uint8_t kDs6 = 87u;
inline constexpr uint8_t kEb6 = 87u;
inline constexpr uint8_t kE6 = 88u;
inline constexpr uint8_t kF6 = 89u;
inline constexpr uint8_t kFs6 = 90u;
inline constexpr uint8_t kGb6 = 90u;
inline constexpr uint8_t kG6 = 91u;
inline constexpr uint8_t kGs6 = 92u;
inline constexpr uint8_t kAb6 = 92u;
inline constexpr uint8_t kA6 = 93u;
inline constexpr uint8_t kAs6 = 94u;
inline constexpr uint8_t kBb6 = 94u;
inline constexpr uint8_t kB6 = 95u;

inline constexpr uint8_t kC7 = 96u;
inline constexpr uint8_t kCs7 = 97u;
inline constexpr uint8_t kDb7 = 97u;
inline constexpr uint8_t kD7 = 98u;
inline constexpr uint8_t kDs7 = 99u;
inline constexpr uint8_t kEb7 = 99u;
inline constexpr uint8_t kE7 = 100u;
inline constexpr uint8_t kF7 = 101u;
inline constexpr uint8_t kFs7 = 102u;
inline constexpr uint8_t kGb7 = 102u;
inline constexpr uint8_t kG7 = 103u;
inline constexpr uint8_t kGs7 = 104u;
inline constexpr uint8_t kAb7 = 104u;
inline constexpr uint8_t kA7 = 105u;
inline constexpr uint8_t kAs7 = 106u;
inline constexpr uint8_t kBb7 = 106u;
inline constexpr uint8_t kB7 = 107u;

inline constexpr uint8_t kC8 = 108u;

} // namespace note

/* 从静态定长数组构造只读 BuzzerScore。 */
template <std::size_t N>
constexpr BuzzerScore MakeScore(const BuzzerNote (&notes)[N], uint16_t bpm = 120u,
                                uint8_t ticks_per_beat = 12u,
                                uint8_t default_gate_pct = kBuzzerDefaultGatePct) noexcept {
    return BuzzerScore{notes, static_cast<uint16_t>(N), bpm, ticks_per_beat, default_gate_pct};
}

class Buzzer;

class BuzzerChannel {
public:
    BuzzerChannel() noexcept = default;

    /* 单通道响度（PWM 占空比 [0.0, 1.0]，0 表示静音但仍推进时间）。 */
    bool SetLoudness(float loudness) noexcept;
    float Loudness() const noexcept { return loudness_; }

    /* 半音移调（范围 [-36, +36]，作用于 Score 与 RTTTL 音高，适配不同蜂鸣器谐振峰）。 */
    bool SetTranspose(int8_t semitones) noexcept;
    int8_t Transpose() const noexcept { return transpose_; }

    /* 播放速度倍率百分比（范围 [25, 400]，100 为原速，作用于 Score 与 RTTTL）。 */
    bool SetTempoScale(uint16_t pct) noexcept;
    uint16_t TempoScale() const noexcept { return tempo_pct_; }

    /* 断奏门控发声占比：0 沿用曲谱默认，1..100 覆盖（连音音符始终 100%）。 */
    bool SetGatePct(uint8_t pct) noexcept;
    uint8_t GatePct() const noexcept { return gate_pct_; }

    void SetPreemptPolicy(BuzzerPreemptPolicy policy) noexcept { preempt_policy_ = policy; }
    BuzzerPreemptPolicy PreemptPolicy() const noexcept { return preempt_policy_; }

    /* 播放单频持续音；duration_ms 为 0 表示持续发声直至 Stop。 */
    bool PlayTone(float freq_hz, uint32_t duration_ms = 0u) noexcept;

    /* 按 MIDI 音高播放单音；midi_note 范围 [12, 127]，duration_ms 为 0 表示持续。 */
    bool PlayMidi(uint8_t midi_note, uint32_t duration_ms = 0u) noexcept;

    /* 播放周期滴滴报警节拍；repeat 为 0 表示无限循环。 */
    bool PlayBeep(const BuzzerBeep &beep, uint16_t repeat = 1u) noexcept;

    /* 播放 2 字节紧凑 Flash 曲谱（零拷贝）；repeat 为 0 表示无限循环。 */
    bool PlayScore(const BuzzerScore &score, uint16_t repeat = 1u) noexcept;

    /* 流式播放标准 RTTTL 字符串（支持 Flash 常量或外部静态缓存）；repeat 为 0 表示无限循环。 */
    bool PlayRtttl(const char *rtttl, uint16_t repeat = 1u) noexcept;

    /* 播放原始 {freq_hz, duration_ms} 数组（零拷贝）；repeat 为 0 表示无限循环。 */
    bool PlayRawScore(const BuzzerRawNote *notes, uint16_t count,
                      uint16_t repeat = 1u) noexcept;

    void Stop() noexcept;
    void Pause() noexcept;
    void Resume() noexcept;

    bool IsActive() const noexcept { return active_; }
    bool IsPaused() const noexcept { return active_ && paused_; }
    bool IsPlaying() const noexcept { return active_ && !paused_; }

private:
    friend class Buzzer;

    enum class SourceKind : uint8_t {
        None = 0u,
        Tone = 1u,
        Beep = 2u,
        Score = 3u,
        Rtttl = 4u,
        RawScore = 5u
    };

    void ResetPlayback() noexcept;
    void FreezeAt(uint32_t now_ms) noexcept;
    void OnPreempted(uint32_t now_ms) noexcept;
    bool PullNextEvent(int8_t global_transpose) noexcept;
    bool Step(uint32_t now_ms, int8_t global_transpose, float &out_freq_hz) noexcept;

    SourceKind kind_{SourceKind::None};
    BuzzerPreemptPolicy preempt_policy_{BuzzerPreemptPolicy::Pause};
    float loudness_{0.5f};
    int8_t transpose_{0};
    uint16_t tempo_pct_{100u};
    uint8_t gate_pct_{0u};

    bool active_{false};
    bool paused_{false};
    bool started_{false};
    bool frozen_{false};
    bool infinite_{false};
    uint16_t repeat_left_{0u};

    /* 当前展开中的单音状态。 */
    float cur_freq_hz_{0.0f};
    uint32_t cur_dur_ms_{0u};
    uint32_t cur_sound_ms_{0u};
    uint32_t note_start_ms_{0u};
    uint32_t frozen_elapsed_ms_{0u};

    /* 音源状态：按当前 kind_ 启用对应分支，零堆零音符缓存。 */
    float tone_freq_hz_{0.0f};
    uint32_t tone_dur_ms_{0u};
    bool tone_emitted_{false};

    BuzzerBeep beep_{};
    uint8_t beep_pulse_idx_{0u};
    uint8_t beep_phase_{0u};

    BuzzerScore score_{};
    const BuzzerRawNote *raw_notes_{nullptr};
    uint16_t seq_count_{0u};
    uint16_t seq_idx_{0u};

    const char *rtttl_body_{nullptr};
    const char *rtttl_cursor_{nullptr};
    uint16_t rtttl_bpm_{63u};
    uint8_t rtttl_def_dur_{4u};
    uint8_t rtttl_def_oct_{6u};
};

class Buzzer {
public:
    Buzzer() noexcept = default;

    /* 打开 PWM 通道并初始化蜂鸣器设备，所有优先级通道初始为停止状态。 */
    bsp_status_t Init(const BuzzerConfig &cfg) noexcept;

    /* 周期调度入口（推荐 2~10 ms 任务）：按优先级仲裁、推进当前曲谱并刷新 PWM。 */
    void Poll() noexcept;

    /* 获取指定优先级通道引用（非空安全，越界回退至 Low）。 */
    BuzzerChannel &Channel(BuzzerLevel level) noexcept;
    const BuzzerChannel &Channel(BuzzerLevel level) const noexcept;

    /* 全局静音开关：静音期间仅关闭 PWM 输出，不丢失通道播放状态。 */
    void SetMuted(bool muted) noexcept { muted_ = muted; }
    bool IsMuted() const noexcept { return muted_; }

    /* 板级全局移调（半音，[-36, +36]），与单通道移调叠加生效。 */
    bool SetGlobalTranspose(int8_t semitones) noexcept;
    int8_t GlobalTranspose() const noexcept { return global_transpose_; }

    void StopAll() noexcept;
    bool IsAnyActive() const noexcept;

    /* 查询十二平均律 MIDI 音高对应频率（Hz，精度优于 0.01 Hz）；越界返回 0。 */
    static float MidiToFreqHz(uint8_t midi_note) noexcept;

    /* 计算紧凑曲谱单遍理论总时长（ms）。 */
    static uint32_t ScoreDurationMs(const BuzzerScore &score, uint16_t tempo_pct = 100u) noexcept;

    /* 校验并统计 RTTTL 曲谱元数据（音符数、默认参数与估算单遍时长）。 */
    static bool ParseRtttlMeta(const char *rtttl, BuzzerRtttlMeta &meta) noexcept;

private:
    void OutputSilence() noexcept;

    bsp_pwm_dev_t *pwm_{nullptr};
    BuzzerClockMsFn clock_ms_fn_{nullptr};
    BuzzerChannel channels_[kBuzzerLevelCount]{};
    int8_t global_transpose_{0};
    bool muted_{false};
    float last_freq_hz_{0.0f};
    float last_duty_{-1.0f};
};

} // namespace jf
