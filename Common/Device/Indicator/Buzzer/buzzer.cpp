/**
 * @file buzzer.cpp
 * @brief 多优先级蜂鸣器仲裁、48 字节高精 MIDI 频率表、2 字节紧凑曲谱与流式 RTTTL 解析实现。
 */

#include "buzzer.hpp"
#include <cmath>
#include <cstddef>

namespace jf {

namespace {

inline constexpr float kMinFreqHz = 20.0f;
inline constexpr float kMaxFreqHz = 20000.0f;
inline constexpr uint16_t kMaxCatchupSteps = 32u;

/* 十二平均律 C8~B8（MIDI 108~119）毫赫兹表，其余八度按 2 的幂移位求得，仅占 48 B Flash。 */
inline constexpr uint32_t kOctave8MilliHz[12] = {
    4186009u, /* C8  */
    4434922u, /* C#8 */
    4698636u, /* D8  */
    4978032u, /* D#8 */
    5274041u, /* E8  */
    5587652u, /* F8  */
    5919911u, /* F#8 */
    6271927u, /* G8  */
    6644875u, /* G#8 */
    7040000u, /* A8  */
    7458620u, /* A#8 */
    7902133u, /* B8  */
};

/* C..B 在八度内的半音偏移，索引按 'a'..'h'（兼容欧式记谱 h = b）。 */
inline constexpr int8_t kLetterSemitone[8] = {
    9,  /* a */
    11, /* b */
    0,  /* c */
    2,  /* d */
    4,  /* e */
    5,  /* f */
    7,  /* g */
    11, /* h */
};

struct RtttlHeader {
    const char *body{nullptr};
    uint16_t bpm{63u};
    uint8_t def_dur{4u};
    uint8_t def_oct{6u};
};

struct RtttlToken {
    uint8_t midi{0u};
    uint32_t duration_ms{0u};
    bool legato{false};
};

bool ValidFreq(float freq_hz) noexcept {
    return std::isfinite(freq_hz) && freq_hz >= kMinFreqHz && freq_hz <= kMaxFreqHz;
}

bool ValidLoudness(float loudness) noexcept {
    return std::isfinite(loudness) && loudness >= 0.0f && loudness <= 1.0f;
}

char LowerAscii(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool IsSpace(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

bool IsDigit(char c) noexcept {
    return c >= '0' && c <= '9';
}

void SkipSpaces(const char *&p) noexcept {
    while (*p != '\0' && IsSpace(*p)) {
        ++p;
    }
}

bool ParseUint(const char *&p, uint32_t &out) noexcept {
    if (!IsDigit(*p)) {
        return false;
    }
    uint32_t val = 0u;
    while (IsDigit(*p)) {
        if (val <= 100000u) {
            val = val * 10u + static_cast<uint32_t>(*p - '0');
        }
        ++p;
    }
    out = val;
    return true;
}

bool ValidRtttlDuration(uint32_t d) noexcept {
    return d == 1u || d == 2u || d == 4u || d == 8u || d == 16u || d == 32u || d == 64u;
}

uint8_t ApplyTranspose(uint8_t midi_note, int8_t ch_semi, int8_t global_semi) noexcept {
    if (midi_note == 0u) {
        return 0u;
    }
    const int shifted = static_cast<int>(midi_note) + static_cast<int>(ch_semi) +
                        static_cast<int>(global_semi);
    if (shifted < static_cast<int>(kBuzzerMinMidi)) {
        return kBuzzerMinMidi;
    }
    if (shifted > static_cast<int>(kBuzzerMaxMidi)) {
        return kBuzzerMaxMidi;
    }
    return static_cast<uint8_t>(shifted);
}

uint32_t ScaleDurationByTempo(uint32_t dur_ms, uint16_t tempo_pct) noexcept {
    if (tempo_pct == 100u || dur_ms == 0u) {
        return dur_ms;
    }
    const uint32_t scaled = (dur_ms * 100u + tempo_pct / 2u) / tempo_pct;
    return (scaled > 0u) ? scaled : 1u;
}

uint32_t ComputeSoundMs(uint32_t dur_ms, uint8_t gate_pct, bool legato) noexcept {
    if (legato || gate_pct >= 100u) {
        return dur_ms;
    }
    const uint32_t sound = (dur_ms * static_cast<uint32_t>(gate_pct)) / 100u;
    return (sound > 0u) ? sound : 1u;
}

uint32_t ScoreNoteDurationMs(uint8_t ticks, uint16_t bpm, uint8_t tpb,
                             uint16_t tempo_pct) noexcept {
    const uint32_t denom = static_cast<uint32_t>(bpm) * static_cast<uint32_t>(tpb);
    const uint32_t base = (60000u * static_cast<uint32_t>(ticks) + denom / 2u) / denom;
    return ScaleDurationByTempo((base > 0u) ? base : 1u, tempo_pct);
}

bool ParseRtttlHeader(const char *rtttl, RtttlHeader &hdr) noexcept {
    if (rtttl == nullptr) {
        return false;
    }

    /* 跳过曲名段，定位第一个冒号。 */
    const char *p = rtttl;
    while (*p != '\0' && *p != ':') {
        ++p;
    }
    if (*p != ':') {
        return false;
    }
    ++p;

    RtttlHeader out{};
    while (*p != '\0' && *p != ':') {
        SkipSpaces(p);
        if (*p == ':') {
            break;
        }
        if (*p == ',') {
            ++p;
            continue;
        }

        const char key = LowerAscii(*p++);
        SkipSpaces(p);
        if (*p != '=') {
            return false;
        }
        ++p;
        SkipSpaces(p);

        uint32_t val = 0u;
        if (!ParseUint(p, val)) {
            return false;
        }

        if (key == 'd') {
            if (!ValidRtttlDuration(val)) {
                return false;
            }
            out.def_dur = static_cast<uint8_t>(val);
        }
        if (key == 'o') {
            if (val < 1u || val > 8u) {
                return false;
            }
            out.def_oct = static_cast<uint8_t>(val);
        }
        if (key == 'b') {
            if (val < kBuzzerMinBpm || val > kBuzzerMaxBpm) {
                return false;
            }
            out.bpm = static_cast<uint16_t>(val);
        }

        SkipSpaces(p);
        if (*p == ',') {
            ++p;
            continue;
        }
        if (*p != ':') {
            return false;
        }
    }

    if (*p != ':') {
        return false;
    }
    out.body = p + 1;
    hdr = out;
    return true;
}

/* 从游标解析单个 RTTTL 音符；到末尾返回 0，成功返回 1，语法错误返回 -1。 */
int ParseRtttlNext(const char *&cursor, uint16_t bpm, uint8_t def_dur, uint8_t def_oct,
                   uint16_t tempo_pct, RtttlToken &tok) noexcept {
    const char *p = cursor;
    while (*p != '\0' && (IsSpace(*p) || *p == ',')) {
        ++p;
    }
    if (*p == '\0') {
        cursor = p;
        return 0;
    }

    uint32_t dur_div = def_dur;
    if (IsDigit(*p)) {
        if (!ParseUint(p, dur_div) || !ValidRtttlDuration(dur_div)) {
            return -1;
        }
    }

    bool dotted = false;
    if (*p == '.') {
        dotted = true;
        ++p;
    }

    const char ch = LowerAscii(*p);
    bool is_rest = false;
    int semitone = 0;
    if (ch == 'p' || ch == 'r') {
        is_rest = true;
        ++p;
    }
    if (!is_rest) {
        if (ch < 'a' || ch > 'h') {
            return -1;
        }
        semitone = kLetterSemitone[ch - 'a'];
        ++p;
    }

    if (!is_rest) {
        bool has_accidental = false;
        if (*p == '#' || *p == '+') {
            ++semitone;
            ++p;
            has_accidental = true;
        }
        if (!has_accidental && (*p == '_' || *p == '-' || LowerAscii(*p) == 'b')) {
            --semitone;
            ++p;
        }
    }

    if (*p == '.') {
        dotted = true;
        ++p;
    }

    uint8_t oct = def_oct;
    if (IsDigit(*p)) {
        uint32_t parsed_oct = 0u;
        if (!ParseUint(p, parsed_oct) || parsed_oct < 1u || parsed_oct > 8u) {
            return -1;
        }
        oct = static_cast<uint8_t>(parsed_oct);
    }

    if (*p == '.') {
        dotted = true;
        ++p;
    }

    bool legato = false;
    if (*p == '~') {
        legato = true;
        ++p;
    }

    SkipSpaces(p);
    if (*p != '\0' && *p != ',') {
        return -1;
    }
    if (*p == ',') {
        ++p;
    }
    cursor = p;

    const uint32_t numer = dotted ? 360000u : 240000u;
    const uint32_t denom = static_cast<uint32_t>(bpm) * dur_div;
    const uint32_t base_ms = (numer + denom / 2u) / denom;
    tok.duration_ms = ScaleDurationByTempo((base_ms > 0u) ? base_ms : 1u, tempo_pct);
    tok.legato = legato;

    if (is_rest) {
        tok.midi = 0u;
        return 1;
    }

    const int midi = static_cast<int>(oct + 1u) * 12 + semitone;
    if (midi < static_cast<int>(kBuzzerMinMidi) || midi > static_cast<int>(kBuzzerMaxMidi)) {
        return -1;
    }
    tok.midi = static_cast<uint8_t>(midi);
    return 1;
}

bool ScanRtttlBody(const RtttlHeader &hdr, uint16_t &count_out,
                   uint32_t &duration_ms_out) noexcept {
    const char *cursor = hdr.body;
    uint16_t count = 0u;
    uint32_t total_ms = 0u;
    for (;;) {
        RtttlToken tok{};
        const int rc = ParseRtttlNext(cursor, hdr.bpm, hdr.def_dur, hdr.def_oct, 100u, tok);
        if (rc < 0) {
            return false;
        }
        if (rc == 0) {
            break;
        }
        if (count == 0xFFFFu) {
            return false;
        }
        ++count;
        total_ms += tok.duration_ms;
    }
    if (count == 0u) {
        return false;
    }
    count_out = count;
    duration_ms_out = total_ms;
    return true;
}

bool ValidateScore(const BuzzerScore &score) noexcept {
    if (score.notes == nullptr || score.count == 0u || score.ticks_per_beat == 0u ||
        score.bpm < kBuzzerMinBpm || score.bpm > kBuzzerMaxBpm ||
        score.default_gate_pct == 0u || score.default_gate_pct > 100u) {
        return false;
    }
    for (uint16_t i = 0u; i < score.count; ++i) {
        const BuzzerNote n = score.notes[i];
        if (n.Ticks() == 0u) {
            return false;
        }
        if (!n.IsRest() && (n.Midi() < kBuzzerMinMidi || n.Midi() > kBuzzerMaxMidi)) {
            return false;
        }
    }
    return true;
}

} // namespace

bool BuzzerChannel::SetLoudness(float loudness) noexcept {
    if (!ValidLoudness(loudness)) {
        return false;
    }
    loudness_ = loudness;
    return true;
}

bool BuzzerChannel::SetTranspose(int8_t semitones) noexcept {
    if (semitones < -kBuzzerMaxTranspose || semitones > kBuzzerMaxTranspose) {
        return false;
    }
    transpose_ = semitones;
    return true;
}

bool BuzzerChannel::SetTempoScale(uint16_t pct) noexcept {
    if (pct < kBuzzerMinTempoPct || pct > kBuzzerMaxTempoPct) {
        return false;
    }
    tempo_pct_ = pct;
    return true;
}

bool BuzzerChannel::SetGatePct(uint8_t pct) noexcept {
    if (pct > 100u) {
        return false;
    }
    gate_pct_ = pct;
    return true;
}

void BuzzerChannel::ResetPlayback() noexcept {
    kind_ = SourceKind::None;
    active_ = false;
    paused_ = false;
    started_ = false;
    frozen_ = false;
    infinite_ = false;
    repeat_left_ = 0u;
    cur_freq_hz_ = 0.0f;
    cur_dur_ms_ = 0u;
    cur_sound_ms_ = 0u;
    note_start_ms_ = 0u;
    frozen_elapsed_ms_ = 0u;
    tone_freq_hz_ = 0.0f;
    tone_dur_ms_ = 0u;
    tone_emitted_ = false;
    beep_pulse_idx_ = 0u;
    beep_phase_ = 0u;
    seq_count_ = 0u;
    seq_idx_ = 0u;
    raw_notes_ = nullptr;
    rtttl_body_ = nullptr;
    rtttl_cursor_ = nullptr;
}

bool BuzzerChannel::PlayTone(float freq_hz, uint32_t duration_ms) noexcept {
    if (!ValidFreq(freq_hz)) {
        return false;
    }
    ResetPlayback();
    kind_ = SourceKind::Tone;
    tone_freq_hz_ = freq_hz;
    tone_dur_ms_ = duration_ms;
    active_ = true;
    return true;
}

bool BuzzerChannel::PlayMidi(uint8_t midi_note, uint32_t duration_ms) noexcept {
    const float freq_hz = Buzzer::MidiToFreqHz(midi_note);
    return (freq_hz > 0.0f) ? PlayTone(freq_hz, duration_ms) : false;
}

bool BuzzerChannel::PlayBeep(const BuzzerBeep &beep, uint16_t repeat) noexcept {
    if (!ValidFreq(beep.freq_hz) || beep.on_ms == 0u || beep.pulse_count == 0u) {
        return false;
    }
    ResetPlayback();
    kind_ = SourceKind::Beep;
    beep_ = beep;
    infinite_ = (repeat == 0u);
    repeat_left_ = repeat;
    active_ = true;
    return true;
}

bool BuzzerChannel::PlayScore(const BuzzerScore &score, uint16_t repeat) noexcept {
    if (!ValidateScore(score)) {
        return false;
    }
    ResetPlayback();
    kind_ = SourceKind::Score;
    score_ = score;
    seq_count_ = score.count;
    infinite_ = (repeat == 0u);
    repeat_left_ = repeat;
    active_ = true;
    return true;
}

bool BuzzerChannel::PlayRtttl(const char *rtttl, uint16_t repeat) noexcept {
    RtttlHeader hdr{};
    uint16_t count = 0u;
    uint32_t dur_ms = 0u;
    if (!ParseRtttlHeader(rtttl, hdr) || !ScanRtttlBody(hdr, count, dur_ms)) {
        return false;
    }
    ResetPlayback();
    kind_ = SourceKind::Rtttl;
    rtttl_body_ = hdr.body;
    rtttl_cursor_ = hdr.body;
    rtttl_bpm_ = hdr.bpm;
    rtttl_def_dur_ = hdr.def_dur;
    rtttl_def_oct_ = hdr.def_oct;
    infinite_ = (repeat == 0u);
    repeat_left_ = repeat;
    active_ = true;
    return true;
}

bool BuzzerChannel::PlayRawScore(const BuzzerRawNote *notes, uint16_t count,
                                 uint16_t repeat) noexcept {
    if (notes == nullptr || count == 0u) {
        return false;
    }
    for (uint16_t i = 0u; i < count; ++i) {
        if (notes[i].duration_ms == 0u) {
            return false;
        }
        if (notes[i].freq_hz != 0u && !ValidFreq(static_cast<float>(notes[i].freq_hz))) {
            return false;
        }
    }
    ResetPlayback();
    kind_ = SourceKind::RawScore;
    raw_notes_ = notes;
    seq_count_ = count;
    infinite_ = (repeat == 0u);
    repeat_left_ = repeat;
    active_ = true;
    return true;
}

void BuzzerChannel::Stop() noexcept {
    ResetPlayback();
}

void BuzzerChannel::Pause() noexcept {
    if (!active_) {
        return;
    }
    paused_ = true;
}

void BuzzerChannel::Resume() noexcept {
    if (!active_) {
        return;
    }
    paused_ = false;
}

void BuzzerChannel::FreezeAt(uint32_t now_ms) noexcept {
    if (!started_ || frozen_) {
        return;
    }
    frozen_elapsed_ms_ = static_cast<uint32_t>(now_ms - note_start_ms_);
    if (cur_dur_ms_ > 0u && frozen_elapsed_ms_ > cur_dur_ms_) {
        frozen_elapsed_ms_ = cur_dur_ms_;
    }
    frozen_ = true;
}

void BuzzerChannel::OnPreempted(uint32_t now_ms) noexcept {
    if (!active_) {
        return;
    }
    if (preempt_policy_ == BuzzerPreemptPolicy::Stop) {
        Stop();
        return;
    }
    FreezeAt(now_ms);
}

bool BuzzerChannel::PullNextEvent(int8_t global_transpose) noexcept {
    switch (kind_) {
    case SourceKind::Tone:
        if (tone_emitted_) {
            return false;
        }
        tone_emitted_ = true;
        cur_freq_hz_ = tone_freq_hz_;
        cur_dur_ms_ = tone_dur_ms_;
        cur_sound_ms_ = tone_dur_ms_;
        return true;

    case SourceKind::Beep: {
        /* beep_phase_: 0 = 发声段，1 = 脉冲间隔，2 = 组间停顿。 */
        for (;;) {
            if (beep_phase_ == 0u) {
                cur_freq_hz_ = beep_.freq_hz;
                cur_dur_ms_ = beep_.on_ms;
                cur_sound_ms_ = beep_.on_ms;
                beep_phase_ = 1u;
                return true;
            }
            if (beep_phase_ == 1u) {
                ++beep_pulse_idx_;
                if (beep_pulse_idx_ < beep_.pulse_count) {
                    beep_phase_ = 0u;
                    if (beep_.off_ms > 0u) {
                        cur_freq_hz_ = 0.0f;
                        cur_dur_ms_ = beep_.off_ms;
                        cur_sound_ms_ = 0u;
                        return true;
                    }
                    continue;
                }
                beep_phase_ = 2u;
                const uint32_t gap_ms =
                    static_cast<uint32_t>(beep_.off_ms) + static_cast<uint32_t>(beep_.pause_ms);
                if (gap_ms > 0u) {
                    cur_freq_hz_ = 0.0f;
                    cur_dur_ms_ = gap_ms;
                    cur_sound_ms_ = 0u;
                    return true;
                }
            }
            beep_pulse_idx_ = 0u;
            beep_phase_ = 0u;
            if (!infinite_) {
                if (repeat_left_ <= 1u) {
                    return false;
                }
                --repeat_left_;
            }
        }
    }

    case SourceKind::Score: {
        if (seq_idx_ >= seq_count_) {
            if (!infinite_) {
                if (repeat_left_ <= 1u) {
                    return false;
                }
                --repeat_left_;
            }
            seq_idx_ = 0u;
        }
        const BuzzerNote n = score_.notes[seq_idx_++];
        cur_dur_ms_ = ScoreNoteDurationMs(n.Ticks(), score_.bpm, score_.ticks_per_beat, tempo_pct_);
        if (n.IsRest()) {
            cur_freq_hz_ = 0.0f;
            cur_sound_ms_ = 0u;
            return true;
        }
        const uint8_t eff_midi = ApplyTranspose(n.Midi(), transpose_, global_transpose);
        const uint8_t eff_gate = (gate_pct_ != 0u) ? gate_pct_ : score_.default_gate_pct;
        cur_freq_hz_ = Buzzer::MidiToFreqHz(eff_midi);
        cur_sound_ms_ = ComputeSoundMs(cur_dur_ms_, eff_gate, n.Legato());
        return true;
    }

    case SourceKind::Rtttl: {
        RtttlToken tok{};
        int rc = ParseRtttlNext(rtttl_cursor_, rtttl_bpm_, rtttl_def_dur_, rtttl_def_oct_,
                                tempo_pct_, tok);
        if (rc == 0) {
            if (!infinite_) {
                if (repeat_left_ <= 1u) {
                    return false;
                }
                --repeat_left_;
            }
            rtttl_cursor_ = rtttl_body_;
            rc = ParseRtttlNext(rtttl_cursor_, rtttl_bpm_, rtttl_def_dur_, rtttl_def_oct_,
                                tempo_pct_, tok);
        }
        if (rc <= 0) {
            return false;
        }
        cur_dur_ms_ = tok.duration_ms;
        if (tok.midi == 0u) {
            cur_freq_hz_ = 0.0f;
            cur_sound_ms_ = 0u;
            return true;
        }
        const uint8_t eff_midi = ApplyTranspose(tok.midi, transpose_, global_transpose);
        const uint8_t eff_gate = (gate_pct_ != 0u) ? gate_pct_ : kBuzzerDefaultGatePct;
        cur_freq_hz_ = Buzzer::MidiToFreqHz(eff_midi);
        cur_sound_ms_ = ComputeSoundMs(cur_dur_ms_, eff_gate, tok.legato);
        return true;
    }

    case SourceKind::RawScore: {
        if (seq_idx_ >= seq_count_) {
            if (!infinite_) {
                if (repeat_left_ <= 1u) {
                    return false;
                }
                --repeat_left_;
            }
            seq_idx_ = 0u;
        }
        const BuzzerRawNote n = raw_notes_[seq_idx_++];
        cur_freq_hz_ = static_cast<float>(n.freq_hz);
        cur_dur_ms_ = n.duration_ms;
        cur_sound_ms_ = (n.freq_hz == 0u) ? 0u : n.duration_ms;
        return true;
    }

    default:
        return false;
    }
}

bool BuzzerChannel::Step(uint32_t now_ms, int8_t global_transpose, float &out_freq_hz) noexcept {
    if (!active_ || paused_) {
        return false;
    }

    if (!started_) {
        if (!PullNextEvent(global_transpose)) {
            Stop();
            return false;
        }
        note_start_ms_ = now_ms;
        started_ = true;
        frozen_ = false;
    }
    if (frozen_) {
        note_start_ms_ = static_cast<uint32_t>(now_ms - frozen_elapsed_ms_);
        frozen_ = false;
    }

    uint32_t held = static_cast<uint32_t>(now_ms - note_start_ms_);
    uint16_t steps = 0u;
    while (cur_dur_ms_ > 0u && held >= cur_dur_ms_) {
        held -= cur_dur_ms_;
        note_start_ms_ += cur_dur_ms_;
        if (!PullNextEvent(global_transpose)) {
            Stop();
            return false;
        }
        ++steps;
        if (steps >= kMaxCatchupSteps) {
            note_start_ms_ = now_ms;
            held = 0u;
            break;
        }
    }

    const bool sounding = (cur_freq_hz_ > 0.0f) && (cur_dur_ms_ == 0u || held < cur_sound_ms_);
    out_freq_hz = sounding ? cur_freq_hz_ : 0.0f;
    return true;
}

bsp_status_t Buzzer::Init(const BuzzerConfig &cfg) noexcept {
    if (cfg.clock_ms_fn == nullptr || !ValidLoudness(cfg.default_loudness) ||
        cfg.global_transpose < -kBuzzerMaxTranspose ||
        cfg.global_transpose > kBuzzerMaxTranspose) {
        return BSP_ERR_INVALID_ARG;
    }

    *this = Buzzer{};
    bsp_pwm_cfg_t pwm_cfg{};
    pwm_cfg.timer_id = cfg.timer_id;
    pwm_cfg.channel = cfg.channel;
    pwm_cfg.period_s = 0.001f;
    pwm_cfg.duty_ratio = 0.0f;

    pwm_ = bsp_pwm_open(&pwm_cfg);
    if (pwm_ == nullptr) {
        return BSP_ERR_IO;
    }

    clock_ms_fn_ = cfg.clock_ms_fn;
    global_transpose_ = cfg.global_transpose;
    for (uint8_t i = 0u; i < kBuzzerLevelCount; ++i) {
        channels_[i].loudness_ = cfg.default_loudness;
    }
    return BSP_OK;
}

BuzzerChannel &Buzzer::Channel(BuzzerLevel level) noexcept {
    const auto raw = static_cast<unsigned>(level);
    const unsigned idx = (raw < kBuzzerLevelCount) ? raw : (kBuzzerLevelCount - 1u);
    return channels_[idx];
}

const BuzzerChannel &Buzzer::Channel(BuzzerLevel level) const noexcept {
    const auto raw = static_cast<unsigned>(level);
    const unsigned idx = (raw < kBuzzerLevelCount) ? raw : (kBuzzerLevelCount - 1u);
    return channels_[idx];
}

bool Buzzer::SetGlobalTranspose(int8_t semitones) noexcept {
    if (semitones < -kBuzzerMaxTranspose || semitones > kBuzzerMaxTranspose) {
        return false;
    }
    global_transpose_ = semitones;
    return true;
}

void Buzzer::StopAll() noexcept {
    for (uint8_t i = 0u; i < kBuzzerLevelCount; ++i) {
        channels_[i].Stop();
    }
    OutputSilence();
}

bool Buzzer::IsAnyActive() const noexcept {
    for (uint8_t i = 0u; i < kBuzzerLevelCount; ++i) {
        if (channels_[i].IsActive()) {
            return true;
        }
    }
    return false;
}

void Buzzer::OutputSilence() noexcept {
    if (pwm_ == nullptr) {
        return;
    }
    if (last_duty_ != 0.0f) {
        (void)bsp_pwm_set_duty(pwm_, 0.0f);
        last_duty_ = 0.0f;
    }
}

void Buzzer::Poll() noexcept {
    if (pwm_ == nullptr || clock_ms_fn_ == nullptr) {
        return;
    }

    const uint32_t now_ms = clock_ms_fn_();
    BuzzerChannel *winner = nullptr;
    float out_freq_hz = 0.0f;

    /* 按优先级从高到低仲裁：首个仍处于播放态的通道胜出，其余低优先级通道按策略冻结或停止。 */
    for (uint8_t i = 0u; i < kBuzzerLevelCount; ++i) {
        BuzzerChannel &ch = channels_[i];
        if (!ch.active_) {
            continue;
        }
        if (ch.paused_) {
            ch.FreezeAt(now_ms);
            continue;
        }
        if (winner == nullptr) {
            if (ch.Step(now_ms, global_transpose_, out_freq_hz)) {
                winner = &ch;
            }
            continue;
        }
        ch.OnPreempted(now_ms);
    }

    if (winner == nullptr || muted_ || out_freq_hz <= 0.0f || winner->loudness_ <= 0.0f) {
        OutputSilence();
        return;
    }

    if (std::fabs(out_freq_hz - last_freq_hz_) > 0.05f) {
        (void)bsp_pwm_set_freq_hz(pwm_, out_freq_hz);
        last_freq_hz_ = out_freq_hz;
        last_duty_ = -1.0f;
    }
    if (std::fabs(winner->loudness_ - last_duty_) > 1e-4f) {
        (void)bsp_pwm_set_duty(pwm_, winner->loudness_);
        last_duty_ = winner->loudness_;
    }
}

float Buzzer::MidiToFreqHz(uint8_t midi_note) noexcept {
    if (midi_note < kBuzzerMinMidi || midi_note > kBuzzerMaxMidi) {
        return 0.0f;
    }
    const uint32_t semi = static_cast<uint32_t>(midi_note) % 12u;
    const uint32_t oct = static_cast<uint32_t>(midi_note) / 12u;
    const uint32_t base_mhz = kOctave8MilliHz[semi];
    if (oct >= 9u) {
        return static_cast<float>(base_mhz << (oct - 9u)) * 0.001f;
    }
    const uint32_t shift = 9u - oct;
    const uint32_t rounded_mhz = (base_mhz + (1u << (shift - 1u))) >> shift;
    return static_cast<float>(rounded_mhz) * 0.001f;
}

uint32_t Buzzer::ScoreDurationMs(const BuzzerScore &score, uint16_t tempo_pct) noexcept {
    if (!ValidateScore(score) || tempo_pct < kBuzzerMinTempoPct ||
        tempo_pct > kBuzzerMaxTempoPct) {
        return 0u;
    }
    uint32_t total = 0u;
    for (uint16_t i = 0u; i < score.count; ++i) {
        total += ScoreNoteDurationMs(score.notes[i].Ticks(), score.bpm, score.ticks_per_beat,
                                     tempo_pct);
    }
    return total;
}

bool Buzzer::ParseRtttlMeta(const char *rtttl, BuzzerRtttlMeta &meta) noexcept {
    RtttlHeader hdr{};
    uint16_t count = 0u;
    uint32_t total_ms = 0u;
    if (!ParseRtttlHeader(rtttl, hdr) || !ScanRtttlBody(hdr, count, total_ms)) {
        return false;
    }
    meta.note_count = count;
    meta.bpm = hdr.bpm;
    meta.default_duration = hdr.def_dur;
    meta.default_octave = hdr.def_oct;
    meta.duration_ms = total_ms;
    return true;
}

} // namespace jf
