/**
 * @file pid.cpp
 * @brief 全功能统一 PID 控制器实现（位置/增量、2-DOF、反算跟踪、无扰切换、查表与模糊自整定）。
 */

#include "pid.hpp"
#include <cmath>

namespace jf {

namespace {

float ClampSym(float value, float bound) noexcept {
    if (bound <= 0.0f) {
        return value;
    }
    if (value > bound) {
        return bound;
    }
    if (value < -bound) {
        return -bound;
    }
    return value;
}

float Bound(float value, float low, float high) noexcept {
    return std::fmin(std::fmax(value, low), high);
}

float WrapPeriod(float value, float period) noexcept {
    return (period > 0.0f) ? std::remainder(value, period) : value;
}

bool GainsFinite(const PidGains &g) noexcept {
    return std::isfinite(g.kp) && std::isfinite(g.ki) && std::isfinite(g.kd);
}

void ResolveWeights(const PidConfig &c, float &b, float &d) noexcept {
    b = (c.structure == PidStruct::kIPd) ? 0.0f : 1.0f;
    d = (c.structure == PidStruct::kPid) ? 1.0f : 0.0f;
    if (c.structure == PidStruct::kTwoDof) {
        b = c.b;
        d = c.c;
    }
}

float LimitIntegral(const PidConfig &c, float value) noexcept {
    return (c.integral.limit > 0.0f) ? ClampSym(value, c.integral.limit) : value;
}

PidGains EvalGains(const PidConfig &c, const PidInput &in, float error, float rate) noexcept {
    PidGains result{c.kp, c.ki, c.kd};
    const PidGainConfig &g = c.gain;

    if (g.source == PidGainSource::kTable) {
        const PidGainEntry *t = g.table;
        if (in.schedule <= t[0].point) {
            return t[0].gains;
        }
        if (in.schedule >= t[g.count - 1u].point) {
            return t[g.count - 1u].gains;
        }

        uint16_t i = 0u;
        while (static_cast<uint16_t>(i + 1u) < g.count && in.schedule > t[i + 1u].point) {
            ++i;
        }
        float k = (in.schedule - t[i].point) / (t[i + 1u].point - t[i].point);
        if (g.smooth_interp) {
            k = k * k * (3.0f - 2.0f * k);
        }
        result.kp = t[i].gains.kp + k * (t[i + 1u].gains.kp - t[i].gains.kp);
        result.ki = t[i].gains.ki + k * (t[i + 1u].gains.ki - t[i].gains.ki);
        result.kd = t[i].gains.kd + k * (t[i + 1u].gains.kd - t[i].gains.kd);
        return result;
    }

    if (g.source == PidGainSource::kFuzzy) {
        const PidFuzzyConfig &f = g.fuzzy;
        float me[5]{};
        float mr[5]{};
        float delta[3]{0.0f, 0.0f, 0.0f};
        const float e = ClampSym(error * f.error_scale, 1.0f);
        const float r = ClampSym(rate * f.rate_scale, 1.0f);

        for (unsigned i = 0u; i < 5u; ++i) {
            const float center = -1.0f + 0.5f * static_cast<float>(i);
            me[i] = std::fmax(0.0f, 1.0f - 2.0f * std::fabs(e - center));
            mr[i] = std::fmax(0.0f, 1.0f - 2.0f * std::fabs(r - center));
        }

        float total = 0.0f;
        for (unsigned i = 0u; i < 5u; ++i) {
            for (unsigned j = 0u; j < 5u; ++j) {
                const float w = me[i] * mr[j];
                total += w;
                for (unsigned k = 0u; k < 3u; ++k) {
                    delta[k] += w * f.rules->delta[k][i][j];
                }
            }
        }

        if (total > 0.0f) {
            result.kp += f.delta_scale.kp * delta[0] / total;
            result.ki += f.delta_scale.ki * delta[1] / total;
            result.kd += f.delta_scale.kd * delta[2] / total;
        }
        result.kp = Bound(result.kp, f.min_gains.kp, f.max_gains.kp);
        result.ki = Bound(result.ki, f.min_gains.ki, f.max_gains.ki);
        result.kd = Bound(result.kd, f.min_gains.kd, f.max_gains.kd);
    }

    return result;
}

} // namespace

bool Pid::ConfigValid(const PidConfig &c) noexcept {
    if (!std::isfinite(c.kp) || !std::isfinite(c.ki) || !std::isfinite(c.kd) ||
        !std::isfinite(c.max_out) || c.max_out < 0.0f ||
        !std::isfinite(c.deadband) || c.deadband < 0.0f ||
        !std::isfinite(c.d_limit) || c.d_limit < 0.0f ||
        !std::isfinite(c.d_lpf_rc_s) || c.d_lpf_rc_s < 0.0f ||
        !std::isfinite(c.out_lpf_rc_s) || c.out_lpf_rc_s < 0.0f ||
        !std::isfinite(c.error_period) || c.error_period < 0.0f ||
        !std::isfinite(c.max_dt_s) || c.max_dt_s < 0.0f) {
        return false;
    }

    if (static_cast<uint8_t>(c.form) > static_cast<uint8_t>(PidForm::kIncremental) ||
        static_cast<uint8_t>(c.structure) > static_cast<uint8_t>(PidStruct::kTwoDof) ||
        static_cast<uint8_t>(c.integral.separation) > static_cast<uint8_t>(PidSeparation::kReset) ||
        static_cast<uint8_t>(c.integral.method) > static_cast<uint8_t>(PidIntMethod::kTrapezoidal) ||
        static_cast<uint8_t>(c.antiwindup.mode) > static_cast<uint8_t>(PidAntiwindup::kBackCalc) ||
        static_cast<uint8_t>(c.gain.source) > static_cast<uint8_t>(PidGainSource::kFuzzy)) {
        return false;
    }

    if (!std::isfinite(c.integral.limit) || c.integral.limit < 0.0f ||
        !std::isfinite(c.integral.sep_threshold) || c.integral.sep_threshold < 0.0f ||
        (c.integral.separation != PidSeparation::kOff && c.integral.sep_threshold <= 0.0f) ||
        !std::isfinite(c.integral.coef_a) || c.integral.coef_a < 0.0f ||
        !std::isfinite(c.integral.coef_b) || c.integral.coef_b < 0.0f) {
        return false;
    }

    if (!std::isfinite(c.antiwindup.tracking_time_s) || c.antiwindup.tracking_time_s < 0.0f ||
        (c.antiwindup.mode == PidAntiwindup::kBackCalc && c.antiwindup.tracking_time_s <= 0.0f) ||
        (c.antiwindup.mode != PidAntiwindup::kNone && c.max_out <= 0.0f)) {
        return false;
    }

    if (c.structure == PidStruct::kTwoDof &&
        (!std::isfinite(c.b) || c.b < 0.0f || c.b > 1.0f ||
         !std::isfinite(c.c) || c.c < 0.0f || c.c > 1.0f)) {
        return false;
    }

    float b = 1.0f;
    float d = 1.0f;
    ResolveWeights(c, b, d);
    if (c.error_period > 0.0f && b != 1.0f) {
        return false;
    }

    if (c.gain.source == PidGainSource::kTable) {
        if (c.gain.table == nullptr || c.gain.count == 0u) {
            return false;
        }
        for (uint16_t i = 0u; i < c.gain.count; ++i) {
            if (!std::isfinite(c.gain.table[i].point) ||
                !GainsFinite(c.gain.table[i].gains) ||
                (i > 0u && c.gain.table[i].point <= c.gain.table[i - 1u].point)) {
                return false;
            }
        }
    }

    if (c.gain.source == PidGainSource::kFuzzy) {
        const PidFuzzyConfig &f = c.gain.fuzzy;
        if (f.rules == nullptr ||
            !std::isfinite(f.error_scale) || f.error_scale <= 0.0f ||
            !std::isfinite(f.rate_scale) || f.rate_scale <= 0.0f ||
            !std::isfinite(f.rate_rc_s) || f.rate_rc_s < 0.0f ||
            !GainsFinite(f.delta_scale) ||
            !GainsFinite(f.min_gains) ||
            !GainsFinite(f.max_gains) ||
            f.min_gains.kp > f.max_gains.kp ||
            f.min_gains.ki > f.max_gains.ki ||
            f.min_gains.kd > f.max_gains.kd) {
            return false;
        }
        for (unsigned g = 0u; g < 3u; ++g) {
            for (unsigned i = 0u; i < 5u; ++i) {
                for (unsigned j = 0u; j < 5u; ++j) {
                    if (!std::isfinite(f.rules->delta[g][i][j])) {
                        return false;
                    }
                }
            }
        }
    }

    return true;
}

float Pid::Fail(float measure, PidStatus status) noexcept {
    Reset(measure);
    state_.status = status;
    return 0.0f;
}

void Pid::Reset(float measure) noexcept {
    state_ = PidState{};
    const float m = std::isfinite(measure) ? measure : 0.0f;
    state_.measure = m;
    state_.last_measure = m;
    state_.ref = m;
    state_.last_ref = m;
}

bool Pid::Init(const PidConfig &cfg) noexcept {
    /* 允许调用方传入自身 Config() 重新初始化，先拷贝再清空状态。 */
    const PidConfig copy = cfg;
    cfg_ = copy;
    state_ = PidState{};
    cfg_valid_ = ConfigValid(copy);
    if (!cfg_valid_) {
        state_.status = PidStatus::kBadConfig;
    }
    return cfg_valid_;
}

bool Pid::SetConfig(const PidConfig &cfg) noexcept {
    const PidConfig copy = cfg;
    cfg_ = copy;
    cfg_valid_ = ConfigValid(copy);
    if (!cfg_valid_) {
        state_.status = PidStatus::kBadConfig;
    }
    return cfg_valid_;
}

float Pid::Step(const PidInput &in) noexcept {
    if (!cfg_valid_) {
        return Fail(in.measure, PidStatus::kBadConfig);
    }

    const uint32_t known_flags =
        kPidInError | kPidInMeasureRate | kPidInRefRate | kPidInFreezeIntegral;
    if (!std::isfinite(in.measure) || !std::isfinite(in.ref) ||
        !std::isfinite(in.dt_s) || in.dt_s <= 0.0f ||
        (cfg_.max_dt_s > 0.0f && in.dt_s > cfg_.max_dt_s) ||
        !std::isfinite(in.feedforward) || (in.flags & ~known_flags) != 0u ||
        ((in.flags & kPidInError) != 0u && !std::isfinite(in.error)) ||
        ((in.flags & kPidInMeasureRate) != 0u && !std::isfinite(in.measure_rate)) ||
        ((in.flags & kPidInRefRate) != 0u && !std::isfinite(in.ref_rate)) ||
        (cfg_.gain.source == PidGainSource::kTable && !std::isfinite(in.schedule))) {
        return Fail(in.measure, PidStatus::kBadInput);
    }

    float b = 1.0f;
    float weight_d = 1.0f;
    ResolveWeights(cfg_, b, weight_d);

    if ((in.flags & kPidInError) != 0u &&
        cfg_.structure != PidStruct::kPid && cfg_.structure != PidStruct::kPiD) {
        return Fail(in.measure, PidStatus::kBadInput);
    }

    const float dt = in.dt_s;
    const bool seed = state_.seed_pending;
    const float raw_err = ((in.flags & kPidInError) != 0u) ? in.error : (in.ref - in.measure);
    const float error = WrapPeriod(raw_err, cfg_.error_period);
    const float erate =
        state_.history_valid ? (WrapPeriod(error - state_.last_err, cfg_.error_period) / dt) : 0.0f;
    const float rate_rc =
        (cfg_.gain.source == PidGainSource::kFuzzy) ? cfg_.gain.fuzzy.rate_rc_s : 0.0f;
    const float fuzzy_rate = state_.fuzzy_rate + (dt / (rate_rc + dt)) * (erate - state_.fuzzy_rate);
    const PidGains g = EvalGains(cfg_, in, error, fuzzy_rate);

    const bool separated = (cfg_.integral.separation != PidSeparation::kOff) &&
                           (std::fabs(error) > cfg_.integral.sep_threshold);
    const bool muted = separated && (cfg_.integral.separation == PidSeparation::kMute);
    const bool dead = (cfg_.deadband > 0.0f) && (std::fabs(error) <= cfg_.deadband);
    const bool frozen = separated || dead || seed || ((in.flags & kPidInFreezeIntegral) != 0u);

    float scale = frozen ? 0.0f : 1.0f;
    if (cfg_.integral.changing_rate && (error * state_.i_out > 0.0f) &&
        (std::fabs(error) > cfg_.integral.coef_b)) {
        scale *= (cfg_.integral.coef_a > 0.0f)
                     ? Bound((cfg_.integral.coef_a + cfg_.integral.coef_b - std::fabs(error)) /
                                 cfg_.integral.coef_a,
                             0.0f, 1.0f)
                     : 0.0f;
    }

    float delta_i = (cfg_.integral.method == PidIntMethod::kTrapezoidal)
                        ? (g.ki * 0.5f * (error + state_.last_err) * dt)
                        : (g.ki * error * dt);
    delta_i *= scale;

    float old_i = state_.i_out;
    if ((separated && cfg_.integral.separation == PidSeparation::kReset) ||
        (g.ki == 0.0f && !cfg_.antiwindup.allow_zero_ki_tracking)) {
        old_i = 0.0f;
    }

    float candidate = LimitIntegral(cfg_, old_i + delta_i);
    const float p = (b == 1.0f) ? (g.kp * error) : (g.kp * (b * in.ref - in.measure));

    float d = 0.0f;
    const bool has_ext_rate = (in.flags & (kPidInMeasureRate | kPidInRefRate)) != 0u;
    if (has_ext_rate) {
        const float rr = ((in.flags & kPidInRefRate) != 0u)
                             ? in.ref_rate
                             : (state_.history_valid
                                    ? (WrapPeriod(in.ref - state_.last_ref, cfg_.error_period) / dt)
                                    : 0.0f);
        if (weight_d != 0.0f && (in.flags & kPidInRefRate) == 0u && !state_.history_valid) {
            return Fail(in.measure, PidStatus::kBadInput);
        }

        const float yr =
            ((in.flags & kPidInMeasureRate) != 0u)
                ? in.measure_rate
                : (state_.history_valid
                       ? (WrapPeriod(in.measure - state_.last_measure, cfg_.error_period) / dt)
                       : 0.0f);
        d = g.kd * (weight_d * rr - yr);
    }
    if (!has_ext_rate && state_.history_valid) {
        const float dy = WrapPeriod(in.measure - state_.last_measure, cfg_.error_period);
        const float dr = WrapPeriod(in.ref - state_.last_ref, cfg_.error_period);
        const float diff = (weight_d == 1.0f)
                               ? WrapPeriod(error - state_.last_err, cfg_.error_period)
                               : (weight_d * dr - dy);
        d = g.kd * diff / dt;
    }

    if (cfg_.d_lpf_rc_s > 0.0f && !state_.filter_seed) {
        d = (dt * d + cfg_.d_lpf_rc_s * state_.last_d_out) / (dt + cfg_.d_lpf_rc_s);
    }
    if (cfg_.d_limit > 0.0f) {
        d = ClampSym(d, cfg_.d_limit);
    }

    const float ff = in.feedforward;
    float active_i = muted ? 0.0f : candidate;
    float raw = p + active_i + d + ff;

    if (cfg_.form == PidForm::kIncremental && state_.history_valid && !seed) {
        raw = state_.accumulator + (p - state_.last_p) + (active_i - state_.last_active_i) +
              (d - state_.last_d) + (ff - state_.diag.feedforward);
    }

    if (cfg_.antiwindup.mode == PidAntiwindup::kConditional && cfg_.max_out > 0.0f &&
        ((raw > cfg_.max_out && delta_i > 0.0f) || (raw < -cfg_.max_out && delta_i < 0.0f))) {
        raw -= muted ? 0.0f : (candidate - old_i);
        candidate = old_i;
        active_i = muted ? 0.0f : candidate;
        delta_i = 0.0f;
    }

    float filtered = raw;
    if (cfg_.out_lpf_rc_s > 0.0f) {
        filtered = (dt * raw + cfg_.out_lpf_rc_s * state_.filter_output) / (dt + cfg_.out_lpf_rc_s);
    }

    const float command = dead ? 0.0f : ClampSym(filtered, cfg_.max_out);
    const bool has_out_limit = (cfg_.max_out > 0.0f);
    const bool project = (cfg_.form == PidForm::kIncremental) &&
                         (cfg_.antiwindup.mode != PidAntiwindup::kBackCalc) && has_out_limit;

    /* 增量式普通模式做输出投影；反算模式保留 raw，由单一反算环节修正饱和差。 */
    float accumulator = raw;
    if (project && !muted && !(separated && cfg_.integral.separation == PidSeparation::kReset) &&
        (g.ki != 0.0f || cfg_.antiwindup.allow_zero_ki_tracking)) {
        candidate = LimitIntegral(cfg_, candidate + (ClampSym(raw, cfg_.max_out) - raw));
        accumulator += candidate - active_i;
        active_i = candidate;
    }

    const float tracking_alpha =
        (cfg_.antiwindup.mode == PidAntiwindup::kBackCalc &&
         !(separated && cfg_.integral.separation == PidSeparation::kReset) &&
         (g.ki != 0.0f || cfg_.antiwindup.allow_zero_ki_tracking))
            ? -std::expm1(-dt / cfg_.antiwindup.tracking_time_s)
            : 0.0f;

    const float next_integral =
        LimitIntegral(cfg_, candidate + tracking_alpha * (command - raw));
    if (!std::isfinite(filtered) || !std::isfinite(next_integral) || !std::isfinite(raw)) {
        return Fail(in.measure, PidStatus::kNumeric);
    }

    const bool out_limited = has_out_limit && (filtered > cfg_.max_out || filtered < -cfg_.max_out);

    state_.fuzzy_rate = fuzzy_rate;
    state_.tracking_base = candidate;
    state_.tracking_alpha = tracking_alpha;
    state_.i_out = next_integral;
    state_.diag = PidDiag{
        g,
        raw,
        filtered,
        command,
        command,
        ff,
        fuzzy_rate,
        scale,
        separated,
        frozen,
        out_limited,
        false,
    };
    state_.accumulator = accumulator;
    state_.last_p = p;
    state_.last_d = d;
    state_.last_active_i = active_i;
    state_.filter_output = command;
    state_.last_ref = in.ref;
    state_.track_open = true;
    state_.external_received = false;
    state_.seed_pending = false;
    state_.filter_seed = false;

    state_.measure = in.measure;
    state_.last_measure = in.measure;
    state_.ref = in.ref;
    state_.err = error;
    state_.last_err = error;
    state_.p_out = p;
    state_.d_out = d;
    state_.last_d_out = d;
    state_.i_term = delta_i;
    state_.out = command;
    state_.last_out = command;
    state_.dt_s = dt;
    state_.history_valid = true;
    state_.saturated = out_limited;
    state_.status = PidStatus::kOk;
    return command;
}

float Pid::Update(float ref, float measure, float dt_s) noexcept {
    PidInput in{};
    in.measure = measure;
    in.ref = ref;
    in.dt_s = dt_s;
    return Step(in);
}

float Pid::UpdateFF(float ref, float measure, float feedforward, float dt_s) noexcept {
    PidInput in{};
    in.measure = measure;
    in.ref = ref;
    in.dt_s = dt_s;
    in.feedforward = feedforward;
    return Step(in);
}

float Pid::UpdateExt(float measure, float error, float measure_rate, float dt_s) noexcept {
    PidInput in{};
    in.measure = measure;
    in.ref = measure + error;
    in.dt_s = dt_s;
    in.error = error;
    in.measure_rate = measure_rate;
    in.flags = kPidInError | kPidInMeasureRate;
    return Step(in);
}

bool Pid::TrackApplied(float applied) noexcept {
    if (!cfg_valid_ || !std::isfinite(applied) || !state_.track_open ||
        state_.external_received || state_.status != PidStatus::kOk) {
        return false;
    }

    const float tracked = state_.tracking_base + state_.tracking_alpha * (applied - state_.diag.raw);
    if (!std::isfinite(tracked)) {
        (void)Fail(state_.measure, PidStatus::kNumeric);
        return false;
    }

    state_.i_out = LimitIntegral(cfg_, tracked);
    state_.diag.applied = applied;
    state_.diag.external_limited = (applied != state_.diag.command);
    state_.external_received = true;
    state_.saturated = state_.saturated || state_.diag.external_limited;
    return true;
}

bool Pid::ReconfigureTracked(const PidConfig &cfg, const PidInput &in,
                             float target_output) noexcept {
    const PidConfig copy = cfg;
    if (!Init(copy)) {
        return false;
    }
    if (!std::isfinite(target_output)) {
        (void)Fail(0.0f, PidStatus::kBadInput);
        return false;
    }

    Reset(in.measure);
    /* 种入当前误差与目标历史，获取本拍 P/D/FF 及有效增益并抑制切换冲击。 */
    state_.history_valid = true;
    state_.last_err = WrapPeriod(((in.flags & kPidInError) != 0u) ? in.error : (in.ref - in.measure),
                                 copy.error_period);
    state_.last_ref = in.ref;
    state_.seed_pending = true;
    state_.filter_seed = true;

    (void)Step(in);
    if (state_.status != PidStatus::kOk) {
        return false;
    }

    const float needed = target_output - state_.p_out - state_.d_out - in.feedforward;
    const bool muted =
        state_.diag.separation_active && (copy.integral.separation == PidSeparation::kMute);
    const bool reset =
        state_.diag.separation_active && (copy.integral.separation == PidSeparation::kReset);
    const bool can_bias = (state_.diag.gains.ki != 0.0f) || copy.antiwindup.allow_zero_ki_tracking;

    state_.i_out = (muted || reset || !can_bias) ? 0.0f : LimitIntegral(copy, needed);
    const float reachable_raw = state_.p_out + state_.i_out + state_.d_out + in.feedforward;
    const float reachable = ClampSym(reachable_raw, copy.max_out);
    const bool dead = (copy.deadband > 0.0f) && (std::fabs(state_.err) <= copy.deadband);

    state_.out = dead ? 0.0f : reachable;
    state_.last_out = state_.out;
    state_.filter_output = state_.out;
    state_.accumulator = state_.out;
    state_.last_active_i = state_.i_out;
    state_.diag.raw = state_.out;
    state_.diag.filtered = state_.out;
    state_.diag.command = state_.out;
    state_.diag.applied = state_.out;
    state_.diag.output_limited =
        (copy.max_out > 0.0f) && (reachable_raw > copy.max_out || reachable_raw < -copy.max_out);
    state_.diag.external_limited = false;
    state_.saturated = state_.diag.output_limited;
    state_.seed_pending = true;
    state_.track_open = false;

    const bool ok =
        std::fabs(state_.out - target_output) <= 1e-5f * (1.0f + std::fabs(target_output));
    state_.status = ok ? PidStatus::kOk : PidStatus::kTrackUnreachable;
    return ok;
}

} // namespace jf
