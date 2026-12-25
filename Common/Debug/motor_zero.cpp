/**
 * @file motor_zero.cpp
 * @brief DM / DJI 电机零点观测与标定状态机实现（EmberProbe Live Watch 面板驱动）。
 */

#include "motor_zero.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstddef>
#include <cstring>

namespace jf {

namespace {

inline constexpr uint32_t kDefaultSettleMs = 200u;
inline constexpr uint32_t kDefaultDmPollMs = 20u;
inline constexpr uint32_t kDefaultHwDisableMs = 20u;
inline constexpr uint32_t kDefaultHwSaveMs = 120u;
inline constexpr uint32_t kDefaultHwVerifyMs = 400u;
inline constexpr float kDefaultMaxVelRadS = 0.05f;
inline constexpr float kDefaultMaxJitterRad = 0.015f;
inline constexpr float kDefaultHwVerifyTolRad = 0.03f;
inline constexpr uint32_t kDjiEcdCounts = 8192u;
inline constexpr uint32_t kVerifyMinFrames = 2u;
inline constexpr uint8_t kFailNone = 0xFFu;

} // namespace

void MotorZero::ClearPanel(volatile MotorZeroPanel *panel) noexcept {
    volatile auto *dst = reinterpret_cast<volatile uint8_t *>(panel);
    for (std::size_t i = 0u; i < sizeof(*panel); ++i) {
        dst[i] = 0u;
    }
    panel->fail_idx = kFailNone;
}

uint16_t MotorZero::ComputeDjiZeroEcd(const DjiMotor &dji, float mean_raw_rad,
                                      float ref_angle_rad) noexcept {
    const DjiMotorConfig &cfg = dji.Config();
    const float sign = cfg.reverse ? -1.0f : 1.0f;
    const float gear = (cfg.gear_ratio > 0.0f) ? cfg.gear_ratio : 1.0f;
    const float zero_rad = Wrap2Pi(mean_raw_rad - sign * ref_angle_rad * gear);
    const long counts = std::lround(zero_rad * (static_cast<float>(kDjiEcdCounts) / kTwoPi));
    const long mod = static_cast<long>(kDjiEcdCounts);
    const uint32_t wrapped = static_cast<uint32_t>(((counts % mod) + mod) % mod);
    return static_cast<uint16_t>(wrapped);
}

void MotorZero::ResetPairPeaks() noexcept {
    for (uint8_t i = 0u; i < pair_count_; ++i) {
        pair_max_diff_deg_[i] = 0.0f;
    }
}

void MotorZero::Finish(MotorZeroResult result, uint8_t fail_idx) noexcept {
    phase_ = MotorZeroPhase::Idle;
    active_cmd_ = MotorZeroCmd::None;
    active_mask_ = 0u;
    panel_->phase = static_cast<uint8_t>(MotorZeroPhase::Idle);
    panel_->result = static_cast<uint8_t>(result);
    panel_->fail_idx = fail_idx;
    panel_->cmd_seq = panel_->cmd_seq + 1u;
}

void MotorZero::CaptureSnapshots(Snapshot snaps[kMotorZeroMaxMotors]) const noexcept {
    for (uint8_t i = 0u; i < motor_count_; ++i) {
        const MotorZeroEntryConfig &entry = motors_[i];
        Snapshot &s = snaps[i];
        s = Snapshot{};

        if (entry.type == MotorZeroDevType::Dm) {
            const DmMotorState st = entry.dm->GetState();
            s.online = st.online;
            s.err_state = static_cast<uint8_t>(st.err_state);
            s.raw_pos_rad = st.raw_pos_rad;
            s.zero_offset_rad = entry.dm->Config().zero_offset_rad;
            s.mech_rad = st.pos_rad;
            s.vel_rad_s = st.vel_rad_s;
            s.rx_count = st.rx_count;
            continue;
        }

        const DjiMotorState st = entry.dji->GetState();
        s.online = st.online;
        s.raw_ecd = st.raw_ecd;
        s.zero_ecd = entry.dji->Config().zero_ecd;
        s.raw_pos_rad =
            (static_cast<float>(st.raw_ecd) * kTwoPi) / static_cast<float>(kDjiEcdCounts);
        s.mech_rad = st.total_angle_rad;
        s.vel_rad_s = st.vel_rad_s;
        s.rx_count = st.rx_count;
    }
}

void MotorZero::SyncPanel(const Snapshot snaps[kMotorZeroMaxMotors], bool armed) noexcept {
    volatile MotorZeroPanel *p = panel_;
    p->armed = armed ? 1u : 0u;
    p->phase = static_cast<uint8_t>(phase_);
    p->motor_count = motor_count_;
    p->pair_count = pair_count_;

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        volatile MotorZeroMotorView &mv = p->motors[i];
        mv.type = static_cast<uint8_t>(motors_[i].type);
        mv.online = snaps[i].online ? 1u : 0u;
        mv.err_state = snaps[i].err_state;
        mv.calibrated = ((calibrated_mask_ & (1u << i)) != 0u) ? 1u : 0u;
        mv.raw_ecd = snaps[i].raw_ecd;
        mv.zero_ecd = snaps[i].zero_ecd;
        mv.raw_pos_rad = snaps[i].raw_pos_rad;
        mv.zero_offset_rad = snaps[i].zero_offset_rad;
        mv.mech_angle_deg = snaps[i].mech_rad * kRadToDeg;
        mv.vel_rad_s = snaps[i].vel_rad_s;
    }

    for (uint8_t i = 0u; i < pair_count_; ++i) {
        const MotorZeroPairConfig &pc = pairs_[i];
        volatile MotorZeroPairView &pv = p->pairs[i];
        const bool both_online = snaps[pc.left_idx].online && snaps[pc.right_idx].online;

        pv.left_idx = pc.left_idx;
        pv.right_idx = pc.right_idx;
        pv.valid = both_online ? 1u : 0u;

        if (!both_online) {
            continue;
        }

        const float left_rad = snaps[pc.left_idx].mech_rad;
        const float right_rad = snaps[pc.right_idx].mech_rad;
        const float diff_rad =
            pc.mirror ? ((left_rad + right_rad) - pc.mirror_sum_rad) : (left_rad - right_rad);
        const float diff_deg = diff_rad * kRadToDeg;
        const float abs_diff_deg = std::fabs(diff_deg);

        if (abs_diff_deg > pair_max_diff_deg_[i]) {
            pair_max_diff_deg_[i] = abs_diff_deg;
        }

        pv.diff_deg = diff_deg;
        pv.max_abs_diff_deg = pair_max_diff_deg_[i];
    }
}

void MotorZero::PollDmKeepalive(uint32_t mask, uint32_t now_ms) noexcept {
    if (has_dm_polled_ && (now_ms - last_dm_poll_ms_) < dm_poll_period_ms_) {
        return;
    }

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((mask & (1u << i)) == 0u || motors_[i].type != MotorZeroDevType::Dm) {
            continue;
        }
        (void)motors_[i].dm->Disable();
    }
    last_dm_poll_ms_ = now_ms;
    has_dm_polled_ = true;
}

void MotorZero::BeginSettle(MotorZeroCmd cmd, uint32_t mask, uint32_t now_ms) noexcept {
    for (uint8_t i = 0u; i < kMotorZeroMaxMotors; ++i) {
        work_[i] = SlotWork{};
    }
    active_cmd_ = cmd;
    active_mask_ = mask;
    phase_ = MotorZeroPhase::Settle;
    phase_start_ms_ = now_ms;
    panel_->result = static_cast<uint8_t>(MotorZeroResult::Busy);
    panel_->fail_idx = kFailNone;
}

void MotorZero::HandleCmd(bool armed, uint32_t now_ms) noexcept {
    const uint16_t raw_cmd = panel_->cmd;
    if (raw_cmd == static_cast<uint16_t>(MotorZeroCmd::None)) {
        return;
    }

    /* 立即自清零命令槽，防止 Live Watch 维持旧值导致重复写 Flash。 */
    panel_->cmd = static_cast<uint16_t>(MotorZeroCmd::None);

    if (phase_ != MotorZeroPhase::Idle) {
        return;
    }

    if (raw_cmd == static_cast<uint16_t>(MotorZeroCmd::ResetPairMax)) {
        ResetPairPeaks();
        Finish(MotorZeroResult::Ok, kFailNone);
        return;
    }

    if (!armed) {
        Finish(MotorZeroResult::NotArmed, kFailNone);
        return;
    }

    if (raw_cmd == static_cast<uint16_t>(MotorZeroCmd::SaveStore)) {
        const bsp_status_t st = SaveStore();
        if (st == BSP_OK) {
            Finish(MotorZeroResult::Ok, kFailNone);
            return;
        }
        if (st == BSP_ERR_UNSUPPORTED) {
            Finish(MotorZeroResult::NoStore, kFailNone);
            return;
        }
        Finish(MotorZeroResult::StoreFail, kFailNone);
        return;
    }

    if (raw_cmd != static_cast<uint16_t>(MotorZeroCmd::HwZero) &&
        raw_cmd != static_cast<uint16_t>(MotorZeroCmd::SoftZero)) {
        Finish(MotorZeroResult::Unsupported, kFailNone);
        return;
    }

    const uint32_t valid_mask = (1u << motor_count_) - 1u;
    const uint32_t target_mask = panel_->target_mask;
    if (target_mask == 0u || (target_mask & ~valid_mask) != 0u) {
        Finish(MotorZeroResult::InvalidTarget, kFailNone);
        return;
    }

    if (raw_cmd == static_cast<uint16_t>(MotorZeroCmd::HwZero)) {
        for (uint8_t i = 0u; i < motor_count_; ++i) {
            if ((target_mask & (1u << i)) != 0u && motors_[i].type != MotorZeroDevType::Dm) {
                Finish(MotorZeroResult::Unsupported, i);
                return;
            }
        }
    }

    BeginSettle(static_cast<MotorZeroCmd>(raw_cmd), target_mask, now_ms);
}

bool MotorZero::StepSettle(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept {
    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((active_mask_ & (1u << i)) == 0u) {
            continue;
        }

        if (!snaps[i].online) {
            Finish(MotorZeroResult::Offline, i);
            return false;
        }
        if (std::fabs(snaps[i].vel_rad_s) > max_vel_rad_s_) {
            Finish(MotorZeroResult::Moving, i);
            return false;
        }

        SlotWork &w = work_[i];
        if (motors_[i].type == MotorZeroDevType::Dm) {
            const float pos = snaps[i].raw_pos_rad;
            if (w.samples == 0u) {
                w.dm_min_rad = pos;
                w.dm_max_rad = pos;
            }
            if (pos < w.dm_min_rad) {
                w.dm_min_rad = pos;
            }
            if (pos > w.dm_max_rad) {
                w.dm_max_rad = pos;
            }
            if ((w.dm_max_rad - w.dm_min_rad) > max_jitter_rad_) {
                Finish(MotorZeroResult::Moving, i);
                return false;
            }
            w.dm_sum_rad += pos;
            w.samples++;
            continue;
        }

        /* DJI 编码器使用单位圆向量累积，避免 0 / 8191 跨零处算术平均翻转 180°。 */
        const float theta = snaps[i].raw_pos_rad;
        if (w.samples == 0u) {
            w.dji_first_rad = theta;
        }

        const float dev_rad = std::fabs(AngleDiffRad(theta, w.dji_first_rad));
        if (dev_rad > w.dji_max_dev_rad) {
            w.dji_max_dev_rad = dev_rad;
        }
        if (w.dji_max_dev_rad > max_jitter_rad_) {
            Finish(MotorZeroResult::Moving, i);
            return false;
        }

        w.dji_sum_cos += std::cos(theta);
        w.dji_sum_sin += std::sin(theta);
        w.samples++;
    }

    if ((now_ms - phase_start_ms_) < settle_ms_) {
        return false;
    }

    if (active_cmd_ == MotorZeroCmd::SoftZero) {
        for (uint8_t i = 0u; i < motor_count_; ++i) {
            if ((active_mask_ & (1u << i)) == 0u) {
                continue;
            }

            const SlotWork &w = work_[i];
            if (motors_[i].type == MotorZeroDevType::Dm) {
                const float mean_raw = w.dm_sum_rad / static_cast<float>(w.samples);
                const float offset = mean_raw - motors_[i].ref_angle_rad;
                (void)motors_[i].dm->SetZeroOffset(offset);
                calibrated_mask_ |= (1u << i);
                continue;
            }

            const float mean_raw = Wrap2Pi(std::atan2(w.dji_sum_sin, w.dji_sum_cos));
            const uint16_t zero_ecd =
                ComputeDjiZeroEcd(*motors_[i].dji, mean_raw, motors_[i].ref_angle_rad);
            (void)motors_[i].dji->SetZeroEcd(zero_ecd);
            calibrated_mask_ |= (1u << i);
        }
        ResetPairPeaks();
        Finish(MotorZeroResult::Ok, kFailNone);
        return true;
    }

    /* DM 硬件设零前先显式发 0xFD 失能，确保电机退出闭环态。 */
    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((active_mask_ & (1u << i)) == 0u) {
            continue;
        }
        if (motors_[i].dm->Disable() != BSP_OK) {
            Finish(MotorZeroResult::TxFail, i);
            return false;
        }
    }
    phase_ = MotorZeroPhase::HwDisable;
    phase_start_ms_ = now_ms;
    return false;
}

void MotorZero::StepHwDisable(uint32_t now_ms) noexcept {
    if ((now_ms - phase_start_ms_) < hw_disable_wait_ms_) {
        return;
    }

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((active_mask_ & (1u << i)) == 0u) {
            continue;
        }
        if (motors_[i].dm->SaveZero() != BSP_OK) {
            Finish(MotorZeroResult::TxFail, i);
            return;
        }
    }
    phase_ = MotorZeroPhase::HwSave;
    phase_start_ms_ = now_ms;
}

void MotorZero::StepHwSave(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept {
    if ((now_ms - phase_start_ms_) < hw_save_wait_ms_) {
        return;
    }

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((active_mask_ & (1u << i)) == 0u) {
            continue;
        }
        work_[i].verify_base_rx = snaps[i].rx_count;
        work_[i].verify_ok = false;
        (void)motors_[i].dm->Disable();
    }

    phase_ = MotorZeroPhase::HwVerify;
    phase_start_ms_ = now_ms;
    last_dm_poll_ms_ = now_ms;
    has_dm_polled_ = true;
}

bool MotorZero::StepHwVerify(const Snapshot snaps[kMotorZeroMaxMotors], uint32_t now_ms) noexcept {
    uint32_t pending_mask = 0u;
    uint8_t first_pending = kFailNone;

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((active_mask_ & (1u << i)) == 0u || work_[i].verify_ok) {
            continue;
        }

        /* 要求至少收到 2 帧设零后的有效反馈，跨越 DmMotor 的单帧毛刺拦截窗口后再判定残差。 */
        const uint32_t rx_delta = snaps[i].rx_count - work_[i].verify_base_rx;
        if (rx_delta >= kVerifyMinFrames && std::fabs(snaps[i].raw_pos_rad) <= hw_verify_tol_rad_) {
            work_[i].verify_ok = true;
            continue;
        }

        pending_mask |= (1u << i);
        if (first_pending == kFailNone) {
            first_pending = i;
        }
    }

    if (pending_mask == 0u) {
        for (uint8_t i = 0u; i < motor_count_; ++i) {
            if ((active_mask_ & (1u << i)) == 0u) {
                continue;
            }
            (void)motors_[i].dm->SetZeroOffset(-motors_[i].ref_angle_rad);
            calibrated_mask_ |= (1u << i);
        }
        ResetPairPeaks();
        Finish(MotorZeroResult::Ok, kFailNone);
        return true;
    }

    if ((now_ms - phase_start_ms_) >= hw_verify_timeout_ms_) {
        Finish(MotorZeroResult::VerifyFail, first_pending);
        return false;
    }

    PollDmKeepalive(pending_mask, now_ms);
    return false;
}

bsp_status_t MotorZero::Init(const MotorZeroConfig &cfg, volatile MotorZeroPanel *panel) noexcept {
    if (panel == nullptr || cfg.motors == nullptr || cfg.motor_count == 0u ||
        cfg.motor_count > kMotorZeroMaxMotors || cfg.pair_count > kMotorZeroMaxPairs) {
        return BSP_ERR_INVALID_ARG;
    }

    if (cfg.pair_count > 0u && cfg.pairs == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }

    for (uint8_t i = 0u; i < cfg.motor_count; ++i) {
        const MotorZeroEntryConfig &e = cfg.motors[i];
        if (!std::isfinite(e.ref_angle_rad)) {
            return BSP_ERR_INVALID_ARG;
        }
        if (e.type == MotorZeroDevType::Dm) {
            if (e.dm == nullptr || !e.dm->IsInitialized()) {
                return BSP_ERR_INVALID_ARG;
            }
            continue;
        }
        if (e.type == MotorZeroDevType::Dji) {
            if (e.dji == nullptr || !e.dji->IsInitialized()) {
                return BSP_ERR_INVALID_ARG;
            }
            continue;
        }
        return BSP_ERR_INVALID_ARG;
    }

    for (uint8_t i = 0u; i < cfg.pair_count; ++i) {
        const MotorZeroPairConfig &p = cfg.pairs[i];
        if (p.left_idx >= cfg.motor_count || p.right_idx >= cfg.motor_count ||
            p.left_idx == p.right_idx || !std::isfinite(p.mirror_sum_rad)) {
            return BSP_ERR_INVALID_ARG;
        }
    }

    for (uint8_t i = 0u; i < kMotorZeroMaxMotors; ++i) {
        motors_[i] = MotorZeroEntryConfig{};
        work_[i] = SlotWork{};
    }
    for (uint8_t i = 0u; i < kMotorZeroMaxPairs; ++i) {
        pairs_[i] = MotorZeroPairConfig{};
        pair_max_diff_deg_[i] = 0.0f;
    }

    for (uint8_t i = 0u; i < cfg.motor_count; ++i) {
        motors_[i] = cfg.motors[i];
    }
    for (uint8_t i = 0u; i < cfg.pair_count; ++i) {
        pairs_[i] = cfg.pairs[i];
    }

    motor_count_ = cfg.motor_count;
    pair_count_ = cfg.pair_count;
    store_ = cfg.store;
    panel_ = panel;

    settle_ms_ = (cfg.settle_ms > 0u) ? cfg.settle_ms : kDefaultSettleMs;
    dm_poll_period_ms_ = (cfg.dm_poll_period_ms > 0u) ? cfg.dm_poll_period_ms : kDefaultDmPollMs;
    hw_disable_wait_ms_ =
        (cfg.hw_disable_wait_ms > 0u) ? cfg.hw_disable_wait_ms : kDefaultHwDisableMs;
    hw_save_wait_ms_ = (cfg.hw_save_wait_ms > 0u) ? cfg.hw_save_wait_ms : kDefaultHwSaveMs;
    hw_verify_timeout_ms_ =
        (cfg.hw_verify_timeout_ms > 0u) ? cfg.hw_verify_timeout_ms : kDefaultHwVerifyMs;
    max_vel_rad_s_ = (std::isfinite(cfg.max_vel_rad_s) && cfg.max_vel_rad_s > 0.0f)
                         ? cfg.max_vel_rad_s
                         : kDefaultMaxVelRadS;
    max_jitter_rad_ = (std::isfinite(cfg.max_jitter_rad) && cfg.max_jitter_rad > 0.0f)
                          ? cfg.max_jitter_rad
                          : kDefaultMaxJitterRad;
    hw_verify_tol_rad_ = (std::isfinite(cfg.hw_verify_tol_rad) && cfg.hw_verify_tol_rad > 0.0f)
                             ? cfg.hw_verify_tol_rad
                             : kDefaultHwVerifyTolRad;

    phase_ = MotorZeroPhase::Idle;
    active_cmd_ = MotorZeroCmd::None;
    active_mask_ = 0u;
    calibrated_mask_ = 0u;
    phase_start_ms_ = 0u;
    last_dm_poll_ms_ = 0u;
    has_dm_polled_ = false;

    ClearPanel(panel_);
    panel_->motor_count = motor_count_;
    panel_->pair_count = pair_count_;
    initialized_ = true;
    return BSP_OK;
}

bsp_status_t MotorZero::LoadStore() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (store_ == nullptr) {
        return BSP_ERR_UNSUPPORTED;
    }

    MotorZeroStoreBlob blob{};
    const bsp_status_t st = store_->Load(blob);
    if (st != BSP_OK) {
        return st;
    }
    if (blob.motor_count != motor_count_) {
        return BSP_ERR_INVALID_ARG;
    }

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if ((blob.valid_mask & (1u << i)) == 0u) {
            continue;
        }
        if (motors_[i].type == MotorZeroDevType::Dm) {
            if (motors_[i].dm->SetZeroOffset(blob.dm_zero_offset_rad[i]) == BSP_OK) {
                calibrated_mask_ |= (1u << i);
            }
            continue;
        }
        if (motors_[i].dji->SetZeroEcd(blob.dji_zero_ecd[i]) == BSP_OK) {
            calibrated_mask_ |= (1u << i);
        }
    }

    panel_->store_loaded = 1u;
    return BSP_OK;
}

bsp_status_t MotorZero::SaveStore() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (store_ == nullptr) {
        return BSP_ERR_UNSUPPORTED;
    }

    MotorZeroStoreBlob blob{};
    blob.motor_count = motor_count_;
    blob.valid_mask = (1u << motor_count_) - 1u;

    for (uint8_t i = 0u; i < motor_count_; ++i) {
        if (motors_[i].type == MotorZeroDevType::Dm) {
            blob.dm_zero_offset_rad[i] = motors_[i].dm->Config().zero_offset_rad;
            continue;
        }
        blob.dji_zero_ecd[i] = motors_[i].dji->Config().zero_ecd;
    }

    const bsp_status_t st = store_->Save(blob);
    if (st == BSP_OK) {
        panel_->store_loaded = 1u;
    }
    return st;
}

bool MotorZero::IsArmed() const noexcept {
    if (!initialized_ || panel_ == nullptr) {
        return false;
    }
    return panel_->arm_magic == kMotorZeroArmMagic;
}

void MotorZero::Poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    const bool armed = (panel_->arm_magic == kMotorZeroArmMagic);
    if (!armed) {
        has_dm_polled_ = false;
        if (phase_ != MotorZeroPhase::Idle) {
            Finish(MotorZeroResult::NotArmed, kFailNone);
        }
    }

    Snapshot snaps[kMotorZeroMaxMotors]{};
    CaptureSnapshots(snaps);

    HandleCmd(armed, now_ms);

    bool need_resnapshot = false;
    if (armed) {
        switch (phase_) {
        case MotorZeroPhase::Idle:
            PollDmKeepalive((1u << motor_count_) - 1u, now_ms);
            break;

        case MotorZeroPhase::Settle:
            PollDmKeepalive((1u << motor_count_) - 1u, now_ms);
            need_resnapshot = StepSettle(snaps, now_ms);
            break;

        case MotorZeroPhase::HwDisable:
            StepHwDisable(now_ms);
            break;

        case MotorZeroPhase::HwSave:
            StepHwSave(snaps, now_ms);
            break;

        case MotorZeroPhase::HwVerify:
            need_resnapshot = StepHwVerify(snaps, now_ms);
            break;

        default:
            Finish(MotorZeroResult::Idle, kFailNone);
            break;
        }
    }

    if (need_resnapshot) {
        CaptureSnapshots(snaps);
    }

    SyncPanel(snaps, armed);
}

} // namespace jf
