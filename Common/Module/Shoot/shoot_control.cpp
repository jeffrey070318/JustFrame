/**
 * @file shoot_control.cpp
 * @brief 发射机构控制、掉速检弹、弹速闭环微调、低余热降频与点射状态机实现。
 */

#include "shoot_control.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <limits>

namespace jf {

bool ShootController::Init(const ShootCtrlConfig &cfg) noexcept {
    if (cfg.fric_target_rad_s <= 0.0f) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.heat_per_bullet <= 0.0f) {
        cfg_.heat_per_bullet = 10.0f;
    }
    if (cfg_.unjam_duration_ms == 0u) {
        cfg_.unjam_duration_ms = 120u;
    }
    if (cfg_.jam_detect_ms == 0u) {
        cfg_.jam_detect_ms = 150u;
    }
    if (cfg_.max_unjam_retries == 0u) {
        cfg_.max_unjam_retries = 3u;
    }
    if (cfg_.fric_drop_cooldown_ms == 0u) {
        cfg_.fric_drop_cooldown_ms = 40u;
    }
    if (cfg_.heat_throttle_min_ratio <= 0.0f || cfg_.heat_throttle_min_ratio > 1.0f) {
        cfg_.heat_throttle_min_ratio = 0.25f;
    }

    state_ = ShootState::Idle;
    fric_ref_rad_s_ = 0.0f;
    fric_trim_rad_s_ = 0.0f;
    local_heat_ = 0.0f;
    jam_timer_ms_ = 0u;
    unjam_timer_ms_ = 0u;
    fric_drop_cool_ms_ = 0u;
    unjam_retries_ = 0u;
    burst_remaining_ = 0u;
    total_fired_count_ = 0u;
    initialized_ = true;
    return true;
}

void ShootController::ClearFault() noexcept {
    if (!initialized_) {
        return;
    }
    state_ = ShootState::Idle;
    jam_timer_ms_ = 0u;
    unjam_timer_ms_ = 0u;
    unjam_retries_ = 0u;
    burst_remaining_ = 0u;
}

void ShootController::RequestBurst(uint16_t count) noexcept {
    if (!initialized_ || count == 0u) {
        return;
    }
    const uint32_t sum = static_cast<uint32_t>(burst_remaining_) + static_cast<uint32_t>(count);
    burst_remaining_ = (sum > std::numeric_limits<uint16_t>::max())
                           ? std::numeric_limits<uint16_t>::max()
                           : static_cast<uint16_t>(sum);
}

void ShootController::CancelBurst() noexcept {
    if (!initialized_) {
        return;
    }
    burst_remaining_ = 0u;
}

bool ShootController::Step(const ShootCtrlInput &in, float dt_s, ShootCtrlOutput &out) noexcept {
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    const uint32_t dt_ms = static_cast<uint32_t>(dt_s * 1000.0f + 0.5f);

    /* 基于裁判 0x0207 实测弹速闭环微调摩擦轮目标转速，限制微调幅值防跑飞。 */
    if (in.bullet_speed_valid && std::isfinite(in.bullet_speed_m_s) &&
        in.bullet_speed_m_s > 0.0f && cfg_.bullet_speed_target_m_s > 0.0f &&
        cfg_.bullet_speed_kp > 0.0f && cfg_.fric_trim_max_rad_s > 0.0f) {
        const float err_v = cfg_.bullet_speed_target_m_s - in.bullet_speed_m_s;
        fric_trim_rad_s_ = AbsClamp(fric_trim_rad_s_ + cfg_.bullet_speed_kp * err_v,
                                    cfg_.fric_trim_max_rad_s);
    }

    const float fric_target_eff = std::fmax(0.0f, cfg_.fric_target_rad_s + fric_trim_rad_s_);

    /* 摩擦轮掉速发弹检测（仅在发弹态且过消抖冷却期后触发）。 */
    fric_drop_cool_ms_ = (fric_drop_cool_ms_ > dt_ms) ? (fric_drop_cool_ms_ - dt_ms) : 0u;

    bool fric_drop_shot = false;
    if (state_ == ShootState::Firing && cfg_.fric_drop_detect_rad_s > 0.0f &&
        fric_drop_cool_ms_ == 0u &&
        (fric_target_eff - in.fric_meas_rad_s) >= cfg_.fric_drop_detect_rad_s) {
        fric_drop_shot = true;
        fric_drop_cool_ms_ = cfg_.fric_drop_cooldown_ms;
    }

    const bool shot_detected = in.bullet_fired_event || fric_drop_shot;
    if (shot_detected) {
        total_fired_count_++;
        if (burst_remaining_ > 0u) {
            burst_remaining_--;
        }
    }

    /* 本地热量冷却与发弹累加，并向上与裁判热量取保守最大值防超热扣血。 */
    local_heat_ = std::fmax(0.0f, local_heat_ - std::fmax(0.0f, in.cooling_rate_per_s) * dt_s);
    if (shot_detected) {
        local_heat_ += cfg_.heat_per_bullet;
    }
    if (in.referee_heat_valid) {
        local_heat_ = std::fmax(local_heat_, in.referee_heat);
    }

    const float remain_heat = in.heat_limit - local_heat_ - cfg_.heat_margin;
    const bool heat_ok = (in.heat_limit <= 0.0f) || (remain_heat >= cfg_.heat_per_bullet);

    /* 低余热连续降频：剩余热量低于 heat_throttle_start 时平滑衰减拨弹转速。 */
    float feed_scale = 1.0f;
    if (in.heat_limit > 0.0f && cfg_.heat_throttle_start > cfg_.heat_per_bullet &&
        remain_heat < cfg_.heat_throttle_start) {
        const float span = cfg_.heat_throttle_start - cfg_.heat_per_bullet;
        const float t = Clamp((remain_heat - cfg_.heat_per_bullet) / span, 0.0f, 1.0f);
        feed_scale = Lerp(cfg_.heat_throttle_min_ratio, 1.0f, t);
    }

    /* 摩擦轮斜坡转速规划。 */
    const float fric_goal =
        (in.fric_enable && state_ != ShootState::Fault) ? fric_target_eff : 0.0f;
    if (cfg_.fric_ramp_rad_s2 > 0.0f) {
        const float step = cfg_.fric_ramp_rad_s2 * dt_s;
        fric_ref_rad_s_ += AbsClamp(fric_goal - fric_ref_rad_s_, step);
    } else {
        fric_ref_rad_s_ = fric_goal;
    }

    const bool fric_ready =
        in.fric_enable && (std::fabs(in.fric_meas_rad_s - fric_target_eff) <= cfg_.fric_ready_tol_rad_s);
    const bool want_fire = in.fire_req || (burst_remaining_ > 0u);

    float feeder_ref = 0.0f;

    if (state_ == ShootState::Fault) {
        feeder_ref = 0.0f;
    } else if (!in.fric_enable) {
        state_ = ShootState::Idle;
        jam_timer_ms_ = 0u;
        unjam_timer_ms_ = 0u;
        unjam_retries_ = 0u;
        burst_remaining_ = 0u;
        feeder_ref = 0.0f;
    } else if (state_ == ShootState::Unjam) {
        feeder_ref = cfg_.unjam_vel_rad_s;
        unjam_timer_ms_ += dt_ms;
        if (unjam_timer_ms_ >= cfg_.unjam_duration_ms) {
            unjam_timer_ms_ = 0u;
            jam_timer_ms_ = 0u;
            state_ = fric_ready ? ShootState::Ready : ShootState::Spinup;
        }
    } else if (!fric_ready) {
        state_ = ShootState::Spinup;
        jam_timer_ms_ = 0u;
        feeder_ref = 0.0f;
    } else if (want_fire && heat_ok) {
        state_ = ShootState::Firing;
        feeder_ref = cfg_.feed_vel_rad_s * feed_scale;

        /* 堵转判定：电流超阈值且拨弹转速低迷。 */
        const bool jammed = (std::fabs(in.feeder_current) >= cfg_.jam_current_th) &&
                            (std::fabs(in.feeder_vel_rad_s) <= cfg_.jam_vel_th_rad_s);
        if (jammed) {
            jam_timer_ms_ += dt_ms;
            if (jam_timer_ms_ >= cfg_.jam_detect_ms) {
                jam_timer_ms_ = 0u;
                unjam_retries_ += 1u;
                if (unjam_retries_ > cfg_.max_unjam_retries) {
                    state_ = ShootState::Fault;
                    burst_remaining_ = 0u;
                    feeder_ref = 0.0f;
                } else {
                    state_ = ShootState::Unjam;
                    unjam_timer_ms_ = 0u;
                    feeder_ref = cfg_.unjam_vel_rad_s;
                }
            }
        } else {
            jam_timer_ms_ = 0u;
            unjam_retries_ = 0u;
        }
    } else {
        state_ = ShootState::Ready;
        jam_timer_ms_ = 0u;
        feeder_ref = 0.0f;
    }

    out.state = state_;
    out.fric_ref_rad_s = fric_ref_rad_s_;
    out.feeder_ref_rad_s = feeder_ref;
    out.local_heat = local_heat_;
    out.fric_trim_rad_s = fric_trim_rad_s_;
    out.heat_allow_fire = heat_ok;
    out.shot_detected = shot_detected;
    out.unjam_count = unjam_retries_;
    out.burst_remaining = burst_remaining_;
    out.total_fired_count = total_fired_count_;
    return true;
}

} // namespace jf
