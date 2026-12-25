/**
 * @file gimbal.cpp
 * @brief 单 Yaw 与大小 Yaw 云台级联闭环、惯性系限位映射、解耦前馈与降级保护实现。
 */

#include "gimbal.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

float Gimbal::PidStepFF(Pid &pid, float ref, float meas, float ff, float dt_s) noexcept {
    const float err =
        (pid.Config().error_period > 0.0f) ? AngleDiffRad(ref, meas) : (ref - meas);
    PidInput in{};
    in.measure = meas;
    in.ref = ref;
    in.dt_s = dt_s;
    in.feedforward = ff;
    in.schedule = std::fabs(err);
    return pid.Step(in);
}

bool Gimbal::Init(const GimbalConfig &cfg) noexcept {
    if (cfg.yaw_type != GimbalYawType::Single && cfg.yaw_type != GimbalYawType::Dual) {
        return false;
    }

    IMotor *saved_yaw = yaw_motor_;
    IMotor *saved_pitch = pitch_motor_;
    IMotor *saved_big = big_yaw_motor_;
    MotorCmd::Mode saved_mode = out_mode_;

    *this = Gimbal{};
    cfg_ = cfg;
    yaw_motor_ = saved_yaw;
    pitch_motor_ = saved_pitch;
    big_yaw_motor_ = saved_big;
    out_mode_ = saved_mode;

    /* Yaw 外环强制启用 2*pi 周期误差环绕（调用方未填时自动补齐）。 */
    PidConfig yaw_ang_cfg = cfg.yaw_angle_pid;
    if (yaw_ang_cfg.error_period <= 0.0f) {
        yaw_ang_cfg.error_period = kTwoPi;
    }

    if (!yaw_angle_pid_.Init(yaw_ang_cfg) || !yaw_vel_pid_.Init(cfg.yaw_vel_pid) ||
        !pitch_angle_pid_.Init(cfg.pitch_angle_pid) || !pitch_vel_pid_.Init(cfg.pitch_vel_pid)) {
        return false;
    }

    if (cfg.yaw_type == GimbalYawType::Dual) {
        PidConfig big_ang_cfg = cfg.big_yaw_angle_pid;
        if (big_ang_cfg.error_period <= 0.0f) {
            big_ang_cfg.error_period = kTwoPi;
        }
        if (!big_yaw_angle_pid_.Init(big_ang_cfg)) {
            return false;
        }

        const bool has_big_vel =
            (cfg.big_yaw_vel_pid.kp != 0.0f) || (cfg.big_yaw_vel_pid.ki != 0.0f) ||
            (cfg.big_yaw_vel_pid.kd != 0.0f) ||
            (cfg.big_yaw_vel_pid.gain.source != PidGainSource::kFixed);
        if (has_big_vel) {
            if (!big_yaw_vel_pid_.Init(cfg.big_yaw_vel_pid)) {
                return false;
            }
            has_big_yaw_vel_pid_ = true;
        }
    }

    last_active_mode_ = GimbalMode::Relax;
    last_big_yaw_mode_ = GimbalBigYawMode::FollowSmall;
    initialized_ = true;
    return true;
}

void Gimbal::Reset(float yaw_rad, float pitch_rad) noexcept {
    if (!initialized_) {
        return;
    }

    yaw_ref_rad_ = WrapRad(yaw_rad);
    pitch_ref_rad_ = std::isfinite(pitch_rad) ? pitch_rad : 0.0f;
    yaw_angle_pid_.Reset(yaw_ref_rad_);
    yaw_vel_pid_.Reset(0.0f);
    pitch_angle_pid_.Reset(pitch_ref_rad_);
    pitch_vel_pid_.Reset(0.0f);

    if (cfg_.yaw_type == GimbalYawType::Dual) {
        big_yaw_ref_rad_ = yaw_ref_rad_;
        big_yaw_angle_pid_.Reset(big_yaw_ref_rad_);
        if (has_big_yaw_vel_pid_) {
            big_yaw_vel_pid_.Reset(0.0f);
        }
    }

    last_active_mode_ = GimbalMode::Relax;
    last_big_yaw_mode_ = GimbalBigYawMode::FollowSmall;
}

bool Gimbal::StepDualYaw(const GimbalInput &in, GimbalMode active, bool use_imu, bool prev_use_imu,
                         float small_yaw_rel, float big_yaw_enc, float big_yaw_world,
                         float yaw_meas, float yaw_vel_meas, float dt_s,
                         GimbalOutput &out) noexcept {
    const GimbalBigYawMode big_mode = in.big_yaw_mode;
    const bool enc_follow = (!use_imu && big_mode == GimbalBigYawMode::FollowSmall);
    const bool prev_enc_follow =
        (!prev_use_imu && last_big_yaw_mode_ == GimbalBigYawMode::FollowSmall);
    const bool big_uses_world = (use_imu && big_mode != GimbalBigYawMode::LockChassis);
    const float big_meas = big_uses_world ? big_yaw_world : big_yaw_enc;

    const bool frame_changed = (last_active_mode_ == GimbalMode::Relax || prev_use_imu != use_imu);
    const bool big_mode_changed = (last_big_yaw_mode_ != big_mode);

    /* 控制坐标系或大 Yaw 模式切换时对齐目标并清历史，防止阶跃甩头。 */
    if (frame_changed || enc_follow != prev_enc_follow) {
        yaw_ref_rad_ = yaw_meas;
        yaw_angle_pid_.Reset(yaw_meas);
        yaw_vel_pid_.Reset(yaw_vel_meas);
    }
    if (frame_changed || big_mode_changed) {
        big_yaw_ref_rad_ = big_meas;
        big_yaw_angle_pid_.Reset(big_meas);
        if (has_big_yaw_vel_pid_) {
            big_yaw_vel_pid_.Reset(in.big_yaw_enc_vel_rad_s);
        }
    }
    last_active_mode_ = active;
    last_big_yaw_mode_ = big_mode;

    const bool has_small_limit = (cfg_.small_yaw_max_rad > cfg_.small_yaw_min_rad);
    const bool use_delta = (in.use_delta_target && active != GimbalMode::AutoAim);
    const float follow_center =
        has_small_limit ? Clamp(cfg_.big_yaw_follow_offset_rad, cfg_.small_yaw_min_rad,
                                cfg_.small_yaw_max_rad)
                        : WrapRad(cfg_.big_yaw_follow_offset_rad);
    const float yaw_v_ff = std::isfinite(in.yaw_vel_ff_rad_s) ? in.yaw_vel_ff_rad_s : 0.0f;
    const float yaw_a_ff = std::isfinite(in.yaw_acc_ff_rad_s2) ? in.yaw_acc_ff_rad_s2 : 0.0f;
    const float big_v_ff =
        std::isfinite(in.big_yaw_vel_ff_rad_s) ? in.big_yaw_vel_ff_rad_s : 0.0f;
    const float big_a_ff =
        std::isfinite(in.big_yaw_acc_ff_rad_s2) ? in.big_yaw_acc_ff_rad_s2 : 0.0f;
    const float chassis_wz = std::isfinite(in.chassis_wz_rad_s) ? in.chassis_wz_rad_s : 0.0f;
    const float big_torque_meas =
        std::isfinite(in.big_yaw_torque_meas) ? in.big_yaw_torque_meas : 0.0f;

    float small_yaw_eff_ref = follow_center;
    float small_yaw_v_ff_eff = 0.0f;
    bool small_yaw_limited = false;

    if (enc_follow) {
        /* Encoder 降级跟随模式：小 Yaw 回中，大 Yaw 接管 360° 偏航跟踪。 */
        yaw_ref_rad_ = follow_center;
    }
    if (!enc_follow) {
        yaw_ref_rad_ = use_delta ? WrapRad(yaw_ref_rad_ + in.yaw_target_rad)
                                 : WrapRad(in.yaw_target_rad);
        small_yaw_eff_ref = yaw_ref_rad_;
        small_yaw_v_ff_eff = yaw_v_ff;

        /* 将小 Yaw 相对大 Yaw 的机械限位映射到当前控制系，防止越界与外环积分饱和。 */
        if (has_small_limit) {
            const float win_origin = use_imu ? big_yaw_world : 0.0f;
            const float delta_des = AngleDiffRad(yaw_ref_rad_, win_origin);
            const float delta_clamped =
                Clamp(delta_des, cfg_.small_yaw_min_rad, cfg_.small_yaw_max_rad);
            small_yaw_limited = (delta_clamped != delta_des);
            small_yaw_eff_ref = WrapRad(win_origin + delta_clamped);

            const bool push_outward = (delta_des > cfg_.small_yaw_max_rad && yaw_v_ff > 0.0f) ||
                                      (delta_des < cfg_.small_yaw_min_rad && yaw_v_ff < 0.0f);
            if (small_yaw_limited && push_outward) {
                small_yaw_v_ff_eff = 0.0f;
            }

            /* 非跟随模式下增量目标随限位回夹，避免反向拨杆出现死行程。 */
            if (use_delta && big_mode != GimbalBigYawMode::FollowSmall) {
                yaw_ref_rad_ = small_yaw_eff_ref;
            }
        }
    }

    const float small_yaw_angle_vel_ref =
        PidStepFF(yaw_angle_pid_, small_yaw_eff_ref, yaw_meas, small_yaw_v_ff_eff, dt_s);

    float big_yaw_eff_ref = big_yaw_ref_rad_;
    float big_yaw_outer_ff = 0.0f;

    if (enc_follow) {
        big_yaw_ref_rad_ = use_delta ? WrapRad(big_yaw_ref_rad_ + in.yaw_target_rad)
                                     : WrapRad(in.yaw_target_rad);
        big_yaw_eff_ref = big_yaw_ref_rad_;
        big_yaw_outer_ff = yaw_v_ff;
    }
    if (!enc_follow && big_mode == GimbalBigYawMode::FollowSmall) {
        /* ref - big_yaw_world == wrap(small_yaw_rel - follow_offset)，兼顾归中误差与大 Yaw 阻尼。 */
        big_yaw_eff_ref = WrapRad(yaw_meas - cfg_.big_yaw_follow_offset_rad);
        big_yaw_ref_rad_ = big_yaw_eff_ref;
        const float small_to_big_src = small_yaw_angle_vel_ref + (yaw_v_ff - small_yaw_v_ff_eff);
        big_yaw_outer_ff = cfg_.small_to_big_vel_ff_gain * small_to_big_src;
    }
    if (!enc_follow && big_mode == GimbalBigYawMode::Independent) {
        const bool big_delta = (in.big_yaw_use_delta && active != GimbalMode::AutoAim);
        big_yaw_ref_rad_ = big_delta ? WrapRad(big_yaw_ref_rad_ + in.big_yaw_target_rad)
                                     : WrapRad(in.big_yaw_target_rad);
        big_yaw_eff_ref = big_yaw_ref_rad_;
        big_yaw_outer_ff = big_v_ff;
    }
    if (!enc_follow && big_mode == GimbalBigYawMode::LockChassis) {
        big_yaw_ref_rad_ = WrapRad(in.big_yaw_target_rad);
        big_yaw_eff_ref = big_yaw_ref_rad_;
        big_yaw_outer_ff = 0.0f;
    }

    const float big_yaw_outer_vel =
        PidStepFF(big_yaw_angle_pid_, big_yaw_eff_ref, big_meas, big_yaw_outer_ff, dt_s);

    /* 世界系闭环下减去底盘自旋 wz，使大 Yaw 相对惯性空间稳向。 */
    const float wz_comp = big_uses_world ? (cfg_.big_yaw_chassis_wz_ff_gain * chassis_wz) : 0.0f;
    float big_yaw_motor_vel_ref = big_yaw_outer_vel - wz_comp;
    if (cfg_.big_yaw_max_vel_rad_s > 0.0f) {
        big_yaw_motor_vel_ref = AbsClamp(big_yaw_motor_vel_ref, cfg_.big_yaw_max_vel_rad_s);
    }

    /* 还原大 Yaw 限幅后的实际世界角速度，供大->小惯性解耦前馈使用。 */
    const float big_yaw_world_vel_eff =
        !use_imu ? 0.0f
                 : (big_uses_world ? (big_yaw_motor_vel_ref + wz_comp)
                                   : (big_yaw_motor_vel_ref + chassis_wz));

    const float big_yaw_ff = cfg_.big_yaw_inertia_kg_m2 * big_a_ff +
                             cfg_.big_yaw_damping_nm_s * big_yaw_motor_vel_ref;
    float big_yaw_out = has_big_yaw_vel_pid_
                            ? PidStepFF(big_yaw_vel_pid_, big_yaw_motor_vel_ref,
                                        in.big_yaw_enc_vel_rad_s, big_yaw_ff, dt_s)
                            : big_yaw_ff;
    if (cfg_.big_yaw_max_out > 0.0f) {
        big_yaw_out = AbsClamp(big_yaw_out, cfg_.big_yaw_max_out);
    }

    const float small_yaw_vel_ref =
        small_yaw_angle_vel_ref + cfg_.big_to_small_vel_ff_gain * big_yaw_world_vel_eff;
    const float small_yaw_ff = cfg_.yaw_inertia_kg_m2 * yaw_a_ff +
                               cfg_.yaw_damping_nm_s * small_yaw_vel_ref +
                               cfg_.big_to_small_torque_ff_gain * big_torque_meas;
    float small_yaw_out =
        PidStepFF(yaw_vel_pid_, small_yaw_vel_ref, yaw_vel_meas, small_yaw_ff, dt_s);
    if (cfg_.yaw_max_out > 0.0f) {
        small_yaw_out = AbsClamp(small_yaw_out, cfg_.yaw_max_out);
    }

    /* 硬限位兜底：触达边界时切断继续向外推的力矩，允许反向回拉脱困。 */
    if (has_small_limit &&
        ((small_yaw_rel >= cfg_.small_yaw_max_rad && small_yaw_out > 0.0f) ||
         (small_yaw_rel <= cfg_.small_yaw_min_rad && small_yaw_out < 0.0f))) {
        small_yaw_out = 0.0f;
        small_yaw_limited = true;
    }

    out.yaw_ref_rad = small_yaw_eff_ref;
    out.yaw_vel_ref_rad_s = small_yaw_vel_ref;
    out.yaw_out = small_yaw_out;
    out.big_yaw_ref_rad = big_yaw_eff_ref;
    out.big_yaw_vel_ref_rad_s = big_yaw_motor_vel_ref;
    out.big_yaw_out = big_yaw_out;
    out.small_yaw_limited = small_yaw_limited;
    return true;
}

bool Gimbal::Step(const GimbalInput &in, float dt_s, GimbalOutput &out) noexcept {
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    const bool is_dual = (cfg_.yaw_type == GimbalYawType::Dual);
    if (is_dual && in.big_yaw_mode != GimbalBigYawMode::FollowSmall &&
        in.big_yaw_mode != GimbalBigYawMode::Independent &&
        in.big_yaw_mode != GimbalBigYawMode::LockChassis) {
        return false;
    }

    out = GimbalOutput{};

    const bool req_imu = (in.mode == GimbalMode::Imu || in.mode == GimbalMode::AutoAim);
    const bool imu_fallback = req_imu && !in.imu_valid;
    const GimbalMode active = imu_fallback ? GimbalMode::Encoder : in.mode;
    const bool use_imu = (active == GimbalMode::Imu || active == GimbalMode::AutoAim);

    const float small_yaw_rel = is_dual ? AngleDiffRad(in.yaw_enc_rad, cfg_.small_yaw_zero_rad)
                                        : WrapRad(in.yaw_enc_rad);
    const float big_yaw_enc = WrapRad(in.big_yaw_enc_rad);
    const float yaw_imu = WrapRad(in.yaw_imu_rad);
    const float big_yaw_world = use_imu ? AngleDiffRad(yaw_imu, small_yaw_rel) : big_yaw_enc;

    const float yaw_meas = use_imu ? yaw_imu : small_yaw_rel;
    const float pitch_meas = use_imu ? in.pitch_imu_rad : in.pitch_enc_rad;
    const float yaw_vel_meas = use_imu ? in.yaw_gyro_rad_s : in.yaw_enc_vel_rad_s;
    const float pitch_vel_meas = use_imu ? in.pitch_gyro_rad_s : in.pitch_enc_vel_rad_s;

    /* 机体系 Pitch 机械限位按实时 (pitch_imu - pitch_enc) 映射到惯性系，坡道不撞限位且不丢行程。 */
    const bool has_pitch_limit = (cfg_.pitch_max_rad > cfg_.pitch_min_rad);
    const float pitch_offset = use_imu ? (in.pitch_imu_rad - in.pitch_enc_rad) : 0.0f;
    const float pitch_lo = cfg_.pitch_min_rad + pitch_offset;
    const float pitch_hi = cfg_.pitch_max_rad + pitch_offset;

    out.active_mode = active;
    out.imu_fallback = imu_fallback;
    out.pitch_min_active_rad = pitch_lo;
    out.pitch_max_active_rad = pitch_hi;
    if (is_dual) {
        out.small_yaw_rel_rad = small_yaw_rel;
        out.big_yaw_world_rad = big_yaw_world;
    }

    if (active == GimbalMode::Relax) {
        Reset(yaw_meas, pitch_meas);
        if (is_dual) {
            big_yaw_ref_rad_ = big_yaw_world;
            big_yaw_angle_pid_.Reset(big_yaw_world);
            out.big_yaw_ref_rad = big_yaw_ref_rad_;
        }
        out.yaw_ref_rad = yaw_ref_rad_;
        out.pitch_ref_rad = pitch_ref_rad_;
        return true;
    }

    const bool prev_use_imu =
        (last_active_mode_ == GimbalMode::Imu || last_active_mode_ == GimbalMode::AutoAim);

    /* Pitch 闭环在单/双 Yaw 构型下完全一致。 */
    if (last_active_mode_ == GimbalMode::Relax || prev_use_imu != use_imu) {
        pitch_ref_rad_ = pitch_meas;
        pitch_angle_pid_.Reset(pitch_meas);
        pitch_vel_pid_.Reset(pitch_vel_meas);
    }

    const bool use_delta = (in.use_delta_target && active != GimbalMode::AutoAim);
    pitch_ref_rad_ = use_delta ? (pitch_ref_rad_ + in.pitch_target_rad) : in.pitch_target_rad;
    if (has_pitch_limit) {
        pitch_ref_rad_ = Clamp(pitch_ref_rad_, pitch_lo, pitch_hi);
    }

    const float pitch_v_ff = std::isfinite(in.pitch_vel_ff_rad_s) ? in.pitch_vel_ff_rad_s : 0.0f;
    const float pitch_a_ff = std::isfinite(in.pitch_acc_ff_rad_s2) ? in.pitch_acc_ff_rad_s2 : 0.0f;
    const float pitch_vel_ref =
        PidStepFF(pitch_angle_pid_, pitch_ref_rad_, pitch_meas, pitch_v_ff, dt_s);
    const float pitch_grav_ff =
        cfg_.pitch_gravity_nm * std::cos(pitch_meas + cfg_.pitch_gravity_offset_rad);
    const float pitch_ff = pitch_grav_ff + cfg_.pitch_inertia_kg_m2 * pitch_a_ff +
                           cfg_.pitch_damping_nm_s * pitch_vel_ref;
    float pitch_out = PidStepFF(pitch_vel_pid_, pitch_vel_ref, pitch_vel_meas, pitch_ff, dt_s);
    if (cfg_.pitch_max_out > 0.0f) {
        pitch_out = AbsClamp(pitch_out, cfg_.pitch_max_out);
    }

    out.pitch_ref_rad = pitch_ref_rad_;
    out.pitch_vel_ref_rad_s = pitch_vel_ref;
    out.pitch_out = pitch_out;

    if (is_dual) {
        return StepDualYaw(in, active, use_imu, prev_use_imu, small_yaw_rel, big_yaw_enc,
                           big_yaw_world, yaw_meas, yaw_vel_meas, dt_s, out);
    }

    if (last_active_mode_ == GimbalMode::Relax || prev_use_imu != use_imu) {
        yaw_ref_rad_ = yaw_meas;
        yaw_angle_pid_.Reset(yaw_meas);
        yaw_vel_pid_.Reset(yaw_vel_meas);
    }
    last_active_mode_ = active;

    yaw_ref_rad_ = use_delta ? WrapRad(yaw_ref_rad_ + in.yaw_target_rad)
                             : WrapRad(in.yaw_target_rad);

    const float yaw_v_ff = std::isfinite(in.yaw_vel_ff_rad_s) ? in.yaw_vel_ff_rad_s : 0.0f;
    const float yaw_a_ff = std::isfinite(in.yaw_acc_ff_rad_s2) ? in.yaw_acc_ff_rad_s2 : 0.0f;
    const float yaw_vel_ref =
        PidStepFF(yaw_angle_pid_, yaw_ref_rad_, yaw_meas, yaw_v_ff, dt_s);
    const float yaw_ff =
        cfg_.yaw_inertia_kg_m2 * yaw_a_ff + cfg_.yaw_damping_nm_s * yaw_vel_ref;
    float yaw_out = PidStepFF(yaw_vel_pid_, yaw_vel_ref, yaw_vel_meas, yaw_ff, dt_s);
    if (cfg_.yaw_max_out > 0.0f) {
        yaw_out = AbsClamp(yaw_out, cfg_.yaw_max_out);
    }

    out.yaw_ref_rad = yaw_ref_rad_;
    out.yaw_vel_ref_rad_s = yaw_vel_ref;
    out.yaw_out = yaw_out;
    return true;
}

bool Gimbal::StepAndApply(const GimbalInput &in, float dt_s, GimbalOutput &out) noexcept {
    if (!Step(in, dt_s, out)) {
        return false;
    }
    if (out.active_mode == GimbalMode::Relax) {
        if (yaw_motor_ != nullptr) {
            (void)yaw_motor_->Relax();
        }
        if (pitch_motor_ != nullptr) {
            (void)pitch_motor_->Relax();
        }
        if (big_yaw_motor_ != nullptr) {
            (void)big_yaw_motor_->Relax();
        }
        return true;
    }

    const auto make_cmd = [this](float v) noexcept -> MotorCmd {
        return (out_mode_ == MotorCmd::Mode::CURRENT) ? MotorCmd::Current(v) : MotorCmd::Torque(v);
    };

    if (yaw_motor_ != nullptr) {
        (void)yaw_motor_->Control(make_cmd(out.yaw_out));
    }
    if (pitch_motor_ != nullptr) {
        (void)pitch_motor_->Control(make_cmd(out.pitch_out));
    }
    if (big_yaw_motor_ != nullptr && cfg_.yaw_type == GimbalYawType::Dual) {
        (void)big_yaw_motor_->Control(make_cmd(out.big_yaw_out));
    }
    return true;
}

} // namespace jf
