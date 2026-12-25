/**
 * @file shoot_controller.hpp
 * @brief 发射机构控制器：双摩擦轮滞回就绪、槽位网格单发/连发、堵转闭环退半槽与 M2006/DM4310 拨盘适配。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "gimbal_params.hpp"
#include "math_utils.hpp"
#include "pid.hpp"
#include "robot_topics.hpp"

namespace bi {

class ShootController {
public:
    void Init() noexcept {
        jf::DjiMotorConfig fcfg{};
        fcfg.bus = GimbalBoardMap::kUpperBus;
        fcfg.type = jf::DjiMotorType::M3508;
        fcfg.gear_ratio = 1.0f;
        fcfg.daemon_timeout_ms = 120u;
        fcfg.daemon_group = 2u;

        fcfg.motor_id = GimbalBoardMap::kFricLeftId;
        fcfg.reverse = true;
        (void)fric_left_.Init(fcfg);

        fcfg.motor_id = GimbalBoardMap::kFricRightId;
        fcfg.reverse = false;
        (void)fric_right_.Init(fcfg);

#if BI_SHOOT_LOADER_M2006
        jf::DjiMotorConfig lcfg{};
        lcfg.bus = GimbalBoardMap::kUpperBus;
        lcfg.motor_id = GimbalBoardMap::kLoaderId;
        lcfg.type = jf::DjiMotorType::M2006;
        lcfg.gear_ratio = 36.0f;
        lcfg.daemon_timeout_ms = 120u;
        lcfg.daemon_group = 2u;
        (void)loader_dji_.Init(lcfg);
#else
        jf::DmMotorConfig lcfg{};
        lcfg.bus = GimbalBoardMap::kSlipRingBus;
        lcfg.tx_id = GimbalBoardMap::kLoaderId;
        lcfg.rx_id = 0x13u;
        lcfg.mode = jf::DmMotorMode::Mit;
        lcfg.limits = jf::kDmLimits4310;
        lcfg.torque_limit_nm = ShootParams::kLoaderTorqueLimitNm;
        lcfg.daemon_timeout_ms = 120u;
        lcfg.daemon_group = 2u;
        (void)loader_dm_.Init(lcfg);
#endif

        jf::PidConfig fp{};
        fp.kp = 12.0f;
        fp.ki = 5.0f;
        fp.integral.limit = 1500.0f;
        fp.max_out = ShootParams::kFricOutLimit;
        (void)fric_pid_[0].Init(fp);
        (void)fric_pid_[1].Init(fp);

        jf::PidConfig lp{};
        lp.kp = BI_SHOOT_LOADER_M2006 ? 0.12f : 0.25f;
        lp.ki = BI_SHOOT_LOADER_M2006 ? 0.30f : 0.50f;
        lp.integral.limit = BI_SHOOT_LOADER_M2006 ? 0.60f : 0.80f;
        lp.max_out = ShootParams::kLoaderTorqueLimitNm;
        (void)loader_spd_pid_.Init(lp);
    }

    ShootFeedback Step(const ShootCommand &cmd, uint32_t now_ms, float dt_s) noexcept {
        const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.002f;
        const jf::DjiMotorState fl = fric_left_.GetState();
        const jf::DjiMotorState fr = fric_right_.GetState();

#if BI_SHOOT_LOADER_M2006
        const jf::DjiMotorState lst = loader_dji_.GetState();
        const float loader_pos = lst.total_angle_rad;
        const float loader_vel = lst.vel_rad_s;
        const bool loader_online = lst.online;
#else
        const jf::DmMotorState lst = loader_dm_.GetState();
        const float loader_pos = lst.pos_rad;
        const float loader_vel = lst.vel_rad_s;
        const bool loader_online = lst.online;
#endif

        /* 1. 摩擦轮斜坡加速与施密特滞回就绪判定（进就绪需双轮容差内持续 40 ms，就绪后允许掉速至 75%）。 */
        const float target_fric = (cmd.valid && cmd.friction_on) ? ShootParams::kFricTargetRadS : 0.0f;
        const float max_step = ShootParams::kFricRampRadS2 * dt;
        if (fric_ref_ < target_fric)
            fric_ref_ = std::fmin(fric_ref_ + max_step, target_fric);
        else
            fric_ref_ = std::fmax(fric_ref_ - max_step, target_fric);

        const bool motors_ok = fl.online && fr.online && loader_online;
        if (cmd.valid && cmd.friction_on && motors_ok) {
            const bool in_tol =
                std::fabs(fl.vel_rad_s - ShootParams::kFricTargetRadS) <= ShootParams::kFricReadyTolRadS &&
                std::fabs(fr.vel_rad_s - ShootParams::kFricTargetRadS) <= ShootParams::kFricReadyTolRadS;
            if (!fric_ready_) {
                if (in_tol) {
                    ready_ms_ += static_cast<uint16_t>(dt * 1000.0f);
                    if (ready_ms_ >= 40u)
                        fric_ready_ = true;
                } else {
                    ready_ms_ = 0u;
                }
            } else {
                const float min_hold = ShootParams::kFricTargetRadS * ShootParams::kFricHoldMinRatio;
                if (fl.vel_rad_s < min_hold || fr.vel_rad_s < min_hold) {
                    fric_ready_ = false;
                    ready_ms_ = 0u;
                }
            }
        } else {
            fric_ready_ = false;
            ready_ms_ = 0u;
        }

        const float fl_out = (cmd.valid && motors_ok && fric_ref_ > 1.0f)
                                 ? fric_pid_[0].Update(fric_ref_, fl.vel_rad_s, dt)
                                 : 0.0f;
        const float fr_out = (cmd.valid && motors_ok && fric_ref_ > 1.0f)
                                 ? fric_pid_[1].Update(fric_ref_, fr.vel_rad_s, dt)
                                 : 0.0f;
        fric_left_.SetRaw(static_cast<int16_t>(fl_out));
        fric_right_.SetRaw(static_cast<int16_t>(fr_out));

        /* 2. 拨盘槽位单发/连发与堵转闭环退半槽。 */
        float loader_torque_nm = 0.0f;
        bool firing = false;
        if (!cmd.valid || !fric_ready_ || !cmd.permit_fire || !motors_ok) {
            loader_spd_pid_.Reset();
            slot_target_rad_ = loader_pos;
            unjam_until_ms_ = 0u;
            stall_ms_ = 0u;
        } else {
            if (cmd.single_seq != last_single_seq_) {
                last_single_seq_ = cmd.single_seq;
                slot_target_rad_ = loader_pos + ShootParams::kSlotStepRad;
                single_active_ = true;
            }

            if (unjam_until_ms_ > now_ms) {
                const float err = unjam_target_rad_ - loader_pos;
                const float v_ref = jf::Clamp(ShootParams::kLoaderAngleKp * err,
                                              -ShootParams::kLoaderSpeedRadS,
                                              ShootParams::kLoaderSpeedRadS);
                loader_torque_nm = loader_spd_pid_.Update(v_ref, loader_vel, dt);
            } else if (cmd.fire_mode == FireMode::Burst) {
                single_active_ = false;
                const float v_ref = ShootParams::kLoaderSpeedRadS * jf::Clamp(cmd.heat_scale, 0.3f, 1.0f);
                loader_torque_nm = loader_spd_pid_.Update(v_ref, loader_vel, dt);
                firing = true;
            } else if (single_active_) {
                const float err = slot_target_rad_ - loader_pos;
                if (std::fabs(err) <= 0.05f) {
                    single_active_ = false;
                    completed_shots_ += 1u;
                } else {
                    const float v_ref = jf::Clamp(ShootParams::kLoaderAngleKp * err,
                                                  -ShootParams::kLoaderSpeedRadS,
                                                  ShootParams::kLoaderSpeedRadS);
                    loader_torque_nm = loader_spd_pid_.Update(v_ref, loader_vel, dt);
                    firing = true;
                }
            } else {
                loader_spd_pid_.Reset();
            }

            /* 堵转确认（120 ms）-> 闭环退半槽（0.5 槽位，120 ms）。 */
            if (firing && std::fabs(loader_torque_nm) >= ShootParams::kStallTorqueNm &&
                std::fabs(loader_vel) <= ShootParams::kStallVelRadS) {
                stall_ms_ += static_cast<uint16_t>(dt * 1000.0f);
                if (stall_ms_ >= 120u) {
                    stall_ms_ = 0u;
                    unjam_target_rad_ = loader_pos - 0.5f * ShootParams::kSlotStepRad;
                    unjam_until_ms_ = now_ms + 120u;
                }
            } else {
                stall_ms_ = 0u;
            }
        }

#if BI_SHOOT_LOADER_M2006
        const float raw = jf::Clamp(loader_torque_nm * ShootParams::kM2006NmToRaw, -10000.0f, 10000.0f);
        loader_dji_.SetRaw(static_cast<int16_t>(raw));
#else
        (void)loader_dm_.SendTorque(loader_torque_nm);
#endif

        ShootFeedback fb{};
        fb.friction_ready = fric_ready_;
        fb.firing = firing;
        fb.jammed = (unjam_until_ms_ > now_ms);
        fb.fault = !motors_ok;
        fb.completed_shots = completed_shots_;
        fb.timestamp_ms = now_ms;
        return fb;
    }

private:
    jf::DjiMotor fric_left_{};
    jf::DjiMotor fric_right_{};
#if BI_SHOOT_LOADER_M2006
    jf::DjiMotor loader_dji_{};
#else
    jf::DmMotor loader_dm_{};
#endif
    jf::Pid fric_pid_[2]{};
    jf::Pid loader_spd_pid_{};
    float fric_ref_{0.0f};
    float slot_target_rad_{0.0f};
    float unjam_target_rad_{0.0f};
    uint32_t last_single_seq_{0u};
    uint32_t completed_shots_{0u};
    uint32_t unjam_until_ms_{0u};
    uint16_t ready_ms_{0u};
    uint16_t stall_ms_{0u};
    bool fric_ready_{false};
    bool single_active_{false};
};

} // namespace bi
