/**
 * @file gimbal_controller.hpp
 * @brief 云台双轴闭环控制器（GM6020 电流模式、fhan 二阶追踪、重力/滑环摩擦前馈、倒地自起避让）。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "dji_motor.hpp"
#include "gimbal_params.hpp"
#include "math_utils.hpp"
#include "pid.hpp"
#include "robot_topics.hpp"
#include "td_fhan.hpp"

namespace bi {

class GimbalController {
public:
    void Init() noexcept {
        jf::DjiMotorConfig ycfg{};
        ycfg.bus = GimbalBoardMap::kSlipRingBus;
        ycfg.motor_id = GimbalBoardMap::kYawMotorId;
        ycfg.type = jf::DjiMotorType::Gm6020Curr;
        ycfg.gear_ratio = 1.0f;
        ycfg.daemon_timeout_ms = 120u;
        ycfg.daemon_group = 2u;
        (void)yaw_motor_.Init(ycfg);

        jf::DjiMotorConfig pcfg{};
        pcfg.bus = GimbalBoardMap::kUpperBus;
        pcfg.motor_id = GimbalBoardMap::kPitchMotorId;
        pcfg.type = jf::DjiMotorType::Gm6020Curr;
        pcfg.gear_ratio = 1.0f;
        pcfg.daemon_timeout_ms = 120u;
        pcfg.daemon_group = 2u;
        (void)pitch_motor_.Init(pcfg);

        jf::PidConfig ya{};
        ya.kp = 22.0f;
        ya.ki = 8.0f;
        ya.integral.limit = 0.05f;
        ya.max_out = 14.0f;
        (void)yaw_ang_pid_.Init(ya);

        jf::PidConfig ys{};
        ys.kp = 3800.0f;
        ys.ki = 7000.0f;
        ys.integral.limit = 3000.0f;
        ys.max_out = GimbalParams::kYawOutLimit;
        (void)yaw_spd_pid_.Init(ys);

        jf::PidConfig pa{};
        pa.kp = 22.0f;
        pa.ki = 6.0f;
        pa.integral.limit = 0.05f;
        pa.max_out = 10.0f;
        (void)pitch_ang_pid_.Init(pa);

        jf::PidConfig ps{};
        ps.kp = 1350.0f;
        ps.ki = 4500.0f;
        ps.integral.limit = 3000.0f;
        ps.max_out = GimbalParams::kPitchOutLimit;
        (void)pitch_spd_pid_.Init(ps);

        (void)yaw_td_.Init(180.0f, 0.004f);
        (void)pitch_td_.Init(120.0f, 0.004f);
    }

    GimbalFeedback Step(const GimbalCommand &cmd, const ImuFrame &imu,
                        float chassis_yaw_rate_rad_s, uint32_t now_ms, float dt_s) noexcept {
        const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.002f;
        const jf::DjiMotorState yst = yaw_motor_.GetState();
        const jf::DjiMotorState pst = pitch_motor_.GetState();

        const float yaw_enc = jf::WrapRad(
            GimbalParams::kYawSign * (yst.angle_rad - GimbalParams::kYawZeroRad));
        const float pitch_enc = jf::WrapRad(
            GimbalParams::kPitchSign * (pst.angle_rad - GimbalParams::kPitchZeroRad));
        const bool imu_ok = imu.valid && (now_ms - imu.timestamp_ms) <= 80u;

        GimbalFeedback fb{};
        fb.yaw_enc_rad = yaw_enc;
        fb.pitch_enc_rad = pitch_enc;
        fb.yaw_imu_rad = imu.yaw_total_rad;
        fb.pitch_imu_rad = imu.pitch_rad;
        fb.yaw_vel_rad_s = imu_ok ? imu.dyaw_rad_s : (GimbalParams::kYawSign * yst.vel_rad_s);
        fb.pitch_vel_rad_s = imu_ok ? imu.dpitch_rad_s : (GimbalParams::kPitchSign * pst.vel_rad_s);
        fb.yaw_online = yst.online;
        fb.pitch_online = pst.online;
        fb.imu_ready = imu_ok;
        fb.valid = yst.online && pst.online;
        fb.timestamp_ms = now_ms;

        float yaw_cmd = 0.0f;
        float pitch_cmd = 0.0f;

        if (!cmd.valid || cmd.mode == GimbalMode::Relax || !fb.valid) {
            yaw_ang_pid_.Reset();
            yaw_spd_pid_.Reset();
            pitch_ang_pid_.Reset();
            pitch_spd_pid_.Reset();
            yaw_td_.Reset(imu_ok ? imu.yaw_total_rad : yaw_enc);
            pitch_td_.Reset(imu_ok ? imu.pitch_rad : pitch_enc);
            avoid_settled_ms_ = 0u;
        } else if (cmd.mode == GimbalMode::Avoid) {
            /* 倒地自起避让：纯编码器 PD 锁 0/pi，不依赖云台 IMU。 */
            if (!cmd.avoid_hold_passive) {
                const float target_y = (std::fabs(yaw_enc) <= jf::kHalfPi) ? 0.0f : jf::kPi;
                const float err_y = jf::WrapRad(target_y - yaw_enc);
                const float vel_y = GimbalParams::kYawSign * yst.vel_rad_s;
                yaw_cmd = jf::Clamp(GimbalParams::kAvoidYawKp * err_y - GimbalParams::kAvoidYawKd * vel_y,
                                    -GimbalParams::kAvoidYawLimit, GimbalParams::kAvoidYawLimit);

                const float target_p = cmd.avoid_pitch_level ? 0.0f : pitch_enc;
                const float err_p = target_p - pitch_enc;
                const float vel_p = GimbalParams::kPitchSign * pst.vel_rad_s;
                pitch_cmd = jf::Clamp(GimbalParams::kAvoidPitchKp * err_p - GimbalParams::kAvoidPitchKd * vel_p,
                                      -GimbalParams::kAvoidPitchLimit, GimbalParams::kAvoidPitchLimit);

                const float tol = fb.avoid_cleared ? GimbalParams::kAvoidHoldTolRad
                                                   : GimbalParams::kAvoidEnterTolRad;
                if (std::fabs(err_y) <= tol && std::fabs(vel_y) <= 0.30f) {
                    if (avoid_settled_ms_ < 1000u)
                        avoid_settled_ms_ += static_cast<uint16_t>(dt * 1000.0f);
                } else {
                    avoid_settled_ms_ = 0u;
                }
                fb.avoid_cleared = (avoid_settled_ms_ >= 80u);
            }
        } else {
            const bool use_imu = (cmd.mode == GimbalMode::Imu) && imu_ok;
            const float y_meas = use_imu ? imu.yaw_total_rad : yaw_enc;
            const float p_meas = use_imu ? imu.pitch_rad : pitch_enc;

            /* 机械限位向惯性系映射，保护 Pitch 不撞硬限位。 */
            const float p_offset = use_imu ? (imu.pitch_rad - pitch_enc) : 0.0f;
            const float p_ref = jf::Clamp(cmd.pitch_target_rad,
                                          GimbalParams::kPitchMinRad + p_offset,
                                          GimbalParams::kPitchMaxRad + p_offset);

            (void)yaw_td_.Update(cmd.yaw_target_rad, dt);
            (void)pitch_td_.Update(p_ref, dt);

            const float y_err = jf::WrapRad(yaw_td_.X1() - y_meas);
            const float y_spd_ref = yaw_ang_pid_.Update(0.0f, -y_err, dt) +
                                    0.95f * (yaw_td_.X2() + cmd.yaw_vel_ff_rad_s);
            const float y_rel_vel = y_spd_ref - chassis_yaw_rate_rad_s;
            const float y_ff = 350.0f * y_spd_ref +
                               GimbalParams::kYawCoulombFf *
                                   std::tanh(y_rel_vel / GimbalParams::kYawCoulombSmooth);
            yaw_cmd = jf::Clamp(yaw_spd_pid_.Update(y_spd_ref, fb.yaw_vel_rad_s, dt) + y_ff,
                                -GimbalParams::kYawOutLimit, GimbalParams::kYawOutLimit);

            const float p_spd_ref = pitch_ang_pid_.Update(pitch_td_.X1(), p_meas, dt) +
                                    0.90f * (pitch_td_.X2() + cmd.pitch_vel_ff_rad_s);
            /* 重力补偿符号与实车一致：cos(pitch_meas - offset)。 */
            const float p_grav = GimbalParams::kPitchGravityFf *
                                 std::cos(p_meas - GimbalParams::kPitchGravityOffsetRad);
            const float p_coul = GimbalParams::kPitchCoulombFf *
                                 std::tanh(p_spd_ref / GimbalParams::kPitchCoulombSmooth);
            pitch_cmd = jf::Clamp(pitch_spd_pid_.Update(p_spd_ref, fb.pitch_vel_rad_s, dt) +
                                      p_grav + p_coul,
                                  -GimbalParams::kPitchOutLimit, GimbalParams::kPitchOutLimit);
        }

        yaw_motor_.SetRaw(static_cast<int16_t>(GimbalParams::kYawSign * yaw_cmd));
        pitch_motor_.SetRaw(static_cast<int16_t>(GimbalParams::kPitchSign * pitch_cmd));
        return fb;
    }

private:
    jf::DjiMotor yaw_motor_{};
    jf::DjiMotor pitch_motor_{};
    jf::Pid yaw_ang_pid_{};
    jf::Pid yaw_spd_pid_{};
    jf::Pid pitch_ang_pid_{};
    jf::Pid pitch_spd_pid_{};
    jf::TdFhan yaw_td_{};
    jf::TdFhan pitch_td_{};
    uint16_t avoid_settled_ms_{0u};
};

} // namespace bi
