/**
 * @file chassis.hpp
 * @brief C++17 静态多态轮式底盘控制编排模板：组合运动学策略、跟随 PID、非对称斜坡与小陀螺能量降速。
 *
 * 坐标系约定（右手系，SI 单位）：+X 前、+Y 左、+Z 上，wz 俯视逆时针为正 [rad/s]。
 * 轮速输出定义在车轮输出轴 [rad/s]，舵向角定义在 [-pi, pi) [rad]。
 */

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "controllers.hpp"
#include "cycle_value.hpp"
#include "kinematics.hpp"
#include "math_utils.hpp"
#include "motor_interface.hpp"

namespace jf {

inline constexpr uint8_t kChassisMaxWheels = 4u;

enum class ChassisMode : uint8_t {
    Relax = 0u,   /* 卸力：清零轮速输出并重置斜坡与跟随 PID */
    Independent,  /* 底盘系独立控制：直接使用 (vx, vy, wz) */
    Follow,       /* 底盘跟随云台：云台系投影 + 航向角闭环跟随 */
    Spin          /* 小陀螺：云台系相位超前投影 + 能量/平移耦合动态转速 */
};

struct ChassisInput {
    ChassisMode mode{ChassisMode::Relax};
    float vx_cmd_m_s{0.0f};      /* 目标前向速度 [m/s]（Independent 为底盘系，Follow/Spin 为云台系） */
    float vy_cmd_m_s{0.0f};      /* 目标左向速度 [m/s]（差速底盘忽略） */
    float wz_cmd_rad_s{0.0f};    /* 目标逆时针角速度 [rad/s]（仅 Independent 生效） */
    float gimbal_yaw_rad{0.0f};  /* 云台相对底盘偏角 [rad]（云台朝底盘左侧时为正） */
    float chassis_wz_meas{0.0f}; /* 实测底盘逆时针角速度 [rad/s]（用于小陀螺超前补偿） */
    int8_t spin_dir{1};          /* 小陀螺方向：>= 0 逆时针（+），< 0 顺时针（-） */
    bool buffer_energy_valid{false};
    float buffer_energy_j{0.0f};
    bool has_steer_meas{false};
    std::array<float, kChassisMaxWheels> steer_meas_rad{};
};

/* 模板参数 KinT 可选：Omni4Kin / Omni3Kin / MecanumKin / SwerveKin / DifferentialKin。 */
template <typename KinT>
class Chassis {
public:
    static constexpr uint8_t WHEEL_COUNT = KinT::WHEEL_COUNT;
    static constexpr bool HAS_STEER = KinT::HAS_STEER;

    struct Config {
        typename KinT::Config kin{};
        float max_vx_m_s{0.0f};
        float max_vy_m_s{0.0f};
        float max_wz_rad_s{0.0f};
        float accel_xy_m_s2{0.0f};
        float decel_xy_m_s2{0.0f};
        float accel_wz_rad_s2{0.0f};
        float decel_wz_rad_s2{0.0f};
        PidConfig follow_pid{};
        float follow_offset_rad{0.0f};
        bool follow_bidirectional{false};
        float spin_wz_rad_s{0.0f};
        float spin_phase_lead_s{0.0f};
        float spin_trans_decay{0.0f};
        float spin_buf_low_j{30.0f};
        float spin_buf_high_j{60.0f};
        float spin_buf_min_scale{0.4f};
    };

    struct Output {
        ChassisMode mode{ChassisMode::Relax};
        uint8_t wheel_count{WHEEL_COUNT};
        float vx_body_ref_m_s{0.0f};
        float vy_body_ref_m_s{0.0f};
        float wz_body_ref_rad_s{0.0f};
        std::array<float, kChassisMaxWheels> wheel_rad_s{};
        std::array<float, kChassisMaxWheels> steer_rad{};
        float kin_scale{1.0f};
        bool relaxed{true};
    };

    Chassis() noexcept = default;

    bool Init(const Config &cfg) noexcept {
        cfg_ = cfg;
        if (!kin_.Init(cfg.kin)) {
            return false;
        }
        if (cfg_.decel_xy_m_s2 <= 0.0f) {
            cfg_.decel_xy_m_s2 = cfg_.accel_xy_m_s2;
        }
        if (cfg_.decel_wz_rad_s2 <= 0.0f) {
            cfg_.decel_wz_rad_s2 = cfg_.accel_wz_rad_s2;
        }
        cfg_.spin_trans_decay = Clamp(cfg_.spin_trans_decay, 0.0f, 0.9f);
        cfg_.spin_buf_min_scale = Clamp(cfg_.spin_buf_min_scale, 0.0f, 1.0f);

        has_follow_pid_ =
            (cfg.follow_pid.kp != 0.0f || cfg.follow_pid.ki != 0.0f ||
             cfg.follow_pid.kd != 0.0f || cfg.follow_pid.gain.source != PidGainSource::kFixed);
        if (has_follow_pid_ && !follow_pid_.Init(cfg.follow_pid)) {
            return false;
        }

        ramp_vx_.Init(cfg_.accel_xy_m_s2, cfg_.decel_xy_m_s2, 0.0f);
        ramp_vy_.Init(cfg_.accel_xy_m_s2, cfg_.decel_xy_m_s2, 0.0f);
        ramp_wz_.Init(cfg_.accel_wz_rad_s2, cfg_.decel_wz_rad_s2, 0.0f);
        last_mode_ = ChassisMode::Relax;
        initialized_ = true;
        return true;
    }

    void Reset() noexcept {
        ramp_vx_.Reset(0.0f);
        ramp_vy_.Reset(0.0f);
        ramp_wz_.Reset(0.0f);
        if (has_follow_pid_) {
            follow_pid_.Reset(0.0f);
        }
        last_mode_ = ChassisMode::Relax;
    }

    /* 可选绑定多态电机指针数组，便于从电机反馈直接估计底盘正运动学速度或批量卸力。 */
    void BindWheelMotors(const std::array<IMotor *, WHEEL_COUNT> &wheels) noexcept {
        wheel_motors_ = wheels;
    }

    void RelaxBoundMotors() noexcept {
        for (IMotor *m : wheel_motors_) {
            if (m != nullptr) {
                (void)m->Relax();
            }
        }
    }

    bool Step(const ChassisInput &in, float dt_s, Output &out) noexcept {
        if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
            return false;
        }
        out = Output{};
        out.mode = in.mode;
        out.wheel_count = WHEEL_COUNT;

        if (in.mode == ChassisMode::Relax) {
            Reset();
            out.relaxed = true;
            return true;
        }

        out.relaxed = false;
        if (in.mode != last_mode_ && has_follow_pid_) {
            follow_pid_.Reset(0.0f);
        }
        last_mode_ = in.mode;

        float vx_in = std::isfinite(in.vx_cmd_m_s) ? in.vx_cmd_m_s : 0.0f;
        float vy_in = std::isfinite(in.vy_cmd_m_s) ? in.vy_cmd_m_s : 0.0f;
        float wz_in = std::isfinite(in.wz_cmd_rad_s) ? in.wz_cmd_rad_s : 0.0f;
        if (cfg_.max_vx_m_s > 0.0f) {
            vx_in = AbsClamp(vx_in, cfg_.max_vx_m_s);
        }
        if (cfg_.max_vy_m_s > 0.0f) {
            vy_in = AbsClamp(vy_in, cfg_.max_vy_m_s);
        }

        float vx_tgt = vx_in;
        float vy_tgt = vy_in;
        float wz_tgt = wz_in;

        if (in.mode == ChassisMode::Follow) {
            (void)Rotate2D(vx_in, vy_in, in.gimbal_yaw_rad, vx_tgt, vy_tgt);
            float err = CycleAngle::ShortestDiff(in.gimbal_yaw_rad, cfg_.follow_offset_rad);
            if (cfg_.follow_bidirectional) {
                if (err > kHalfPi) {
                    err = WrapRad(err - kPi);
                } else if (err < -kHalfPi) {
                    err = WrapRad(err + kPi);
                }
            }
            wz_tgt = has_follow_pid_ ? follow_pid_.Update(err, 0.0f, dt_s) : 0.0f;
        }

        if (in.mode == ChassisMode::Spin) {
            const float wz_meas = std::isfinite(in.chassis_wz_meas) ? in.chassis_wz_meas : 0.0f;
            const float proj_yaw = in.gimbal_yaw_rad - wz_meas * cfg_.spin_phase_lead_s;
            (void)Rotate2D(vx_in, vy_in, proj_yaw, vx_tgt, vy_tgt);
            wz_tgt = ComputeSpinWz(in, vx_in, vy_in);
        }

        if (cfg_.max_wz_rad_s > 0.0f) {
            wz_tgt = AbsClamp(wz_tgt, cfg_.max_wz_rad_s);
        }

        out.vx_body_ref_m_s = ramp_vx_.Update(vx_tgt, dt_s);
        out.vy_body_ref_m_s = ramp_vy_.Update(vy_tgt, dt_s);
        out.wz_body_ref_rad_s = ramp_wz_.Update(wz_tgt, dt_s);

        const float *cur_steer = in.has_steer_meas ? in.steer_meas_rad.data() : nullptr;
        return kin_.Inverse(out.vx_body_ref_m_s, out.vy_body_ref_m_s, out.wz_body_ref_rad_s,
                            cur_steer, out.wheel_rad_s, out.steer_rad, out.kin_scale);
    }

    bool Forward(const std::array<float, kChassisMaxWheels> &wheel_rad_s,
                 float &vx_out, float &vy_out, float &wz_out,
                 const float *steer_rad = nullptr) const noexcept {
        if (!initialized_) {
            return false;
        }
        return kin_.Forward(wheel_rad_s, steer_rad, vx_out, vy_out, wz_out);
    }

    bool EstimateBodyVelocityFromMotors(float &vx_out, float &vy_out, float &wz_out,
                                        const float *steer_rad = nullptr) const noexcept {
        std::array<float, kChassisMaxWheels> w{};
        for (uint8_t i = 0u; i < WHEEL_COUNT; ++i) {
            if (wheel_motors_[i] == nullptr) {
                return false;
            }
            w[i] = wheel_motors_[i]->GetFeedback().vel_rad_s;
        }
        return Forward(w, vx_out, vy_out, wz_out, steer_rad);
    }

    const KinT &Kinematics() const noexcept { return kin_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float ComputeSpinWz(const ChassisInput &in, float vx_cmd, float vy_cmd) const noexcept {
        const float base = std::fabs(cfg_.spin_wz_rad_s);
        if (base <= 0.0f) {
            return 0.0f;
        }
        float scale = 1.0f;
        if (cfg_.spin_trans_decay > 0.0f && cfg_.max_vx_m_s > 1e-4f) {
            const float v_norm = Clamp(std::hypot(vx_cmd, vy_cmd) / cfg_.max_vx_m_s, 0.0f, 1.0f);
            scale *= (1.0f - cfg_.spin_trans_decay * v_norm);
        }
        if (in.buffer_energy_valid && cfg_.spin_buf_high_j > cfg_.spin_buf_low_j) {
            const float t = Clamp((in.buffer_energy_j - cfg_.spin_buf_low_j) /
                                      (cfg_.spin_buf_high_j - cfg_.spin_buf_low_j),
                                  0.0f, 1.0f);
            scale *= Lerp(cfg_.spin_buf_min_scale, 1.0f, t);
        }
        const float dir = (in.spin_dir < 0) ? -1.0f : 1.0f;
        return dir * base * scale;
    }

    Config cfg_{};
    KinT kin_{};
    Pid follow_pid_{};
    bool has_follow_pid_{false};
    AsymRamp ramp_vx_{};
    AsymRamp ramp_vy_{};
    AsymRamp ramp_wz_{};
    std::array<IMotor *, WHEEL_COUNT> wheel_motors_{};
    ChassisMode last_mode_{ChassisMode::Relax};
    bool initialized_{false};
};

} // namespace jf
