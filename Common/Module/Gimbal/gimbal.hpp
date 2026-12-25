/**
 * @file gimbal.hpp
 * @brief 硬件无关云台控制编排类：支持标准单 Yaw 双轴与大小 Yaw 串联三轴构型，可选绑定 IMotor* 电机。
 *
 * 坐标系约定（右手系，SI 单位）：角 [rad]，角速度 [rad/s]，角加速度 [rad/s^2]；
 * 大小 Yaw、IMU 航向与底盘自旋 wz 须保持同号（俯视逆时针为正）。
 * 大小 Yaw 串联关系：底盘 -> 大 Yaw -> 小 Yaw（IMU 所在） -> Pitch。
 */

#pragma once

#include <cstdint>
#include "motor_interface.hpp"
#include "pid.hpp"

namespace jf {

enum class GimbalYawType : uint8_t {
    Single = 0u, /* 标准单 Yaw + Pitch 双轴构型 */
    Dual         /* 大小 Yaw 串联三轴构型（yaw_* 对应小 Yaw，big_yaw_* 对应大 Yaw） */
};

enum class GimbalMode : uint8_t {
    Relax = 0u, /* 卸力：输出清零并跟踪当前角防重新使能甩头 */
    Imu,        /* 惯性系闭环（IMU 离线时自动降级为 Encoder） */
    Encoder,    /* 机体系编码器闭环（云台归中/纯机械限位模式） */
    AutoAim     /* 视觉自瞄模式：绝对目标 + 目标角速度/角加速度前馈 */
};

enum class GimbalBigYawMode : uint8_t {
    FollowSmall = 0u, /* 大 Yaw 跟随小 Yaw 归中；Encoder 降级时大 Yaw 接管 360°、小 Yaw 回中 */
    Independent,      /* 大 Yaw 独立闭环跟踪 big_yaw_target_rad，小 Yaw 在限位内独立瞄准 */
    LockChassis       /* 大 Yaw 相对底盘锁角（编码器系跟踪 big_yaw_target_rad） */
};

struct GimbalConfig {
    GimbalYawType yaw_type{GimbalYawType::Single};

    /* 主轴（双 Yaw 时为小 Yaw）与 Pitch 角度外环、角速度内环 PID（Yaw 外环自动补齐 2*pi 环绕） */
    PidConfig yaw_angle_pid{};
    PidConfig yaw_vel_pid{};
    PidConfig pitch_angle_pid{};
    PidConfig pitch_vel_pid{};

    /* 机体系（编码器系）Pitch 机械限位 [rad]（pitch_max_rad > pitch_min_rad 时生效） */
    float pitch_min_rad{0.0f};
    float pitch_max_rad{0.0f};

    /* 主轴与 Pitch 物理前馈参数（填 0 关闭） */
    float pitch_gravity_nm{0.0f};         /* tau_g = pitch_gravity_nm * cos(pitch + offset) [N·m] */
    float pitch_gravity_offset_rad{0.0f}; /* 重心相对水平面的机械偏置角 [rad] */
    float yaw_inertia_kg_m2{0.0f};        /* Yaw/小 Yaw 惯量前馈系数 [kg·m^2] */
    float pitch_inertia_kg_m2{0.0f};      /* Pitch 惯量前馈系数 [kg·m^2] */
    float yaw_damping_nm_s{0.0f};         /* Yaw/小 Yaw 粘性阻尼前馈 [N·m·s/rad] */
    float pitch_damping_nm_s{0.0f};       /* Pitch 粘性阻尼前馈 [N·m·s/rad] */

    /* 主轴与 Pitch 输出限幅（<= 0 不额外限幅） */
    float yaw_max_out{0.0f};
    float pitch_max_out{0.0f};

    /* 大小 Yaw 专属配置（仅 yaw_type == Dual 生效） */
    PidConfig big_yaw_angle_pid{};
    PidConfig big_yaw_vel_pid{};
    float small_yaw_zero_rad{0.0f};
    float small_yaw_min_rad{0.0f};
    float small_yaw_max_rad{0.0f};
    float big_yaw_follow_offset_rad{0.0f};
    float big_yaw_chassis_wz_ff_gain{0.0f};
    float big_to_small_vel_ff_gain{0.0f};
    float big_to_small_torque_ff_gain{0.0f};
    float small_to_big_vel_ff_gain{0.0f};
    float big_yaw_inertia_kg_m2{0.0f};
    float big_yaw_damping_nm_s{0.0f};
    float big_yaw_max_vel_rad_s{0.0f};
    float big_yaw_max_out{0.0f};
};

struct GimbalInput {
    GimbalMode mode{GimbalMode::Relax};
    bool use_delta_target{false}; /* true 时将 yaw/pitch_target 视作本拍增量累加 */
    float yaw_target_rad{0.0f};
    float pitch_target_rad{0.0f};
    float yaw_vel_ff_rad_s{0.0f};
    float pitch_vel_ff_rad_s{0.0f};
    float yaw_acc_ff_rad_s2{0.0f};
    float pitch_acc_ff_rad_s2{0.0f};

    /* 反馈量（与输出同号：角 [rad]，角速度 [rad/s]） */
    bool imu_valid{false};
    float yaw_imu_rad{0.0f};
    float pitch_imu_rad{0.0f};
    float yaw_gyro_rad_s{0.0f};
    float pitch_gyro_rad_s{0.0f};
    float yaw_enc_rad{0.0f};   /* 单 Yaw 为相对底盘角，双 Yaw 为小 Yaw 相对大 Yaw 编码器角 [rad] */
    float pitch_enc_rad{0.0f}; /* 机体系相对俯仰角 [rad] */
    float yaw_enc_vel_rad_s{0.0f};
    float pitch_enc_vel_rad_s{0.0f};

    /* 大小 Yaw 专属输入（仅 Dual 生效） */
    GimbalBigYawMode big_yaw_mode{GimbalBigYawMode::FollowSmall};
    bool big_yaw_use_delta{false};
    float big_yaw_target_rad{0.0f};
    float big_yaw_vel_ff_rad_s{0.0f};
    float big_yaw_acc_ff_rad_s2{0.0f};
    float big_yaw_enc_rad{0.0f};
    float big_yaw_enc_vel_rad_s{0.0f};
    float big_yaw_torque_meas{0.0f};
    float chassis_wz_rad_s{0.0f};
};

struct GimbalOutput {
    GimbalMode active_mode{GimbalMode::Relax};
    bool imu_fallback{false};
    float yaw_ref_rad{0.0f};
    float pitch_ref_rad{0.0f};
    float yaw_vel_ref_rad_s{0.0f};
    float pitch_vel_ref_rad_s{0.0f};
    float yaw_out{0.0f};
    float pitch_out{0.0f};
    float pitch_min_active_rad{0.0f};
    float pitch_max_active_rad{0.0f};

    /* 大小 Yaw 专属输出（Single 模式下为 0/false） */
    float big_yaw_world_rad{0.0f};
    float small_yaw_rel_rad{0.0f};
    float big_yaw_ref_rad{0.0f};
    float big_yaw_vel_ref_rad_s{0.0f};
    float big_yaw_out{0.0f};
    bool small_yaw_limited{false};
};

class Gimbal {
public:
    Gimbal() noexcept = default;

    bool Init(const GimbalConfig &cfg) noexcept;
    void Reset(float yaw_rad = 0.0f, float pitch_rad = 0.0f) noexcept;

    void BindMotors(IMotor *yaw_motor, IMotor *pitch_motor,
                    MotorCmd::Mode out_mode = MotorCmd::Mode::TORQUE,
                    IMotor *big_yaw_motor = nullptr) noexcept {
        yaw_motor_ = yaw_motor;
        pitch_motor_ = pitch_motor;
        big_yaw_motor_ = big_yaw_motor;
        out_mode_ = out_mode;
    }

    bool Step(const GimbalInput &in, float dt_s, GimbalOutput &out) noexcept;

    /* 执行计算并按绑定输出模式自动下发至绑定电机（Relax 自动卸力）。 */
    bool StepAndApply(const GimbalInput &in, float dt_s, GimbalOutput &out) noexcept;

    const GimbalConfig &Config() const noexcept { return cfg_; }
    GimbalMode LastActiveMode() const noexcept { return last_active_mode_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    static float PidStepFF(Pid &pid, float ref, float meas, float ff, float dt_s) noexcept;
    bool StepDualYaw(const GimbalInput &in, GimbalMode active, bool use_imu, bool prev_use_imu,
                     float small_yaw_rel, float big_yaw_enc, float big_yaw_world,
                     float yaw_meas, float yaw_vel_meas, float dt_s,
                     GimbalOutput &out) noexcept;

    GimbalConfig cfg_{};
    Pid yaw_angle_pid_{};
    Pid yaw_vel_pid_{};
    Pid pitch_angle_pid_{};
    Pid pitch_vel_pid_{};
    Pid big_yaw_angle_pid_{};
    Pid big_yaw_vel_pid_{};
    bool has_big_yaw_vel_pid_{false};
    float yaw_ref_rad_{0.0f};
    float pitch_ref_rad_{0.0f};
    float big_yaw_ref_rad_{0.0f};
    GimbalMode last_active_mode_{GimbalMode::Relax};
    GimbalBigYawMode last_big_yaw_mode_{GimbalBigYawMode::FollowSmall};
    bool initialized_{false};

    IMotor *yaw_motor_{nullptr};
    IMotor *pitch_motor_{nullptr};
    IMotor *big_yaw_motor_{nullptr};
    MotorCmd::Mode out_mode_{MotorCmd::Mode::TORQUE};
};

} // namespace jf
