/**
 * @file robot_topics.hpp
 * @brief 轮腿平衡步兵（balance_infantry）跨模块 Topic ID、状态枚举与共享消息契约。
 */

#pragma once

#include <cstdint>
#include "topic_bus.hpp"

namespace bi {

/* 统一毫秒时间戳类型（基于 bsp_dwt_now_us() / 1000u）。 */
inline constexpr uint32_t kBoardLinkTimeoutMs = 250u;
inline constexpr uint32_t kBoardRefereeTimeoutMs = 1000u;
inline constexpr uint32_t kInsTimeoutMs = 100u;
inline constexpr uint32_t kRemoteTimeoutMs = 150u;

enum class Topic : jf::TopicId {
    BodyIns = 1u,
    GimbalIns = 2u,
    RemoteInput = 3u,
    ChassisCmd = 4u,
    ChassisFeedback = 5u,
    ChassisFastYaw = 6u,
    GimbalFastYaw = 7u,
    GimbalCmd = 8u,
    GimbalFeedback = 9u,
    ShootCmd = 10u,
    ShootFeedback = 11u,
    VisionRx = 12u,
};

enum class PowerState : uint8_t {
    Dead = 0u,
    Ready = 1u,
    Working = 2u,
};

enum class ChassisMode : uint8_t {
    Dead = 0u,
    Mature = 1u,
    Flight = 2u,
    Jump = 3u,
    Recover = 4u,
    OneStep = 5u,
    TwoStep = 6u,
};

enum class WorkMode : uint8_t {
    Depart = 0u,
    Follow = 1u,
    Gyro = 2u,
};

enum class ActionCmd : uint8_t {
    None = 0u,
    Jump = 1u,
    OneStep = 2u,
    TwoStep = 3u,
    Recover = 4u,
};

enum class ActionResult : uint8_t {
    Idle = 0u,
    Running = 1u,
    Succeeded = 2u,
    Rejected = 3u,
    Aborted = 4u,
};

enum class SystemHealth : uint8_t {
    Ok = 0u,
    Degraded = 1u,
    Fault = 2u,
    Emergency = 3u,
};

enum class GimbalMode : uint8_t {
    Relax = 0u,
    Imu = 1u,
    Encoder = 2u,
    Avoid = 3u,
};

enum class FireMode : uint8_t {
    Off = 0u,
    Single = 1u,
    Burst = 2u,
};

/* FLU 车体/云台惯导统一采样（抬头 Pitch 为正，左倾 Roll 为正，逆时针 Yaw 为正）。 */
struct ImuFrame {
    float roll_rad{0.0f};
    float pitch_rad{0.0f};
    float yaw_rad{0.0f};
    float yaw_total_rad{0.0f};
    float droll_rad_s{0.0f};
    float dpitch_rad_s{0.0f};
    float dyaw_rad_s{0.0f};
    float gyro_rad_s[3]{};
    float accel_m_s2[3]{};
    float quat[4]{1.0f, 0.0f, 0.0f, 0.0f};
    uint16_t main_status{0u};
    uint32_t seq{0u};
    uint32_t timestamp_ms{0u};
    bool converged{false};
    bool valid{false};
};

/* 云台板 -> 底盘板 100 Hz 控制命令（兼容 v8 0x312 28B 协议）。 */
struct ChassisCommand {
    uint16_t sequence{0u};
    uint32_t timestamp_ms{0u};
    uint32_t remote_timestamp_ms{0u};
    uint32_t gimbal_yaw_timestamp_ms{0u};
    uint8_t action_seq{0u};
    uint8_t stop_seq{0u};
    float forward{0.0f};      /* [-1, 1] 归一化前进指令 */
    float turn{0.0f};         /* [-1, 1] 归一化转向指令 */
    float height{0.0f};       /* [-1, 1] 归一化腿长指令 */
    float gimbal_yaw_rad{0.0f};
    float gimbal_pitch_rad{0.0f};
    WorkMode work_mode{WorkMode::Depart};
    ActionCmd action{ActionCmd::None};
    SystemHealth health{SystemHealth::Ok};
    bool valid{false};
    bool inhibited{false};
    bool remote_fresh{false};
    bool enable{false};
    bool step_enabled{false};
    bool step_ctrl{false};
    bool follow_sideways{false};
    bool ui_redraw{false};
    bool gimbal_req{false};
    bool gimbal_imu_ready{false};
    bool gimbal_valid{false};
    bool recovery_clearance{false};
    bool gimbal_avoid_passive{false};
    bool pitch_valid{false};
    uint8_t ui_autofire{0u};
    uint8_t ui_tracking{0u};
    uint8_t ui_friction{0u};
    uint8_t ui_firing{0u};
};

/* 底盘板 -> 云台板 50 Hz 状态、自起避让与裁判发射摘要（兼容 v8 0x313 28B 协议）。 */
struct ChassisFeedback {
    uint16_t sequence{0u};
    uint32_t timestamp_ms{0u};
    uint8_t faults{0u};
    PowerState power{PowerState::Dead};
    ChassisMode mode{ChassisMode::Dead};
    WorkMode work_mode{WorkMode::Depart};
    ActionResult action_result{ActionResult::Idle};
    uint8_t phase{0u};
    bool valid{false};
    bool ready{false};
    bool enabled{false};
    bool output_allowed{false};
    bool take_off[2]{false, false};
    bool ins_offline{false};
    bool protection_active{false};
    uint8_t motor_offline_mask{0u};
    uint8_t joint_fault_mask{0u};
    uint8_t joint_disabled_mask{0u};
    uint8_t joint_tx_fault_mask{0u};
    bool recovery_turret_clear{false};
    bool recovery_avoid_request{false};
    float yaw_rate_rad_s{0.0f};
    uint32_t yaw_rate_timestamp_ms{0u};
    bool yaw_rate_valid{false};
    /* 裁判发射摘要（PM02 接底盘 UART7）。 */
    bool referee_shoot_valid{false};
    bool referee_shooter_power{false};
    uint8_t referee_robot_id{0u};
    uint8_t referee_game_progress{0u};
    uint8_t referee_bullet_speed_seq{0u};
    uint16_t referee_heat{0u};
    uint16_t referee_cooling_limit{0u};
    uint16_t referee_cooling_rate{0u};
    float referee_bullet_speed{0.0f};
    uint8_t referee_heat_seq{0u};
    uint32_t referee_timestamp_ms{0u};
};

/* 500 Hz 底盘偏航角速度快通道（0x310）。 */
struct ChassisFastYaw {
    float yaw_rate_rad_s{0.0f};
    uint32_t timestamp_ms{0u};
    uint8_t seq{0u};
    bool valid{false};
};

/* 250 Hz 云台偏航角快通道（0x311）。 */
struct GimbalFastYaw {
    float gimbal_yaw_rad{0.0f};
    uint32_t timestamp_ms{0u};
    uint8_t seq{0u};
    bool valid{false};
    bool gimbal_req{false};
    bool imu_ready{false};
    bool follow_sideways{false};
};

/* 云台任务控制命令。 */
struct GimbalCommand {
    GimbalMode mode{GimbalMode::Relax};
    float yaw_target_rad{0.0f};
    float pitch_target_rad{0.0f};
    float yaw_vel_ff_rad_s{0.0f};
    float pitch_vel_ff_rad_s{0.0f};
    bool avoid_hold_passive{false};
    bool avoid_pitch_level{false};
    bool auto_center{false};
    uint32_t timestamp_ms{0u};
    bool valid{false};
};

struct GimbalFeedback {
    float yaw_enc_rad{0.0f};
    float pitch_enc_rad{0.0f};
    float yaw_imu_rad{0.0f};
    float pitch_imu_rad{0.0f};
    float yaw_vel_rad_s{0.0f};
    float pitch_vel_rad_s{0.0f};
    bool yaw_online{false};
    bool pitch_online{false};
    bool imu_ready{false};
    bool avoid_cleared{false};
    bool valid{false};
    uint32_t timestamp_ms{0u};
};

/* 发射机构控制命令与反馈。 */
struct ShootCommand {
    bool friction_on{false};
    FireMode fire_mode{FireMode::Off};
    uint32_t single_seq{0u};
    float heat_scale{1.0f};
    bool permit_fire{false};
    uint32_t timestamp_ms{0u};
    bool valid{false};
};

struct ShootFeedback {
    bool friction_ready{false};
    bool firing{false};
    bool jammed{false};
    bool fault{false};
    uint32_t completed_shots{0u};
    uint32_t timestamp_ms{0u};
};

/* 上位机视觉下行命令（SI 单位）。 */
struct VisionCommand {
    bool fire{false};
    bool tracking{false};
    bool vel_control{false};
    float yaw_rad{0.0f};
    float pitch_rad{0.0f};
    float yaw_vel_rad_s{0.0f};
    float pitch_vel_rad_s{0.0f};
    float vx_m_s{0.0f};
    float vy_m_s{0.0f};
    float wz_rad_s{0.0f};
    bool gyroscope{false};
    float host_time_s{0.0f};
    uint32_t tx_seq{0u};
    uint32_t timestamp_ms{0u};
    bool valid{false};
};

/* 归一化遥控输入（屏蔽 DT7 / i6x / VT13 硬件差异）。 */
struct RemoteInput {
    float chassis_forward{0.0f}; /* [-1, 1] */
    float chassis_turn{0.0f};    /* [-1, 1] */
    float chassis_height{0.0f};  /* [-1, 1] */
    float gimbal_yaw_delta{0.0f};
    float gimbal_pitch_delta{0.0f};
    bool use_abs_pitch{false};
    float abs_pitch_norm{0.0f};
    WorkMode work_mode{WorkMode::Depart};
    ActionCmd action{ActionCmd::None};
    uint8_t action_seq{0u};
    uint8_t stop_seq{0u};
    uint8_t rearm_seq{0u};
    bool enable_chassis{false};
    bool enable_gimbal{false};
    bool friction_on{false};
    bool fire_single{false};
    uint32_t fire_single_seq{0u};
    bool fire_burst{false};
    bool auto_aim{false};
    bool follow_sideways{false};
    bool ui_redraw{false};
    bool online{false};
    uint32_t timestamp_ms{0u};
};

} // namespace bi
