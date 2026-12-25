/**
 * @file chassis_controller.hpp
 * @brief 6DOF 轮腿平衡底盘主控类：1 kHz 闭环、DM8009 MIT + M3508 双轮、限功与双板/单板统一运行。
 */

#pragma once

#include <array>
#include <cstdint>
#include "biquad_filter.hpp"
#include "balance_lqr10.hpp"
#include "board_protocol.hpp"
#include "chassis_fsm.hpp"
#include "chassis_leg.hpp"
#include "chassis_observer.hpp"
#include "chassis_params.hpp"
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "emberprobe_view.hpp"
#include "flu_imu.hpp"
#include "heave_roll_mpc.hpp"
#include "pid.hpp"
#include "referee.hpp"
#include "referee_ui_app.hpp"
#include "supercap.hpp"
#include "topic_bus.hpp"

namespace bi {

class ChassisController {
public:
    void Init(bool standalone_one_board) noexcept;

    /* 1 kHz 惯导采样与发布（Realtime 优先级任务调用）。 */
    void StepIns(uint32_t now_ms) noexcept;

    /* 1 kHz 主控制闭环：采样 -> 观测 -> 状态机 -> 6DOF LQR/VMC -> 限功 -> 下发。 */
    void StepControl(uint32_t now_ms, float dt_s) noexcept;

    /* 500 Hz 双板滑环 CAN 收发（仅双板底盘模式调用）。 */
    void StepBoardComm(uint32_t now_ms) noexcept;

    /* 100 Hz 裁判自定义 UI 与 EmberProbe 遥测刷新。 */
    void StepAux(uint32_t now_ms) noexcept;

    /* 单板模式直接注入本地遥控命令（跳过滑环 CAN）。 */
    void InjectLocalCommand(const ChassisCommand &cmd) noexcept;

    const ChassisFeedback &Feedback() const noexcept { return feedback_; }
    const EmberProbeChassisView &Telemetry() const noexcept { return telemetry_; }

private:
    static void BoardCanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnBoardCanRx(const bsp_can_frame_t *frame) noexcept;

    bool standalone_{false};
    FluImu imu_{};
    ImuFrame imu_frame_{};
    std::array<jf::DmMotor, 4> joints_{};
    std::array<jf::DjiMotor, 2> wheels_{};
    jf::Supercap supercap_{};
    jf::Referee referee_{};

    bsp_can_dev_t *can_fast_yaw_{nullptr};
    bsp_can_dev_t *can_cmd_rx_{nullptr};
    bsp_can_dev_t *can_fb_tx_{nullptr};
    bsp_can_dev_t *can_fast_gimbal_rx_{nullptr};
    BoardReassembly cmd_reasm_{};

    ChassisLeg leg_helper_{};
    LegState legs_[2]{}; /* [0]=右腿, [1]=左腿 */
    ChassisObserver observer_{};
    ChassisFsm fsm_{};

    jf::Pid leg_pid_[2]{};
    jf::Pid roll_pid_{};
    jf::Pid split_pid_{};
    jf::Pid yaw_pid_{};
    jf::BiquadFilter wheel_notch_[2]{};
    HeaveRollMpc hr_mpc_{};
    RefereeUiApp ui_app_{};
    EmberProbeChassisView telemetry_{};
    uint8_t mpc_div_{0u};
    std::array<float, 2> mpc_force_n_{0.0f, 0.0f};

    ChassisCommand cmd_{};
    GimbalFastYaw fast_gimbal_{};
    ChassisFeedback feedback_{};
    float target_leg_len_m_{ChassisPhysicalParams::kNominalLegLenM};
    float yaw_target_rad_{0.0f};
    uint8_t fast_yaw_seq_{0u};
    uint8_t fb_gen_{0u};
    uint8_t fb_slice_idx_{kBoardSliceCount};
    uint8_t fb_pkt_[kBoardPacketBytes]{};
    uint32_t last_fb_tx_ms_{0u};
    uint32_t last_dm_enable_ms_{0u};
    uint16_t fb_seq_{0u};
};

} // namespace bi
