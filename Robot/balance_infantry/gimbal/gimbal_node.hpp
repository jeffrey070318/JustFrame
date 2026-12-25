/**
 * @file gimbal_node.hpp
 * @brief 云台板顶层编排器：整合遥控、整机仲裁、云台/发射闭环、500 Hz 滑环通信、USB 视觉与蜂鸣器告警。
 */

#pragma once

#include <cstdint>
#include "board_protocol.hpp"
#include "bsp_usb.h"
#include "buzzer.hpp"
#include "emberprobe_view.hpp"
#include "flu_imu.hpp"
#include "gimbal_controller.hpp"
#include "gimbal_sysid.hpp"
#include "remote_mapper.hpp"
#include "shoot_controller.hpp"
#include "vision_protocol.hpp"
#include "yaw_lqr_eso.hpp"

namespace bi {

class GimbalNode {
public:
    void Init(RemoteKind remote_kind, bool enable_vision_usb) noexcept;

    void StepIns(uint32_t now_ms) noexcept;
    void StepControl(uint32_t now_ms, float dt_s) noexcept;
    void StepBoardComm(uint32_t now_ms) noexcept;
    void StepVision(uint32_t now_ms) noexcept;
    void StepFault(uint32_t now_ms) noexcept;

private:
    static void BoardCanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnBoardCanRx(const bsp_can_frame_t *frame) noexcept;

    static void UsbRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUsbRx(const uint8_t *data, uint16_t len) noexcept;

    FluImu imu_{};
    ImuFrame imu_frame_{};
    RemoteMapper remote_{};
    GimbalController gimbal_{};
    ShootController shoot_{};
    jf::Buzzer buzzer_{};

    bsp_can_dev_t *can_fast_gimbal_tx_{nullptr};
    bsp_can_dev_t *can_cmd_tx_{nullptr};
    BoardReassembly fb_reasm_{};

    VisionProtocol vision_proto_{false};
    VisionCommand vision_cmd_{};
    bool vision_enabled_{false};

    ChassisFastYaw fast_chassis_yaw_{};
    ChassisFeedback chassis_fb_{};
    ChassisCommand chassis_cmd_{};
    GimbalFeedback gimbal_fb_{};
    ShootFeedback shoot_fb_{};

    float yaw_target_rad_{0.0f};
    float pitch_target_rad_{0.0f};
    bool targets_inited_{false};

    uint16_t cmd_seq_{0u};
    uint8_t fast_gimbal_seq_{0u};
    uint8_t cmd_gen_{0u};
    uint8_t cmd_slice_idx_{kBoardSliceCount};
    uint8_t cmd_pkt_[kBoardPacketBytes]{};
    uint32_t last_cmd_tx_ms_{0u};
    uint32_t last_fast_tx_ms_{0u};
};

} // namespace bi
