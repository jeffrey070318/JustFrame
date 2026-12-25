/**
 * @file gimbal_node.cpp
 * @brief 云台板顶层编排器实现：遥控仲裁、云台/发射闭环、v8 滑环 CAN 通信、USB CDC 视觉与声光告警。
 */

#include "gimbal_node.hpp"

#include <cmath>
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "math_utils.hpp"

namespace bi {

namespace {

uint32_t ClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

void GimbalNode::Init(RemoteKind remote_kind, bool enable_vision_usb) noexcept {
    vision_enabled_ = enable_vision_usb;

    FluImuConfig icfg{};
    icfg.port = GimbalBoardMap::kGimbalImuPort;
    icfg.rotate_z_180 = true;
    (void)imu_.Init(icfg);

    RemoteMapperConfig rcfg{};
    rcfg.kind = remote_kind;
    rcfg.port = (remote_kind == RemoteKind::Vt13) ? GimbalBoardMap::kVt13Port
                                                  : GimbalBoardMap::kRemotePort;
    rcfg.chassis_only = false;
    (void)remote_.Init(rcfg);

    gimbal_.Init();
    shoot_.Init();

    /* 滑环 CAN2：0x311(250Hz TX) / 0x310(500Hz RX)，0x312(100Hz TX) / 0x313(50Hz RX)。 */
    bsp_can_dev_cfg_t c{};
    c.bus = GimbalBoardMap::kSlipRingBus;
    c.rx_mask = 0x7FFu;
    c.rx_cb = BoardCanRxThunk;
    c.ctx = this;

    c.tx_id = kCanIdFastGimbalYaw;
    c.rx_id = kCanIdFastYaw;
    can_fast_gimbal_tx_ = bsp_can_register(&c);

    c.tx_id = kCanIdCommand;
    c.rx_id = kCanIdFeedback;
    can_cmd_tx_ = bsp_can_register(&c);

    if (vision_enabled_) {
        bsp_usb_cfg_t ucfg{};
        ucfg.rx_cb = UsbRxThunk;
        ucfg.ctx = this;
        (void)bsp_usb_init(&ucfg);
    }

    jf::BuzzerConfig bcfg{};
    bcfg.timer_id = BOARD_PWM_BUZZER_TIMER;
    bcfg.channel = BOARD_PWM_BUZZER_CHANNEL;
    bcfg.clock_ms_fn = ClockMs;
    (void)buzzer_.Init(bcfg);
}

void GimbalNode::BoardCanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    if (ctx != nullptr)
        static_cast<GimbalNode *>(ctx)->OnBoardCanRx(frame);
}

void GimbalNode::OnBoardCanRx(const bsp_can_frame_t *frame) noexcept {
    if (frame == nullptr || frame->data == nullptr)
        return;
    const uint32_t now_ms = ClockMs();
    if (frame->id == kCanIdFastYaw) {
        (void)BoardProtocol::DecodeFastYaw(frame->data, frame->len, now_ms, fast_chassis_yaw_);
    } else if (frame->id == kCanIdFeedback) {
        if (BoardProtocol::ReceiveSlice(fb_reasm_, frame->data, frame->len,
                                        kBoardPacketFeedback, now_ms)) {
            (void)BoardProtocol::DecodeFeedback(fb_reasm_.data, fb_reasm_.started_ms, chassis_fb_);
        }
    }
}

void GimbalNode::UsbRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept {
    if (ctx != nullptr)
        static_cast<GimbalNode *>(ctx)->OnUsbRx(data, len);
}

void GimbalNode::OnUsbRx(const uint8_t *data, uint16_t len) noexcept {
    if (data == nullptr || len == 0u)
        return;
    const uint32_t now_ms = ClockMs();
    for (uint16_t i = 0u; i < len; ++i) {
        VisionCommand rx{};
        if (vision_proto_.FeedByte(data[i], rx, now_ms))
            vision_cmd_ = rx;
    }
}

void GimbalNode::StepIns(uint32_t now_ms) noexcept {
    (void)imu_.Poll(imu_frame_, now_ms);
}

void GimbalNode::StepControl(uint32_t now_ms, float dt_s) noexcept {
    const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.002f;
    const RemoteInput rc = remote_.Poll(now_ms);

    const bool chassis_link_ok = chassis_fb_.valid &&
                                 (now_ms - chassis_fb_.timestamp_ms) <= kBoardLinkTimeoutMs;
    const bool vision_ok = vision_cmd_.valid && (now_ms - vision_cmd_.timestamp_ms) <= 100u;

    /* 1. 云台目标生成（自起避让 > 视觉自瞄 > 手动摇杆）。 */
    GimbalCommand gcmd{};
    gcmd.timestamp_ms = now_ms;
    gcmd.valid = rc.online;

    if (!rc.online || !rc.enable_gimbal) {
        gcmd.mode = GimbalMode::Relax;
        targets_inited_ = false;
    } else if (chassis_link_ok && chassis_fb_.recovery_avoid_request) {
        gcmd.mode = GimbalMode::Avoid;
        gcmd.avoid_hold_passive = !chassis_fb_.recovery_turret_clear;
        gcmd.avoid_pitch_level = chassis_fb_.recovery_turret_clear;
    } else {
        gcmd.mode = imu_frame_.valid ? GimbalMode::Imu : GimbalMode::Encoder;
        if (!targets_inited_) {
            yaw_target_rad_ = imu_frame_.valid ? imu_frame_.yaw_total_rad : gimbal_fb_.yaw_enc_rad;
            pitch_target_rad_ = imu_frame_.valid ? imu_frame_.pitch_rad : gimbal_fb_.pitch_enc_rad;
            targets_inited_ = true;
        }
        if (rc.auto_aim && vision_ok && vision_cmd_.tracking) {
            yaw_target_rad_ = vision_cmd_.yaw_rad;
            pitch_target_rad_ = vision_cmd_.pitch_rad;
            gcmd.yaw_vel_ff_rad_s = vision_cmd_.yaw_vel_rad_s;
            gcmd.pitch_vel_ff_rad_s = vision_cmd_.pitch_vel_rad_s;
        } else {
            yaw_target_rad_ += rc.gimbal_yaw_delta * GimbalParams::kYawStickRateRadS * dt;
            pitch_target_rad_ = jf::Clamp(
                pitch_target_rad_ + rc.gimbal_pitch_delta * GimbalParams::kPitchStickRateRadS * dt,
                GimbalParams::kPitchMinRad, GimbalParams::kPitchMaxRad);
        }
        gcmd.yaw_target_rad = yaw_target_rad_;
        gcmd.pitch_target_rad = pitch_target_rad_;
    }

    const float chassis_wz = fast_chassis_yaw_.valid ? fast_chassis_yaw_.yaw_rate_rad_s : 0.0f;
    gimbal_fb_ = gimbal_.Step(gcmd, imu_frame_, chassis_wz, now_ms, dt);

    /* 2. 发射命令与裁判热量平滑限频。 */
    ShootCommand scmd{};
    scmd.timestamp_ms = now_ms;
    scmd.valid = rc.online;
    scmd.friction_on = rc.friction_on;
    scmd.single_seq = rc.fire_single_seq;
    scmd.permit_fire = rc.online && rc.enable_gimbal &&
                       (!chassis_link_ok || !chassis_fb_.referee_shoot_valid ||
                        chassis_fb_.referee_shooter_power);
    if (chassis_link_ok && chassis_fb_.referee_shoot_valid &&
        chassis_fb_.referee_cooling_limit > 0u) {
        const float remain = static_cast<float>(chassis_fb_.referee_cooling_limit) -
                             static_cast<float>(chassis_fb_.referee_heat);
        if (remain <= 10.0f) {
            scmd.permit_fire = false;
        } else if (remain < 40.0f) {
            scmd.heat_scale = jf::Clamp(remain / 40.0f, 0.30f, 1.0f);
        }
    }
    if (rc.fire_burst || (rc.auto_aim && vision_ok && vision_cmd_.fire))
        scmd.fire_mode = FireMode::Burst;
    else if (rc.fire_single)
        scmd.fire_mode = FireMode::Single;

    shoot_fb_ = shoot_.Step(scmd, now_ms, dt);
    jf::DjiMotor::FlushAll();

    /* 3. 汇总发往底盘的 100 Hz 命令结构。 */
    chassis_cmd_.sequence = ++cmd_seq_;
    chassis_cmd_.timestamp_ms = now_ms;
    chassis_cmd_.remote_timestamp_ms = rc.timestamp_ms;
    chassis_cmd_.gimbal_yaw_timestamp_ms = gimbal_fb_.timestamp_ms;
    chassis_cmd_.action_seq = rc.action_seq;
    chassis_cmd_.stop_seq = rc.stop_seq;
    chassis_cmd_.forward = rc.chassis_forward;
    chassis_cmd_.turn = rc.chassis_turn;
    chassis_cmd_.height = rc.chassis_height;
    chassis_cmd_.gimbal_yaw_rad = gimbal_fb_.yaw_enc_rad;
    chassis_cmd_.gimbal_pitch_rad = gimbal_fb_.pitch_enc_rad;
    chassis_cmd_.work_mode = rc.work_mode;
    chassis_cmd_.action = rc.action;
    chassis_cmd_.health = rc.online ? SystemHealth::Ok : SystemHealth::Fault;
    chassis_cmd_.valid = rc.online;
    chassis_cmd_.remote_fresh = rc.online;
    chassis_cmd_.enable = rc.enable_chassis;
    chassis_cmd_.follow_sideways = rc.follow_sideways;
    chassis_cmd_.ui_redraw = rc.ui_redraw;
    chassis_cmd_.gimbal_req = rc.enable_gimbal;
    chassis_cmd_.gimbal_imu_ready = gimbal_fb_.imu_ready;
    chassis_cmd_.gimbal_valid = gimbal_fb_.valid;
    chassis_cmd_.recovery_clearance = gimbal_fb_.avoid_cleared;
    chassis_cmd_.gimbal_avoid_passive = (gcmd.mode == GimbalMode::Avoid && gcmd.avoid_hold_passive);
    chassis_cmd_.pitch_valid = gimbal_fb_.pitch_online;
    chassis_cmd_.ui_autofire = rc.auto_aim ? 2u : 1u;
    chassis_cmd_.ui_tracking = (vision_ok && vision_cmd_.tracking) ? 2u : 1u;
    chassis_cmd_.ui_friction = shoot_fb_.friction_ready ? 2u : 1u;
    chassis_cmd_.ui_firing = shoot_fb_.firing ? 2u : 1u;
}

void GimbalNode::StepBoardComm(uint32_t now_ms) noexcept {
    if (can_fast_gimbal_tx_ == nullptr || can_cmd_tx_ == nullptr)
        return;

    /* 250 Hz 云台偏航角快通道 0x311。 */
    if ((now_ms - last_fast_tx_ms_) >= 4u) {
        last_fast_tx_ms_ = now_ms;
        uint8_t fast_frame[8]{};
        if (BoardProtocol::EncodeFastGimbalYaw(fast_frame, chassis_cmd_, ++fast_gimbal_seq_, now_ms))
            (void)bsp_can_send(can_fast_gimbal_tx_, fast_frame, 8u, 0u);
    }

    /* 100 Hz 命令主包 0x312（28 B = 4 帧，每拍最多发 2 帧）。 */
    if (cmd_slice_idx_ >= kBoardSliceCount && (now_ms - last_cmd_tx_ms_) >= 10u) {
        if (BoardProtocol::EncodeCommand(cmd_pkt_, chassis_cmd_, now_ms)) {
            cmd_gen_ = static_cast<uint8_t>((cmd_gen_ + 1u) & 0x0Fu);
            cmd_slice_idx_ = 0u;
            last_cmd_tx_ms_ = now_ms;
        }
    }
    for (uint8_t sent = 0u; sent < 2u && cmd_slice_idx_ < kBoardSliceCount; ++sent) {
        uint8_t slice[8]{};
        BoardProtocol::PackSlice(cmd_pkt_, cmd_gen_, cmd_slice_idx_, slice);
        if (bsp_can_send(can_cmd_tx_, slice, 8u, 0u) != BSP_OK)
            break;
        cmd_slice_idx_ += 1u;
    }
}

void GimbalNode::StepVision(uint32_t now_ms) noexcept {
    if (!vision_enabled_ || !bsp_usb_is_ready() || bsp_usb_is_tx_busy())
        return;

    VisionTxPacket tx{};
    tx.mode = 1u;
    tx.foe_color = (chassis_fb_.referee_robot_id >= 100u) ? 1u : 0u;
    tx.yaw_deg = imu_frame_.yaw_rad * jf::kRadToDeg;
    tx.pitch_deg = imu_frame_.pitch_rad * jf::kRadToDeg;
    tx.bullet_speed_m_s = (chassis_fb_.referee_bullet_speed > 1.0f)
                              ? chassis_fb_.referee_bullet_speed
                              : 24.0f;
    tx.game_process = chassis_fb_.referee_game_progress;
    for (int i = 0; i < 4; ++i)
        tx.quat[i] = imu_frame_.quat[i];
    tx.time_s = static_cast<float>(now_ms) * 1e-3f;

    uint8_t buf[kVisionTxDbgBytes]{};
    const std::size_t n = VisionProtocol::EncodeTx(tx, buf, sizeof(buf), false);
    if (n > 0u)
        (void)bsp_usb_transmit(buf, static_cast<uint16_t>(n));
}

void GimbalNode::StepFault(uint32_t) noexcept {
    buzzer_.Poll();
}

} // namespace bi
