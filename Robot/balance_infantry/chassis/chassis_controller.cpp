/**
 * @file chassis_controller.cpp
 * @brief 6DOF 轮腿平衡底盘 1 kHz 控制闭环、双板滑环通信与功率限幅实现。
 */

#include "chassis_controller.hpp"

#include <cmath>
#include "balance_gain6.hpp"
#if defined(BI_BALANCE_MODEL) && (BI_BALANCE_MODEL == 10)
#include "balance_model10_data.hpp"
#endif
#include "bsp_dwt.h"
#include "math_utils.hpp"
#include "power_limit.hpp"

namespace bi {

void ChassisController::Init(bool standalone_one_board) noexcept {
    standalone_ = standalone_one_board;

    FluImuConfig imu_cfg{};
    imu_cfg.port = ChassisBoardMap::kBodyImuPort;
    imu_cfg.swap_roll_pitch = true;
    (void)imu_.Init(imu_cfg);

    for (uint8_t i = 0u; i < 4u; ++i) {
        jf::DmMotorConfig cfg{};
        cfg.bus = ChassisBoardMap::kJointBus;
        cfg.tx_id = ChassisBoardMap::kJointTxId[i];
        cfg.rx_id = ChassisBoardMap::kJointRxId[i];
        cfg.mode = jf::DmMotorMode::Mit;
        cfg.limits = kDm8009RealLimits;
        cfg.torque_limit_nm = ChassisPhysicalParams::kJointTorqueMaxNm;
        cfg.zero_offset_rad = ChassisBoardMap::kJointZeroTrimRad[i];
        cfg.reverse = (ChassisBoardMap::kJointSign[i] < 0.0f);
        cfg.daemon_timeout_ms = 100u;
        cfg.daemon_group = 2u;
        (void)joints_[i].Init(cfg);
    }

    for (uint8_t i = 0u; i < 2u; ++i) {
        jf::DjiMotorConfig cfg{};
        cfg.bus = ChassisBoardMap::kWheelBus;
        cfg.motor_id = ChassisBoardMap::kWheelId[i];
        cfg.type = jf::DjiMotorType::M3508;
        cfg.gear_ratio = ChassisPhysicalParams::kWheelGearRatio;
        cfg.reverse = ChassisBoardMap::kWheelReverse[i];
        cfg.daemon_timeout_ms = 100u;
        cfg.daemon_group = 2u;
        (void)wheels_[i].Init(cfg);
    }

    jf::SupercapConfig cap_cfg{};
    cap_cfg.bus = ChassisBoardMap::kSupercapBus;
    cap_cfg.daemon_timeout_ms = 500u;
    cap_cfg.daemon_group = 3u;
    (void)supercap_.Init(cap_cfg);

    jf::RefereeConfig ref_cfg{};
    ref_cfg.port = ChassisBoardMap::kRefereePort;
    ref_cfg.daemon_timeout_ms = 1000u;
    ref_cfg.daemon_group = 3u;
    (void)referee_.Init(ref_cfg);
    ui_app_.Init(referee_);

    HeaveRollMpc::Config mcfg{};
    mcfg.mass_kg = ChassisPhysicalParams::kBodyMassKg;
    hr_mpc_.Init(mcfg);

    if (!standalone_) {
        bsp_can_dev_cfg_t c{};
        c.bus = ChassisBoardMap::kBoardCommBus;
        c.rx_mask = 0x7FFu;
        c.rx_cb = BoardCanRxThunk;
        c.ctx = this;

        c.tx_id = kCanIdFastYaw;
        c.rx_id = kCanIdFastGimbalYaw;
        can_fast_yaw_ = bsp_can_register(&c);
        can_fast_gimbal_rx_ = can_fast_yaw_;

        c.tx_id = kCanIdFeedback;
        c.rx_id = kCanIdCommand;
        can_fb_tx_ = bsp_can_register(&c);
        can_cmd_rx_ = can_fb_tx_;
    }

    leg_helper_.Init();
    for (int i = 0; i < 2; ++i) {
        jf::PidConfig lcfg{};
        lcfg.kp = 2400.0f;
        lcfg.ki = ChassisPhysicalParams::kGasSpringEnable ? 600.0f : 0.0f;
        lcfg.kd = 120.0f;
        lcfg.max_out = 120.0f;
        lcfg.integral.limit = 30.0f;
        (void)leg_pid_[i].Init(lcfg);
        (void)wheel_notch_[i].InitNotch(1000.0f, ChassisPhysicalParams::kWheelNotchFreqHz,
                                        ChassisPhysicalParams::kWheelNotchFreqHz /
                                            ChassisPhysicalParams::kWheelNotchQ);
    }

    jf::PidConfig rcfg{};
    rcfg.kp = 550.0f;
    rcfg.kd = 24.0f;
    rcfg.max_out = 85.0f;
    (void)roll_pid_.Init(rcfg);

    jf::PidConfig scfg{};
    scfg.kp = 28.0f;
    scfg.kd = 1.8f;
    scfg.max_out = 15.0f;
    (void)split_pid_.Init(scfg);

    jf::PidConfig ycfg{};
    ycfg.kp = 4.5f;
    ycfg.kd = 0.25f;
    ycfg.max_out = 3.5f;
    (void)yaw_pid_.Init(ycfg);

    observer_.Reset();
    fsm_.Reset();
}

void ChassisController::BoardCanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    if (ctx != nullptr)
        static_cast<ChassisController *>(ctx)->OnBoardCanRx(frame);
}

void ChassisController::OnBoardCanRx(const bsp_can_frame_t *frame) noexcept {
    if (frame == nullptr || frame->data == nullptr)
        return;
    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (frame->id == kCanIdFastGimbalYaw) {
        (void)BoardProtocol::DecodeFastGimbalYaw(frame->data, frame->len, now_ms, fast_gimbal_);
    } else if (frame->id == kCanIdCommand) {
        if (BoardProtocol::ReceiveSlice(cmd_reasm_, frame->data, frame->len,
                                        kBoardPacketCommand, now_ms)) {
            (void)BoardProtocol::DecodeCommand(cmd_reasm_.data, cmd_reasm_.started_ms, cmd_);
        }
    }
}

void ChassisController::InjectLocalCommand(const ChassisCommand &cmd) noexcept {
    cmd_ = cmd;
}

void ChassisController::StepIns(uint32_t now_ms) noexcept {
    (void)imu_.Poll(imu_frame_, now_ms);
}

void ChassisController::StepControl(uint32_t now_ms, float dt_s) noexcept {
    const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.001f;

    /* 1. 电机与传感器采样及在线状态统计。 */
    uint8_t offline_mask = 0u;
    uint8_t joint_fault = 0u;
    uint8_t joint_disabled = 0u;
    jf::DmMotorState jst[4]{};
    for (uint8_t i = 0u; i < 4u; ++i) {
        jst[i] = joints_[i].GetState();
        if (!jst[i].online)
            offline_mask |= static_cast<uint8_t>(1u << i);
        if (jst[i].err_state == jf::DmMotorStateCode::Disabled)
            joint_disabled |= static_cast<uint8_t>(1u << i);
        else if (jst[i].err_state != jf::DmMotorStateCode::Enabled &&
                 jst[i].err_state != jf::DmMotorStateCode::Unknown)
            joint_fault |= static_cast<uint8_t>(1u << i);
    }

    jf::DjiMotorState wst[2]{};
    for (uint8_t i = 0u; i < 2u; ++i) {
        wst[i] = wheels_[i].GetState();
        if (!wst[i].online)
            offline_mask |= static_cast<uint8_t>(1u << (4u + i));
    }

    const bool ins_ok = imu_frame_.valid && (now_ms - imu_frame_.timestamp_ms) <= kInsTimeoutMs;
    const bool cmd_ok = cmd_.valid && (now_ms - cmd_.timestamp_ms) <= kBoardLinkTimeoutMs;

    /* 2. 双腿运动学与触地估计。 */
    for (int leg = 0; leg < 2; ++leg) {
        const int idx1 = leg * 2;
        const int idx4 = leg * 2 + 1;
        (void)leg_helper_.Update(legs_[leg],
                                 jst[idx1].pos_rad, jst[idx4].pos_rad,
                                 jst[idx1].vel_rad_s, jst[idx4].vel_rad_s,
                                 imu_frame_.pitch_rad, imu_frame_.dpitch_rad_s,
                                 imu_frame_.accel_m_s2[2],
                                 jst[idx1].torque_nm, jst[idx4].torque_nm, dt);
    }

    /* 3. 双轮同步门控纵向速度观测。 */
    const float v_r = wst[0].vel_rad_s * ChassisPhysicalParams::kWheelRadiusM;
    const float v_l = wst[1].vel_rad_s * ChassisPhysicalParams::kWheelRadiusM;
    const ChassisObserveState obs = observer_.Update(
        imu_frame_.accel_m_s2[0], imu_frame_.pitch_rad, v_r, v_l,
        legs_[0].take_off, legs_[1].take_off, dt);

    /* 4. 三层状态机步进。 */
    ChassisFsmInput fin{};
    fin.motors_ready = (offline_mask == 0u && joint_fault == 0u);
    fin.ins_valid = ins_ok;
    fin.cmd_valid = cmd_ok;
    fin.cmd_enable = cmd_ok && cmd_.enable && !cmd_.inhibited;
    fin.req_work_mode = cmd_.work_mode;
    fin.req_action = cmd_.action;
    fin.action_seq = cmd_.action_seq;
    fin.pitch_rad = imu_frame_.pitch_rad;
    fin.roll_rad = imu_frame_.roll_rad;
    fin.both_air = obs.both_air;
    fin.now_ms = now_ms;
    const ChassisFsmOutput fout = fsm_.Step(fin);

    /* 5. 控制律求解或安全卸力。 */
    float wheel_t_nm[2]{0.0f, 0.0f};
    float joint_t_nm[4]{0.0f, 0.0f, 0.0f, 0.0f};

    if (!fout.output_allowed) {
        observer_.ResetPosition();
        yaw_target_rad_ = imu_frame_.yaw_total_rad;
        for (int i = 0; i < 2; ++i) {
            leg_pid_[i].Reset();
            wheel_notch_[i].Reset();
        }
        roll_pid_.Reset();
        split_pid_.Reset();
        yaw_pid_.Reset();

        /* 50 ms 节流尝试自动重使能失能关节（非过温故障）。 */
        if ((now_ms - last_dm_enable_ms_) >= 50u) {
            last_dm_enable_ms_ = now_ms;
            for (uint8_t i = 0u; i < 4u; ++i) {
                if (jst[i].err_state == jf::DmMotorStateCode::Disabled)
                    (void)joints_[i].Enable();
            }
        }
    } else {
        /* 目标腿长（危险预警自动降重心至 0.18 m，跳跃阶段按阶段覆写）。 */
        float l_ref = ChassisPhysicalParams::kNominalLegLenM + cmd_.height * 0.07f;
        if (fout.warn_rescue)
            l_ref = ChassisPhysicalParams::kWarnRescueLegLenM;
        if (fout.mode == ChassisMode::Jump) {
            const auto jp = static_cast<JumpPhase>(fout.phase);
            if (jp == JumpPhase::Compress)
                l_ref = ChassisPhysicalParams::kMinLegLenM + 0.01f;
            else if (jp == JumpPhase::Extend)
                l_ref = ChassisPhysicalParams::kMaxLegLenM - 0.01f;
            else if (jp == JumpPhase::Retract)
                l_ref = ChassisPhysicalParams::kMinLegLenM + 0.02f;
        }
        target_leg_len_m_ = jf::Clamp(l_ref, ChassisPhysicalParams::kMinLegLenM,
                                      ChassisPhysicalParams::kMaxLegLenM);

        const float v_ref = cmd_.forward * ChassisPhysicalParams::kMaxForwardVelMps;
        if (std::fabs(v_ref) > 0.05f)
            observer_.ResetPosition();

        /* 航向与小陀螺控制。 */
        float wz_ref = cmd_.turn * ChassisPhysicalParams::kMaxTurnRateRadS;
        if (fout.work_mode == WorkMode::Follow && fast_gimbal_.valid) {
            const float yaw_err = jf::WrapRad(fast_gimbal_.gimbal_yaw_rad);
            wz_ref = yaw_pid_.Update(0.0f, -yaw_err, dt);
        } else if (fout.work_mode == WorkMode::Gyro) {
            wz_ref = 5.0f;
        }
        const float turn_t = jf::Clamp((wz_ref - imu_frame_.dyaw_rad_s) * 0.8f, -2.5f, 2.5f);

        /* 横滚与防劈叉附加环。 */
        const float roll_f = roll_pid_.Update(0.0f, imu_frame_.roll_rad, dt);
        const float split_tp = split_pid_.Update(legs_[0].theta_rad, legs_[1].theta_rad, dt);

        /* 6DOF 双腿独立 LQR + 7.9 Hz 轮矩陷波 + VMC 映射。 */
        const float g_half = 0.5f * ChassisPhysicalParams::kBodyMassKg *
                             ChassisPhysicalParams::kGravity;
        const float com_tp_ff = 0.5f * ChassisPhysicalParams::kBodyMassKg *
                                ChassisPhysicalParams::kGravity *
                                ChassisPhysicalParams::kComForwardM;

#if defined(BI_BALANCE_MODEL) && (BI_BALANCE_MODEL == 10)
        /* 10DOF 稀疏 20x20 增益调度表 + 200 Hz 高度-横滚伴随 FISTA MPC。 */
        const auto sched = BalanceLqr10::Lookup(
            balance10_board_left, sizeof(balance10_board_left) / sizeof(float),
            balance10_board_right, sizeof(balance10_board_right) / sizeof(float),
            balance10_board_nodes, legs_[1].l0_m, legs_[0].l0_m);
        if (++mpc_div_ >= 5u) {
            mpc_div_ = 0u;
            const float h_avg = 0.5f * (legs_[0].l0_m + legs_[1].l0_m);
            const float dh_avg = 0.5f * (legs_[0].dl0_m_s + legs_[1].dl0_m_s);
            mpc_force_n_ = hr_mpc_.Solve(
                {imu_frame_.roll_rad, imu_frame_.droll_rad_s, h_avg, dh_avg},
                {0.0f, 0.0f, target_leg_len_m_, 0.0f});
        }
        std::array<float, kBal10Nu> u10{};
        const std::array<float, kBal10Nx> x_meas{
            obs.pos_m, obs.vel_m_s, imu_frame_.yaw_rad, imu_frame_.dyaw_rad_s,
            legs_[1].theta_rad, legs_[1].dtheta_rad_s, legs_[0].theta_rad, legs_[0].dtheta_rad_s,
            imu_frame_.pitch_rad, imu_frame_.dpitch_rad_s};
        const std::array<float, kBal10Nx> x_ref{
            0.0f, v_ref, imu_frame_.yaw_rad, wz_ref,
            0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        const std::array<float, kBal10Nu> u_lim{
            ChassisPhysicalParams::kWheelTorqueMaxNm, ChassisPhysicalParams::kWheelTorqueMaxNm,
            ChassisPhysicalParams::kJointTorqueMaxNm, ChassisPhysicalParams::kJointTorqueMaxNm};
        if (BalanceLqr10::Compute(sched, x_meas, x_ref, u_lim, u10)) {
            wheel_t_nm[1] = wheel_notch_[1].Update(u10[0]);
            wheel_t_nm[0] = wheel_notch_[0].Update(u10[1]);
            for (int leg = 0; leg < 2; ++leg) {
                const float f_ax = sched.axial_ff[leg == 0 ? 1 : 0] + mpc_force_n_[leg];
                const float tp_leg = (leg == 0) ? u10[3] : u10[2];
                float t1 = 0.0f, t2 = 0.0f, sc = 1.0f;
                (void)ChassisLeg::MapForceToJoint(legs_[leg], f_ax, tp_leg, t1, t2, sc);
                joint_t_nm[leg * 2] = t1;
                joint_t_nm[leg * 2 + 1] = t2;
            }
        }
#else
        for (int leg = 0; leg < 2; ++leg) {
            float k[2][6]{};
            EvalBalance6LqrGain(legs_[leg].l0_m, legs_[leg].take_off, k);

            const float err[6] = {
                0.0f - legs_[leg].theta_rad,
                0.0f - legs_[leg].dtheta_rad_s,
                0.0f - obs.pos_m,
                v_ref - obs.vel_m_s,
                0.0f - imu_frame_.pitch_rad,
                0.0f - imu_frame_.dpitch_rad_s,
            };

            float t_wheel = 0.0f;
            float tp_hip = com_tp_ff;
            for (int c = 0; c < 6; ++c) {
                t_wheel += k[0][c] * err[c];
                tp_hip += k[1][c] * err[c];
            }

            t_wheel = wheel_notch_[leg].Update(t_wheel);
            t_wheel += (leg == 0) ? turn_t : -turn_t;
            wheel_t_nm[leg] = jf::Clamp(t_wheel, -ChassisPhysicalParams::kWheelTorqueMaxNm,
                                        ChassisPhysicalParams::kWheelTorqueMaxNm);

            const float f_leg = leg_pid_[leg].Update(target_leg_len_m_, legs_[leg].l0_m, dt);
            const float cos_t = std::fmax(std::cos(legs_[leg].theta_rad), 0.5f);
            const float f_axial = (g_half / cos_t) + f_leg + ((leg == 0) ? -roll_f : roll_f);
            const float tp_total = tp_hip + ((leg == 0) ? -split_tp : split_tp);

            float t1 = 0.0f;
            float t2 = 0.0f;
            float scale = 1.0f;
            (void)ChassisLeg::MapForceToJoint(legs_[leg], f_axial, tp_total, t1, t2, scale);
            joint_t_nm[leg * 2] = t1;
            joint_t_nm[leg * 2 + 1] = t2;
        }
#endif
    }

    /* 6. 双轮无再生制动功率限幅（PowerLimit no_regen=true）并合帧下发。 */
    float wheel_cur_a[2]{
        wheel_t_nm[0] / 0.30f,
        wheel_t_nm[1] / 0.30f,
    };
    const float wheel_spd[2]{wst[0].vel_rad_s, wst[1].vel_rad_s};
    const jf::RefereeState ref_st = referee_.State();
    const jf::SupercapState cap_st = supercap_.State();
    if (BI_WHEEL_POWER_MODE == 2 && fout.output_allowed) {
        float budget_w = (ref_st.online && ref_st.robot_status.chassis_power_limit_w > 0u)
                             ? static_cast<float>(ref_st.robot_status.chassis_power_limit_w)
                             : 60.0f;
        if (cap_st.online && cap_st.output_enabled && cap_st.energy_ratio > 0.25f)
            budget_w += 40.0f;
        const jf::PowerMotorModel models[2]{
            ChassisPhysicalParams::kWheelPowerModel,
            ChassisPhysicalParams::kWheelPowerModel,
        };
        const auto pres = jf::PowerLimit::Solve(models, wheel_cur_a, wheel_spd, 2u, budget_w, true);
        if (pres.state == jf::PowerLimitState::Scaled ||
            pres.state == jf::PowerLimitState::Infeasible) {
            wheel_cur_a[0] = pres.scaled_current_a[0];
            wheel_cur_a[1] = pres.scaled_current_a[1];
        }
    }

    for (int i = 0; i < 2; ++i) {
        const float raw = jf::Clamp(wheel_cur_a[i] * 0.30f * ChassisPhysicalParams::kWheelNmToRaw *
                                        ChassisBoardMap::kWheelOutputSign[i],
                                    -ChassisPhysicalParams::kWheelRawMax,
                                    ChassisPhysicalParams::kWheelRawMax);
        wheels_[i].SetRaw(fout.output_allowed ? static_cast<int16_t>(raw) : static_cast<int16_t>(0));
    }
    jf::DjiMotor::FlushAll();

    uint8_t tx_fault_mask = 0u;
    for (uint8_t i = 0u; i < 4u; ++i) {
        const bsp_status_t st = joints_[i].SendTorque(fout.output_allowed ? joint_t_nm[i] : 0.0f);
        if (st != BSP_OK)
            tx_fault_mask |= static_cast<uint8_t>(1u << i);
    }

    /* 7. 更新底盘反馈快照。 */
    feedback_.sequence = ++fb_seq_;
    feedback_.timestamp_ms = now_ms;
    feedback_.power = fout.power;
    feedback_.mode = fout.mode;
    feedback_.work_mode = fout.work_mode;
    feedback_.action_result = fout.action_result;
    feedback_.phase = fout.phase;
    feedback_.valid = true;
    feedback_.ready = (fout.power != PowerState::Dead);
    feedback_.enabled = (fout.power == PowerState::Working);
    feedback_.output_allowed = fout.output_allowed;
    feedback_.take_off[0] = legs_[0].take_off;
    feedback_.take_off[1] = legs_[1].take_off;
    feedback_.ins_offline = !ins_ok;
    feedback_.protection_active = fout.protection_active;
    feedback_.motor_offline_mask = offline_mask;
    feedback_.joint_fault_mask = joint_fault;
    feedback_.joint_disabled_mask = joint_disabled;
    feedback_.joint_tx_fault_mask = tx_fault_mask;
    feedback_.recovery_avoid_request = fout.recovery_avoid_request;
    feedback_.yaw_rate_rad_s = imu_frame_.dyaw_rad_s;
    feedback_.yaw_rate_timestamp_ms = imu_frame_.timestamp_ms;
    feedback_.yaw_rate_valid = ins_ok;

    feedback_.referee_shoot_valid = ref_st.online;
    feedback_.referee_shooter_power = (ref_st.robot_status.power_output_bits & 0x04u) != 0u;
    feedback_.referee_robot_id = ref_st.robot_status.robot_id;
    feedback_.referee_game_progress = ref_st.game_status.game_type_and_progress >> 4;
    feedback_.referee_heat = ref_st.power_heat.shooter_17mm_1_heat;
    feedback_.referee_cooling_limit = ref_st.robot_status.shooter_heat_limit;
    feedback_.referee_cooling_rate = ref_st.robot_status.shooter_cooling_value;
    feedback_.referee_heat_seq = static_cast<uint8_t>(ref_st.power_heat_seq & 0xFFu);
    feedback_.referee_bullet_speed = ref_st.shoot.initial_speed_m_s;
    feedback_.referee_bullet_speed_seq = static_cast<uint8_t>(ref_st.shoot_data_seq & 0x0Fu);
    feedback_.referee_timestamp_ms = ref_st.last_rx_ms;

    telemetry_.timestamp_ms = now_ms;
    telemetry_.power = static_cast<uint8_t>(fout.power);
    telemetry_.mode = static_cast<uint8_t>(fout.mode);
    telemetry_.work_mode = static_cast<uint8_t>(fout.work_mode);
    telemetry_.offline_mask = offline_mask;
    telemetry_.pitch_rad = imu_frame_.pitch_rad;
    telemetry_.roll_rad = imu_frame_.roll_rad;
    telemetry_.yaw_rate_rad_s = imu_frame_.dyaw_rad_s;
    telemetry_.vel_m_s = obs.vel_m_s;
    telemetry_.leg_len_r_m = legs_[0].l0_m;
    telemetry_.leg_len_l_m = legs_[1].l0_m;
    telemetry_.theta_r_rad = legs_[0].theta_rad;
    telemetry_.theta_l_rad = legs_[1].theta_rad;
    telemetry_.fn_r_n = legs_[0].fn_filtered_n;
    telemetry_.fn_l_n = legs_[1].fn_filtered_n;
    telemetry_.take_off_r = legs_[0].take_off ? 1u : 0u;
    telemetry_.take_off_l = legs_[1].take_off ? 1u : 0u;
    telemetry_.cap_energy_ratio = cap_st.energy_ratio;
    telemetry_.ref_power_limit_w = static_cast<float>(ref_st.robot_status.chassis_power_limit_w);
}

void ChassisController::StepAux(uint32_t now_ms) noexcept {
#if defined(BI_ENABLE_REFEREE_UI) && BI_ENABLE_REFEREE_UI
    ui_app_.Update(cmd_, feedback_, now_ms);
#else
    (void)now_ms;
#endif
}

void ChassisController::StepBoardComm(uint32_t now_ms) noexcept {
    if (standalone_ || can_fast_yaw_ == nullptr || can_fb_tx_ == nullptr)
        return;

    /* 500 Hz 偏航角速度快通道 0x310。 */
    uint8_t fast_frame[8]{};
    if (BoardProtocol::EncodeFastYaw(fast_frame, feedback_, ++fast_yaw_seq_, now_ms))
        (void)bsp_can_send(can_fast_yaw_, fast_frame, 8u, 0u);

    /* 50 Hz 主反馈包 0x313（28 B = 4 帧，每拍最多发 2 帧）。 */
    if (fb_slice_idx_ >= kBoardSliceCount && (now_ms - last_fb_tx_ms_) >= 20u) {
        if (BoardProtocol::EncodeFeedback(fb_pkt_, feedback_, now_ms)) {
            fb_gen_ = static_cast<uint8_t>((fb_gen_ + 1u) & 0x0Fu);
            fb_slice_idx_ = 0u;
            last_fb_tx_ms_ = now_ms;
        }
    }
    for (uint8_t sent = 0u; sent < 2u && fb_slice_idx_ < kBoardSliceCount; ++sent) {
        uint8_t slice[8]{};
        BoardProtocol::PackSlice(fb_pkt_, fb_gen_, fb_slice_idx_, slice);
        if (bsp_can_send(can_fb_tx_, slice, 8u, 0u) != BSP_OK)
            break;
        fb_slice_idx_ += 1u;
    }
}

} // namespace bi
