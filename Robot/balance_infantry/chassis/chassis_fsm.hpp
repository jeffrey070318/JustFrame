/**
 * @file chassis_fsm.hpp
 * @brief 底盘三层状态机（Power / Mode / WorkMode）、异常漏桶分级保护与跳跃/自起阶段调度。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "chassis_params.hpp"
#include "robot_topics.hpp"

namespace bi {

enum class JumpPhase : uint8_t {
    Idle = 0u,
    Compress = 1u,
    Extend = 2u,
    Retract = 3u,
    Land = 4u,
    Return = 5u,
};

struct ChassisFsmInput {
    bool motors_ready{false};
    bool ins_valid{false};
    bool cmd_valid{false};
    bool cmd_enable{false};
    WorkMode req_work_mode{WorkMode::Depart};
    ActionCmd req_action{ActionCmd::None};
    uint8_t action_seq{0u};
    float pitch_rad{0.0f};
    float roll_rad{0.0f};
    bool both_air{false};
    uint32_t now_ms{0u};
};

struct ChassisFsmOutput {
    PowerState power{PowerState::Dead};
    ChassisMode mode{ChassisMode::Dead};
    WorkMode work_mode{WorkMode::Depart};
    ActionResult action_result{ActionResult::Idle};
    uint8_t phase{0u};
    bool output_allowed{false};
    bool warn_rescue{false};
    bool protection_active{false};
    bool recovery_avoid_request{false};
};

class ChassisFsm {
public:
    void Reset() noexcept {
        power_ = PowerState::Dead;
        mode_ = ChassisMode::Dead;
        work_mode_ = WorkMode::Depart;
        jump_phase_ = JumpPhase::Idle;
        ready_ticks_ = 0u;
        dead_bucket_ = 0u;
        phase_start_ms_ = 0u;
        last_action_seq_ = 0u;
    }

    ChassisFsmOutput Step(const ChassisFsmInput &in) noexcept {
        ChassisFsmOutput out{};

        /* 异常漏桶分级保护：瞬时抖动漏减，持续倾覆锁停。 */
        const float abs_p = std::fabs(in.pitch_rad);
        const float abs_r = std::fabs(in.roll_rad);
        const bool hard_fault = !in.ins_valid || !in.motors_ready ||
                                abs_p > ChassisPhysicalParams::kPitchDeadRad ||
                                abs_r > ChassisPhysicalParams::kRollDeadRad;
        if (hard_fault) {
            if (dead_bucket_ < 30u)
                dead_bucket_ += 3u;
        } else if (dead_bucket_ > 0u) {
            dead_bucket_ -= 1u;
        }
        const bool tripped = (dead_bucket_ >= 20u);

        /* Layer 1: Power 状态机（150 ms 连续就绪防抖）。 */
        if (tripped) {
            power_ = PowerState::Dead;
            ready_ticks_ = 0u;
        } else if (power_ == PowerState::Dead) {
            if (in.motors_ready && in.ins_valid) {
                ready_ticks_ += 1u;
                if (ready_ticks_ >= 150u)
                    power_ = PowerState::Ready;
            } else {
                ready_ticks_ = 0u;
            }
        } else if (power_ == PowerState::Ready) {
            if (in.cmd_valid && in.cmd_enable)
                power_ = PowerState::Working;
        } else if (!in.cmd_valid || !in.cmd_enable) {
            power_ = PowerState::Ready;
        }

        /* Layer 2: Mode 状态机。 */
        if (power_ != PowerState::Working) {
            mode_ = ChassisMode::Dead;
            jump_phase_ = JumpPhase::Idle;
        } else {
            if (mode_ == ChassisMode::Dead) {
                mode_ = ChassisMode::Mature;
                phase_start_ms_ = in.now_ms;
            }

            if (in.action_seq != last_action_seq_) {
                last_action_seq_ = in.action_seq;
                if (in.req_action == ActionCmd::Jump && mode_ == ChassisMode::Mature) {
                    mode_ = ChassisMode::Jump;
                    jump_phase_ = JumpPhase::Compress;
                    phase_start_ms_ = in.now_ms;
                } else if (in.req_action == ActionCmd::Recover && mode_ == ChassisMode::Mature) {
                    mode_ = ChassisMode::Recover;
                    phase_start_ms_ = in.now_ms;
                }
            }

            if (mode_ == ChassisMode::Jump) {
                const uint32_t elapsed = in.now_ms - phase_start_ms_;
                if (jump_phase_ == JumpPhase::Compress && elapsed >= 180u) {
                    jump_phase_ = JumpPhase::Extend;
                    phase_start_ms_ = in.now_ms;
                } else if (jump_phase_ == JumpPhase::Extend && (in.both_air || elapsed >= 160u)) {
                    jump_phase_ = JumpPhase::Retract;
                    phase_start_ms_ = in.now_ms;
                } else if (jump_phase_ == JumpPhase::Retract && (!in.both_air || elapsed >= 220u)) {
                    jump_phase_ = JumpPhase::Land;
                    phase_start_ms_ = in.now_ms;
                } else if (jump_phase_ == JumpPhase::Land && elapsed >= 260u) {
                    jump_phase_ = JumpPhase::Idle;
                    mode_ = ChassisMode::Mature;
                }
            } else if (mode_ == ChassisMode::Mature && in.both_air) {
                mode_ = ChassisMode::Flight;
                phase_start_ms_ = in.now_ms;
            } else if (mode_ == ChassisMode::Flight &&
                       (!in.both_air || (in.now_ms - phase_start_ms_) >= 480u)) {
                mode_ = ChassisMode::Mature;
            } else if (mode_ == ChassisMode::Recover && (in.now_ms - phase_start_ms_) >= 1500u) {
                mode_ = ChassisMode::Mature;
            }
        }

        /* Layer 3: WorkMode（Mature 下并行）。 */
        work_mode_ = (mode_ == ChassisMode::Mature) ? in.req_work_mode : WorkMode::Depart;

        out.power = power_;
        out.mode = mode_;
        out.work_mode = work_mode_;
        out.phase = static_cast<uint8_t>(jump_phase_);
        out.output_allowed = (power_ == PowerState::Working && !tripped);
        out.warn_rescue = (abs_p > ChassisPhysicalParams::kPitchWarnRad ||
                           abs_r > ChassisPhysicalParams::kRollWarnRad);
        out.protection_active = tripped;
        out.recovery_avoid_request = (mode_ == ChassisMode::Recover);
        out.action_result = (mode_ == ChassisMode::Jump || mode_ == ChassisMode::Recover)
                                ? ActionResult::Running
                                : ActionResult::Idle;
        return out;
    }

private:
    PowerState power_{PowerState::Dead};
    ChassisMode mode_{ChassisMode::Dead};
    WorkMode work_mode_{WorkMode::Depart};
    JumpPhase jump_phase_{JumpPhase::Idle};
    uint16_t ready_ticks_{0u};
    uint8_t dead_bucket_{0u};
    uint32_t phase_start_ms_{0u};
    uint8_t last_action_seq_{0u};
};

} // namespace bi
