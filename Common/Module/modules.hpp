/**
 * @file modules.hpp
 * @brief C++17 通用上层业务模块聚合：Chassis<KinT>、Gimbal、PowerControl<N>、ShootControl、CmdArbiter、LineControl 与 LqrEsoAxis。
 */

#pragma once

#include "chassis.hpp"
#include "cmd_arbiter.h"
#include "gimbal.hpp"
#include "line_control.h"
#include "lqr_eso_axis.h"
#include "power_control.hpp"
#include "shoot_control.h"

namespace jf {

class ShootControl {
public:
    bool Init(const shoot_ctrl_cfg_t &cfg) noexcept { return shoot_ctrl_init(&sc_, &cfg); }
    void ClearFault() noexcept { shoot_ctrl_clear_fault(&sc_); }
    void RequestBurst(uint16_t count) noexcept { shoot_ctrl_request_burst(&sc_, count); }
    void CancelBurst() noexcept { shoot_ctrl_cancel_burst(&sc_); }
    bool Step(const shoot_ctrl_in_t &in, float dt_s, shoot_ctrl_out_t &out) noexcept {
        return shoot_ctrl_step(&sc_, &in, dt_s, &out);
    }
    const shoot_ctrl_t &Raw() const noexcept { return sc_; }

private:
    shoot_ctrl_t sc_{};
};

class CmdArbiter {
public:
    bool Init(const cmd_arbiter_cfg_t &cfg = {}) noexcept { return cmd_arbiter_init(&arb_, &cfg); }
    void SetMode(cmd_ctrl_mode_t mode) noexcept { cmd_arbiter_set_mode(&arb_, mode); }
    cmd_output_t Update(const cmd_rc_input_t *dbus_in, const cmd_rc_input_t *vt13_in,
                        const cmd_ai_input_t *ai_in = nullptr) noexcept {
        cmd_output_t out{};
        cmd_arbiter_update(&arb_, dbus_in, vt13_in, ai_in, &out);
        return out;
    }

private:
    cmd_arbiter_t arb_{};
};

class LineControl {
public:
    bool Init(const line_ctrl_cfg_t &cfg) noexcept { return line_ctrl_init(&lc_, &cfg); }
    void Reset() noexcept { line_ctrl_reset(&lc_); }
    bool UpdateDual(float left_black, float right_black, float dt_s,
                    line_ctrl_out_t &out) noexcept {
        return line_ctrl_update_dual(&lc_, left_black, right_black, dt_s, &out);
    }

private:
    line_ctrl_t lc_{};
};

class LqrEsoAxis {
public:
    bool Init(const lqr_eso_axis_cfg_t &cfg) noexcept { return lqr_eso_axis_init(&ax_, &cfg); }
    void Reset(float pos, float vel) noexcept { lqr_eso_axis_reset(&ax_, pos, vel); }
    float Step(float ref_pos, float ref_vel, float ref_acc, float pos, float vel,
               float meas_vel_for_eso, float dt_s) noexcept {
        return lqr_eso_axis_step(&ax_, ref_pos, ref_vel, ref_acc, pos, vel, meas_vel_for_eso, dt_s);
    }
    const lqr_eso_axis_t &Raw() const noexcept { return ax_; }

private:
    lqr_eso_axis_t ax_{};
};

} // namespace jf
