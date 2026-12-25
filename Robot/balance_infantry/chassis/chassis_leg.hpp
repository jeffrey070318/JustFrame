/**
 * @file chassis_leg.hpp
 * @brief 基于 jf::FiveBar 的单腿运动学、气弹簧被动推力与触地支持力迟滞检测。
 */

#pragma once

#include <cmath>
#include "chassis_params.hpp"
#include "five_bar.hpp"

namespace bi {

struct LegState {
    float phi1_rad{0.0f};
    float phi4_rad{0.0f};
    float dphi1_rad_s{0.0f};
    float dphi4_rad_s{0.0f};
    float l0_m{ChassisPhysicalParams::kNominalLegLenM};
    float dl0_m_s{0.0f};
    float phi0_rad{1.5707963f};
    float dphi0_rad_s{0.0f};
    float theta_rad{0.0f};
    float dtheta_rad_s{0.0f};
    float fn_raw_n{0.0f};
    float fn_filtered_n{0.0f};
    jf::FiveBar::State fk{};
    bool geom_valid{false};
    bool take_off{false};
    uint16_t air_ticks{0u};
    uint16_t ground_ticks{0u};
};

class ChassisLeg {
public:
    void Init() noexcept { (void)five_bar_.Init(ChassisPhysicalParams::kLegConfig); }

    static float GasSpringForceN(float l0_m) noexcept {
        if (!ChassisPhysicalParams::kGasSpringEnable)
            return 0.0f;
        const float dl = ChassisPhysicalParams::kGasSpringRefLenM - l0_m;
        const float f = ChassisPhysicalParams::kGasSpringRefForceN +
                        ChassisPhysicalParams::kGasSpringStiffNPerM * dl;
        return (f > 0.0f) ? f : 0.0f;
    }

    bool Update(LegState &s, float phi1, float phi4, float dphi1, float dphi4,
                float body_pitch, float body_dpitch, float body_az_m_s2,
                float meas_t1_nm, float meas_t2_nm, float dt_s) noexcept {
        s.phi1_rad = phi1;
        s.phi4_rad = phi4;
        s.dphi1_rad_s = dphi1;
        s.dphi4_rad_s = dphi4;

        const auto st = five_bar_.Forward(phi1, phi4, s.fk);
        s.geom_valid = (st == jf::FiveBarStatus::Ok);
        if (!s.geom_valid)
            return false;

        s.l0_m = s.fk.l0_m;
        s.phi0_rad = s.fk.phi0_rad;
        (void)jf::FiveBar::VelocityForward(s.fk, dphi1, dphi4, s.dl0_m_s, s.dphi0_rad_s);

        /* 腿摆角 theta = (pi/2 - phi0) + body_pitch（前倾为正）。 */
        s.theta_rad = (1.57079632679f - s.phi0_rad) + body_pitch;
        s.dtheta_rad_s = -s.dphi0_rad_s + body_dpitch;

        /* 实测关节力矩反算足端力 + 气弹簧被动推力 -> 地面法向支持力估计。 */
        float f_axial = 0.0f;
        float tp_meas = 0.0f;
        if (five_bar_.TorqueToForce(s.fk, meas_t1_nm, meas_t2_nm, f_axial, tp_meas)) {
            s.fn_raw_n = jf::FiveBar::GroundNormalForce(
                s.fk, f_axial, GasSpringForceN(s.l0_m), tp_meas, s.theta_rad,
                ChassisPhysicalParams::kWheelMassKg, body_az_m_s2,
                ChassisPhysicalParams::kGravity);
        } else {
            s.fn_raw_n = 0.0f;
        }

        /* 20 Hz 一阶低通 + 双阈值迟滞触地检测（<18 N 持续 12 ms 判离地，>32 N 持续 10 ms 判着地）。 */
        const float alpha = dt_s / (dt_s + 0.008f);
        s.fn_filtered_n += alpha * (s.fn_raw_n - s.fn_filtered_n);
        if (s.fn_filtered_n < 18.0f) {
            if (s.air_ticks < 1000u)
                s.air_ticks += 1u;
            s.ground_ticks = 0u;
            if (s.air_ticks >= 12u)
                s.take_off = true;
        } else if (s.fn_filtered_n > 32.0f) {
            if (s.ground_ticks < 1000u)
                s.ground_ticks += 1u;
            s.air_ticks = 0u;
            if (s.ground_ticks >= 10u)
                s.take_off = false;
        }
        return true;
    }

    static bool MapForceToJoint(const LegState &s, float f_axial_n, float tp_nm,
                                float &t1_out, float &t2_out, float &scale_out) noexcept {
        const float f_cmd = f_axial_n - GasSpringForceN(s.l0_m);
        float t1 = 0.0f;
        float t2 = 0.0f;
        if (!jf::FiveBar::ForceToTorque(s.fk, f_cmd, tp_nm, t1, t2))
            return false;
        const float max_abs = std::fmax(std::fabs(t1), std::fabs(t2));
        scale_out = (max_abs > ChassisPhysicalParams::kJointTorqueMaxNm && max_abs > 1e-6f)
                        ? (ChassisPhysicalParams::kJointTorqueMaxNm / max_abs)
                        : 1.0f;
        t1_out = t1 * scale_out;
        t2_out = t2 * scale_out;
        return std::isfinite(t1_out) && std::isfinite(t2_out);
    }

private:
    jf::FiveBar five_bar_{};
};

} // namespace bi
