/**
 * @file five_bar.cpp
 * @brief 平面五连杆（共轴对称闭式 + 通用双髋距）正逆运动学、雅可比与 VMC 映射实现。
 */

#include "five_bar.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

namespace {

inline constexpr float kDefaultMarginM = 0.003f;
inline constexpr float kDefaultDetMin = 1e-5f;
inline constexpr float kDefaultCondMax = 100.0f;
inline constexpr float kBdEpsM = 1e-4f;
inline constexpr float kJacSinMin = 0.02f;
inline constexpr float kJacL0Min = 0.02f;

float WrapPositive2Pi(float angle) noexcept {
    float wrapped = std::remainder(angle, kTwoPi);
    if (wrapped < 0.0f) {
        wrapped += kTwoPi;
    }
    return wrapped;
}

bool StateJacobianUsable(const FiveBar::State &state) noexcept {
    return state.status != FiveBar::Status::ErrNonFinite &&
           state.status != FiveBar::Status::ErrUnreachable &&
           std::isfinite(state.jt[0][0]) && std::isfinite(state.jt[0][1]) &&
           std::isfinite(state.jt[1][0]) && std::isfinite(state.jt[1][1]);
}

} // namespace

bool FiveBar::Init(const Config &cfg) noexcept {
    valid_ = false;
    coaxial_symmetric_ = false;
    cfg_ = {};
    dead_point_margin_m_ = 0.0f;
    det_min_ = 0.0f;
    cond_max_ = 0.0f;

    if (!std::isfinite(cfg.l1_m) || !(cfg.l1_m > 0.0f) ||
        !std::isfinite(cfg.l2_m) || !(cfg.l2_m > 0.0f) ||
        !std::isfinite(cfg.l3_m) || !(cfg.l3_m > 0.0f) ||
        !std::isfinite(cfg.l4_m) || !(cfg.l4_m > 0.0f) ||
        !std::isfinite(cfg.l5_m) || cfg.l5_m < 0.0f ||
        !std::isfinite(cfg.l0_min_m) || cfg.l0_min_m < 0.0f ||
        !std::isfinite(cfg.l0_max_m) || cfg.l0_max_m < 0.0f ||
        !std::isfinite(cfg.dead_point_margin_m) || cfg.dead_point_margin_m < 0.0f ||
        !std::isfinite(cfg.det_min) || cfg.det_min < 0.0f ||
        !std::isfinite(cfg.cond_max) || cfg.cond_max < 0.0f) {
        return false;
    }

    if (cfg.l0_min_m > 0.0f && cfg.l0_max_m > 0.0f && cfg.l0_min_m > cfg.l0_max_m) {
        return false;
    }
    if (cfg.cond_max > 0.0f && cfg.cond_max < 2.0f) {
        return false;
    }

    cfg_ = cfg;
    dead_point_margin_m_ =
        (cfg.dead_point_margin_m > 0.0f) ? cfg.dead_point_margin_m : kDefaultMarginM;
    det_min_ = (cfg.det_min > 0.0f) ? cfg.det_min : kDefaultDetMin;
    cond_max_ = (cfg.cond_max > 0.0f) ? cfg.cond_max : kDefaultCondMax;
    coaxial_symmetric_ = (cfg.l5_m == 0.0f) &&
                         (std::fabs(cfg.l1_m - cfg.l4_m) <= 1e-6f) &&
                         (std::fabs(cfg.l2_m - cfg.l3_m) <= 1e-6f) &&
                         (cfg.l2_m > cfg.l1_m + 1e-4f);
    valid_ = true;
    return true;
}

FiveBar::Status FiveBar::Forward(float phi1_rad, float phi4_rad, State &state_out) const noexcept {
    state_out = {};
    state_out.status = Status::ErrNonFinite;

    if (!valid_ || !std::isfinite(phi1_rad) || !std::isfinite(phi4_rad)) {
        return Status::ErrNonFinite;
    }

    const float l1 = cfg_.l1_m;
    const float l2 = cfg_.l2_m;
    const float l3 = cfg_.l3_m;
    const float l4 = cfg_.l4_m;
    const float half_l5 = 0.5f * cfg_.l5_m;

    const float xb = -half_l5 + l1 * std::cos(phi1_rad);
    const float yb = l1 * std::sin(phi1_rad);
    const float xd = half_l5 + l4 * std::cos(phi4_rad);
    const float yd = l4 * std::sin(phi4_rad);
    const float dx = xd - xb;
    const float dy = yd - yb;
    const float l_bd = std::hypot(dx, dy);

    if (!std::isfinite(l_bd) ||
        !(l_bd > std::fabs(l2 - l3) + kBdEpsM && l_bd < l2 + l3 - kBdEpsM)) {
        state_out.status = Status::ErrUnreachable;
        return Status::ErrUnreachable;
    }

    if (coaxial_symmetric_) {
        /* 共轴对称无 0/0 闭式解：半张角 half = (phi1 - phi4)/2 ∈ (0, pi)，j12 = j22 = 0.5 恒定。 */
        const float half = 0.5f * WrapPositive2Pi(phi1_rad - phi4_rad);
        const float s = std::sin(half);
        const float c = std::cos(half);
        const float root = std::sqrt(std::fmax(1e-12f, l2 * l2 - l1 * l1 * s * s));
        const float l0 = l1 * c + root;
        const float phi0_raw = phi4_rad + half;
        const float cos_p0 = std::cos(phi0_raw);
        const float sin_p0 = std::sin(phi0_raw);
        const float phi0 = std::atan2(sin_p0, cos_p0);
        const float beta = std::atan2(l1 * s, root);
        const float j_axial = -0.5f * l1 * s * (1.0f + (l1 * c) / root);

        state_out.xc_m = l0 * cos_p0;
        state_out.yc_m = l0 * sin_p0;
        state_out.l0_m = l0;
        state_out.phi0_rad = phi0;
        state_out.phi2_rad = std::remainder(phi0 - beta, kTwoPi);
        state_out.phi3_rad = std::remainder(phi0 + beta, kTwoPi);
        state_out.jt[0][0] = j_axial;
        state_out.jt[0][1] = 0.5f;
        state_out.jt[1][0] = -j_axial;
        state_out.jt[1][1] = 0.5f;
    }

    if (!coaxial_symmetric_) {
        const float a0 = 2.0f * l2 * dx;
        const float b0 = 2.0f * l2 * dy;
        const float c0 = l2 * l2 + l_bd * l_bd - l3 * l3;
        const float disc = a0 * a0 + b0 * b0 - c0 * c0;
        if (!std::isfinite(disc) || !(disc > 0.0f)) {
            state_out.status = Status::ErrUnreachable;
            return Status::ErrUnreachable;
        }

        const float phi2 = std::atan2(b0, a0) + std::atan2(std::sqrt(disc), c0);
        const float xc = xb + l2 * std::cos(phi2);
        const float yc = yb + l2 * std::sin(phi2);
        const float phi3 = std::atan2(yc - yd, xc - xd);
        const float l0 = std::hypot(xc, yc);
        const float phi0 = std::atan2(yc, xc);

        /* 近奇异位形采用光滑阻尼倒数，防止极端位形除零导致上层观测器溢出。 */
        const float sin_diff = std::sin(phi3 - phi2);
        const float inv_sin = (std::fabs(sin_diff) >= kJacSinMin)
                                  ? (1.0f / sin_diff)
                                  : (sin_diff / (kJacSinMin * kJacSinMin));
        const float inv_l0 =
            (l0 >= kJacL0Min)
                ? (1.0f / l0)
                : ((l0 > 0.0f) ? (l0 / (kJacL0Min * kJacL0Min)) : 0.0f);

        const float a1 = l1 * std::sin(phi1_rad - phi2) * inv_sin;
        const float a4 = l4 * std::sin(phi3 - phi4_rad) * inv_sin;

        state_out.xc_m = xc;
        state_out.yc_m = yc;
        state_out.l0_m = l0;
        state_out.phi0_rad = phi0;
        state_out.phi2_rad = std::remainder(phi2, kTwoPi);
        state_out.phi3_rad = std::remainder(phi3, kTwoPi);
        state_out.jt[0][0] = a1 * std::sin(phi0 - phi3);
        state_out.jt[0][1] = a1 * std::cos(phi0 - phi3) * inv_l0;
        state_out.jt[1][0] = a4 * std::sin(phi0 - phi2);
        state_out.jt[1][1] = a4 * std::cos(phi0 - phi2) * inv_l0;
    }

    if (!std::isfinite(state_out.xc_m) || !std::isfinite(state_out.yc_m) ||
        !std::isfinite(state_out.l0_m) || !std::isfinite(state_out.phi0_rad) ||
        !std::isfinite(state_out.jt[0][0]) || !std::isfinite(state_out.jt[0][1]) ||
        !std::isfinite(state_out.jt[1][0]) || !std::isfinite(state_out.jt[1][1])) {
        return Status::ErrNonFinite;
    }

    const float det =
        state_out.jt[0][0] * state_out.jt[1][1] - state_out.jt[0][1] * state_out.jt[1][0];
    state_out.det = det;

    /* 校验两侧两连杆的几何死点安全裕量（l5 = 0 时 d1 = d4 = l0）。 */
    const float margin = dead_point_margin_m_;
    const float d1 = (half_l5 == 0.0f) ? state_out.l0_m
                                       : std::hypot(state_out.xc_m + half_l5, state_out.yc_m);
    const float d4 = (half_l5 == 0.0f) ? state_out.l0_m
                                       : std::hypot(state_out.xc_m - half_l5, state_out.yc_m);
    if (!(d1 > std::fabs(l1 - l2) + margin && d1 < l1 + l2 - margin &&
          d4 > std::fabs(l4 - l3) + margin && d4 < l4 + l3 - margin)) {
        state_out.status = Status::ErrOutOfRange;
        return Status::ErrOutOfRange;
    }

    const float norm_sq = state_out.jt[0][0] * state_out.jt[0][0] +
                          state_out.jt[0][1] * state_out.jt[0][1] +
                          state_out.jt[1][0] * state_out.jt[1][0] +
                          state_out.jt[1][1] * state_out.jt[1][1];
    if (!std::isfinite(det) || !std::isfinite(norm_sq) ||
        std::fabs(det) < det_min_ || (norm_sq / std::fabs(det)) > cond_max_) {
        state_out.status = Status::ErrSingular;
        return Status::ErrSingular;
    }

    state_out.status = Status::Ok;
    return Status::Ok;
}

bool FiveBar::Inverse(float l0_m, float phi0_rad, bool enforce_limits, float &phi1_rad_out,
                      float &phi4_rad_out) const noexcept {
    if (!valid_ || !std::isfinite(l0_m) || !std::isfinite(phi0_rad) || !(l0_m > 0.0f)) {
        return false;
    }

    if (enforce_limits) {
        if (cfg_.l0_min_m > 0.0f && l0_m < cfg_.l0_min_m) {
            return false;
        }
        if (cfg_.l0_max_m > 0.0f && l0_m > cfg_.l0_max_m) {
            return false;
        }
    }

    const float l1 = cfg_.l1_m;
    const float l2 = cfg_.l2_m;
    const float l3 = cfg_.l3_m;
    const float l4 = cfg_.l4_m;
    const float half_l5 = 0.5f * cfg_.l5_m;

    float d1 = l0_m;
    float d4 = l0_m;
    float gamma1 = phi0_rad;
    float gamma4 = phi0_rad;

    if (half_l5 > 0.0f) {
        const float xc = l0_m * std::cos(phi0_rad);
        const float yc = l0_m * std::sin(phi0_rad);
        const float dx1 = xc + half_l5;
        const float dx4 = xc - half_l5;
        d1 = std::hypot(dx1, yc);
        d4 = std::hypot(dx4, yc);
        if (!std::isfinite(d1) || !std::isfinite(d4) || !(d1 > 0.0f) || !(d4 > 0.0f)) {
            return false;
        }
        /* 以 phi0_rad 为连续基准累加最短角差，保持多圈连续性不发生 2*pi 跳变。 */
        gamma1 = phi0_rad + AngleDiffRad(std::atan2(yc, dx1), phi0_rad);
        gamma4 = phi0_rad + AngleDiffRad(std::atan2(yc, dx4), phi0_rad);
    }

    if (!(d1 > std::fabs(l1 - l2) && d1 < l1 + l2 && d4 > std::fabs(l4 - l3) && d4 < l4 + l3)) {
        return false;
    }

    const float cos1 = (d1 * d1 + l1 * l1 - l2 * l2) / (2.0f * l1 * d1);
    const float cos4 = (d4 * d4 + l4 * l4 - l3 * l3) / (2.0f * l4 * d4);
    if (!(std::fabs(cos1) < 1.0f) || !(std::fabs(cos4) < 1.0f)) {
        return false;
    }

    const float p1 = gamma1 + std::acos(cos1);
    const float p4 = gamma4 - std::acos(cos4);
    if (!std::isfinite(p1) || !std::isfinite(p4)) {
        return false;
    }

    phi1_rad_out = p1;
    phi4_rad_out = p4;
    return true;
}

bool FiveBar::VelocityForward(const State &state, float dphi1_rad_s, float dphi4_rad_s,
                              float &dl0_m_s_out, float &dphi0_rad_s_out) noexcept {
    if (!StateJacobianUsable(state) || !std::isfinite(dphi1_rad_s) || !std::isfinite(dphi4_rad_s)) {
        return false;
    }

    /* J^T 按列读即为速度雅可比 J。 */
    const float dl0 = state.jt[0][0] * dphi1_rad_s + state.jt[1][0] * dphi4_rad_s;
    const float dphi0 = state.jt[0][1] * dphi1_rad_s + state.jt[1][1] * dphi4_rad_s;
    if (!std::isfinite(dl0) || !std::isfinite(dphi0)) {
        return false;
    }

    dl0_m_s_out = dl0;
    dphi0_rad_s_out = dphi0;
    return true;
}

bool FiveBar::ForceToTorque(const State &state, float f0_n, float tp_nm, float &t1_nm_out,
                            float &t4_nm_out) noexcept {
    if (!StateJacobianUsable(state) || !std::isfinite(f0_n) || !std::isfinite(tp_nm)) {
        return false;
    }

    const float t1 = state.jt[0][0] * f0_n + state.jt[0][1] * tp_nm;
    const float t4 = state.jt[1][0] * f0_n + state.jt[1][1] * tp_nm;
    if (!std::isfinite(t1) || !std::isfinite(t4)) {
        return false;
    }

    t1_nm_out = t1;
    t4_nm_out = t4;
    return true;
}

bool FiveBar::TorqueToForce(const State &state, float t1_nm, float t4_nm, float &f0_n_out,
                            float &tp_nm_out) const noexcept {
    if (!valid_ || !StateJacobianUsable(state) || !std::isfinite(t1_nm) || !std::isfinite(t4_nm)) {
        return false;
    }

    const float det = state.det;
    if (!std::isfinite(det) || std::fabs(det) <= det_min_) {
        return false;
    }

    const float inv_det = 1.0f / det;
    const float f0 = (state.jt[1][1] * t1_nm - state.jt[0][1] * t4_nm) * inv_det;
    const float tp = (-state.jt[1][0] * t1_nm + state.jt[0][0] * t4_nm) * inv_det;
    if (!std::isfinite(f0) || !std::isfinite(tp)) {
        return false;
    }

    f0_n_out = f0;
    tp_nm_out = tp;
    return true;
}

void FiveBar::ScaleTorques(float &t1_nm, float &t4_nm, float max_abs_torque_nm) noexcept {
    if (!std::isfinite(max_abs_torque_nm) || max_abs_torque_nm <= 0.0f) {
        return;
    }
    const float peak = std::fmax(std::fabs(t1_nm), std::fabs(t4_nm));
    if (peak > max_abs_torque_nm) {
        const float s = max_abs_torque_nm / peak;
        t1_nm *= s;
        t4_nm *= s;
    }
}

float FiveBar::GroundNormalForce(const State &state, float f0_n, float f_passive_n, float tp_nm,
                                 float leg_tilt_rad, float wheel_mass_kg, float wheel_az_m_s2,
                                 float gravity_m_s2) noexcept {
    if (state.l0_m <= 1e-5f) {
        return 0.0f;
    }
    const float f_axial = f0_n + f_passive_n;
    return f_axial * std::cos(leg_tilt_rad) +
           (tp_nm * std::sin(leg_tilt_rad)) / state.l0_m +
           wheel_mass_kg * (gravity_m_s2 + wheel_az_m_s2);
}

} // namespace jf
