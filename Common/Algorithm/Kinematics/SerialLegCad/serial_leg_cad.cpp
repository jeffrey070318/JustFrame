/**
 * @file serial_leg_cad.cpp
 * @brief 串联/闭链轮腿正逆运动学与解析雅可比实现。
 */

#include "serial_leg_cad.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

namespace {
inline constexpr float kDefaultDetMin = 1e-5f;
inline constexpr float kLengthEpsM = 1e-6f;
} // namespace

bool SerialLeg::Init(const Config &cfg) noexcept {
    valid_ = false;
    cfg_ = {};

    if (!std::isfinite(cfg.l1_m) || !(cfg.l1_m > 0.0f) ||
        !std::isfinite(cfg.l2_m) || !(cfg.l2_m > 0.0f) ||
        !std::isfinite(cfg.det_min)) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.det_min <= 0.0f) {
        cfg_.det_min = kDefaultDetMin;
    }
    valid_ = true;
    return true;
}

bool SerialLeg::Forward(float q1_rad, float q2_rad, State &out) const noexcept {
    if (!valid_ || !std::isfinite(q1_rad) || !std::isfinite(q2_rad)) {
        return false;
    }

    const float l1 = cfg_.l1_m;
    const float l2 = cfg_.l2_m;
    const float c1 = std::cos(q1_rad);
    const float s1 = std::sin(q1_rad);
    const float c12 = std::cos(q1_rad + q2_rad);
    const float s12 = std::sin(q1_rad + q2_rad);

    const float x = l1 * c1 + l2 * c12;
    const float y = l1 * s1 + l2 * s12;
    const float l0 = std::hypot(x, y);
    if (l0 < kLengthEpsM) {
        return false;
    }

    const float phi0 = std::atan2(y, x);

    /* 笛卡尔雅可比 J_xy = [[-l1*s1 - l2*s12, -l2*s12], [l1*c1 + l2*c12, l2*c12]]。 */
    const float jx1 = -y;
    const float jx2 = -l2 * s12;
    const float jy1 = x;
    const float jy2 = l2 * c12;

    /* 极坐标雅可比 d(l0, phi0)/d(x, y) * J_xy。 */
    const float dl0_dq1 = (x * jx1 + y * jy1) / l0;
    const float dl0_dq2 = (x * jx2 + y * jy2) / l0;
    const float inv_l0_sq = 1.0f / (l0 * l0);
    const float dphi_dq1 = (-y * jx1 + x * jy1) * inv_l0_sq;
    const float dphi_dq2 = (-y * jx2 + x * jy2) * inv_l0_sq;

    out.x_m = x;
    out.y_m = y;
    out.l0_m = l0;
    out.phi0_rad = phi0;
    out.jt[0][0] = dl0_dq1;
    out.jt[0][1] = dphi_dq1;
    out.jt[1][0] = dl0_dq2;
    out.jt[1][1] = dphi_dq2;
    out.det = dl0_dq1 * dphi_dq2 - dl0_dq2 * dphi_dq1;
    out.singular = (std::fabs(out.det) < cfg_.det_min);
    return true;
}

bool SerialLeg::Inverse(float l0_m, float phi0_rad, bool elbow_up, float &q1_rad_out,
                        float &q2_rad_out) const noexcept {
    if (!valid_ || !std::isfinite(l0_m) || !std::isfinite(phi0_rad) || l0_m <= kLengthEpsM) {
        return false;
    }

    const float l1 = cfg_.l1_m;
    const float l2 = cfg_.l2_m;
    const float cos_q2 = (l0_m * l0_m - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
    if (cos_q2 < -1.0f || cos_q2 > 1.0f) {
        return false;
    }

    const float q2 = elbow_up ? -std::acos(cos_q2) : std::acos(cos_q2);
    const float k1 = l1 + l2 * std::cos(q2);
    const float k2 = l2 * std::sin(q2);
    q1_rad_out = WrapRad(phi0_rad - std::atan2(k2, k1));
    q2_rad_out = q2;
    return true;
}

bool SerialLeg::ForceToTorque(const State &st, float f0_n, float tp_nm, float &tau1_nm_out,
                              float &tau2_nm_out) noexcept {
    if (!std::isfinite(f0_n) || !std::isfinite(tp_nm)) {
        return false;
    }

    tau1_nm_out = st.jt[0][0] * f0_n + st.jt[0][1] * tp_nm;
    tau2_nm_out = st.jt[1][0] * f0_n + st.jt[1][1] * tp_nm;
    return true;
}

bool SerialLeg::TorqueToForce(const State &st, float tau1_nm, float tau2_nm, float &f0_n_out,
                              float &tp_nm_out) noexcept {
    if (st.singular || !std::isfinite(tau1_nm) || !std::isfinite(tau2_nm)) {
        return false;
    }

    const float inv_det = 1.0f / st.det;
    f0_n_out = (st.jt[1][1] * tau1_nm - st.jt[0][1] * tau2_nm) * inv_det;
    tp_nm_out = (-st.jt[1][0] * tau1_nm + st.jt[0][0] * tau2_nm) * inv_det;
    return true;
}

bool SerialLeg::CircleIntersect(float x1, float y1, float r1, float x2, float y2, float r2,
                                bool left_branch, float &xo, float &yo) noexcept {
    if (!std::isfinite(x1) || !std::isfinite(y1) || !std::isfinite(r1) || !(r1 > 0.0f) ||
        !std::isfinite(x2) || !std::isfinite(y2) || !std::isfinite(r2) || !(r2 > 0.0f)) {
        return false;
    }

    const float dx = x2 - x1;
    const float dy = y2 - y1;
    const float d = std::hypot(dx, dy);
    if (d < kLengthEpsM || d > (r1 + r2) || d < std::fabs(r1 - r2)) {
        return false;
    }

    const float a = (r1 * r1 - r2 * r2 + d * d) / (2.0f * d);
    const float h2 = r1 * r1 - a * a;
    if (h2 < 0.0f) {
        return false;
    }
    const float h = std::sqrt(h2);

    const float xm = x1 + a * dx / d;
    const float ym = y1 + a * dy / d;
    const float sign = left_branch ? 1.0f : -1.0f;
    xo = xm - sign * h * dy / d;
    yo = ym + sign * h * dx / d;
    return true;
}

} // namespace jf
