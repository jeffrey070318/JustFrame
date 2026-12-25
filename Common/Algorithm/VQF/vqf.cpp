/**
 * @file vqf.cpp
 * @brief 六轴 VQF 姿态解算实现（无偏航耦合倾角修正与静止/运动双模式陀螺零偏估计）。
 */

#include "vqf.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>

namespace jf {
namespace {

inline constexpr double kVqfPiD = 3.14159265358979323846;
inline constexpr double kVqfSqrt2D = 1.41421356237309504880;

inline float Square(float x) noexcept { return x * x; }
inline float MaxVal(float a, float b) noexcept { return (a > b) ? a : b; }

void ClipVec(float vec[], std::size_t n, float lo, float hi) noexcept {
    for (std::size_t i = 0u; i < n; ++i) {
        if (vec[i] < lo) {
            vec[i] = lo;
        }
        if (vec[i] > hi) {
            vec[i] = hi;
        }
    }
}

void Normalize3(float vec[3]) noexcept {
    const float s = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2];
    if (s < 1e-12f) {
        return;
    }
    const float inv = 1.0f / std::sqrt(s);
    vec[0] *= inv;
    vec[1] *= inv;
    vec[2] *= inv;
}

void Normalize4(float vec[4]) noexcept {
    const float s = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2] + vec[3] * vec[3];
    if (s < 1e-12f) {
        return;
    }
    const float inv = 1.0f / std::sqrt(s);
    vec[0] *= inv;
    vec[1] *= inv;
    vec[2] *= inv;
    vec[3] *= inv;
}

void QuatMultiply(const float q1[4], const float q2[4], float out[4]) noexcept {
    const float w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    const float x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    const float y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    const float z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

void QuatRotate(const float q[4], const float v[3], float out[3]) noexcept {
    const float tx = 2.0f * (q[2] * v[2] - q[3] * v[1]);
    const float ty = 2.0f * (q[3] * v[0] - q[1] * v[2]);
    const float tz = 2.0f * (q[1] * v[1] - q[2] * v[0]);

    out[0] = v[0] + q[0] * tx + (q[2] * tz - q[3] * ty);
    out[1] = v[1] + q[0] * ty + (q[3] * tx - q[1] * tz);
    out[2] = v[2] + q[0] * tz + (q[1] * ty - q[2] * tx);
}

/* 二阶 Butterworth 直接 II 型单步更新（利用 b1 = 2*b0、b2 = b0 约简乘法）。 */
float FilterStep(float x, const double b[3], const double a[2], double state[2]) noexcept {
    const double b0_x = b[0] * static_cast<double>(x);
    const double y = b0_x + state[0];
    state[0] = 2.0 * b0_x - a[0] * y + state[1];
    state[1] = b0_x - a[1] * y;
    return static_cast<float>(y);
}

void FilterInitState(float x0, const double b[3], const double a[2], double out[2]) noexcept {
    out[0] = static_cast<double>(x0) * (1.0 - b[0]);
    out[1] = static_cast<double>(x0) * (b[2] - a[1]);
}

/* 初始预热段内用累计均值消除二阶 IIR 阶跃瞬态，满 tau 后切入稳态滤波器。 */
void FilterVec(const float x[], std::size_t n, float tau, float ts, const double b[3],
               const double a[2], double state[], float out[]) noexcept {
    if (std::isnan(state[0])) {
        if (std::isnan(state[1])) {
            state[1] = 0.0;
            for (std::size_t i = 0u; i < n; ++i) {
                state[2u + i] = 0.0;
            }
        }
        state[1] += 1.0;
        for (std::size_t i = 0u; i < n; ++i) {
            state[2u + i] += static_cast<double>(x[i]);
            out[i] = static_cast<float>(state[2u + i] / state[1]);
        }
        if (state[1] * static_cast<double>(ts) >= static_cast<double>(tau)) {
            for (std::size_t i = 0u; i < n; ++i) {
                FilterInitState(out[i], b, a, state + 2u * i);
            }
        }
        return;
    }
    for (std::size_t i = 0u; i < n; ++i) {
        out[i] = FilterStep(x[i], b, a, state + 2u * i);
    }
}

void FilterCoeffs(float tau, float ts, double out_b[3], double out_a[2]) noexcept {
    const double fc = (kVqfSqrt2D / (2.0 * kVqfPiD)) / static_cast<double>(tau);
    const double c = std::tan(kVqfPiD * fc * static_cast<double>(ts));
    const double d = c * c + kVqfSqrt2D * c + 1.0;
    const double b0 = (c * c) / d;
    out_b[0] = b0;
    out_b[1] = 2.0 * b0;
    out_b[2] = b0;
    out_a[0] = 2.0 * (c * c - 1.0) / d;
    out_a[1] = (1.0 - kVqfSqrt2D * c + c * c) / d;
}

void Mat3ScaledIdentity(float scale, float out[9]) noexcept {
    out[0] = scale;
    out[1] = 0.0f;
    out[2] = 0.0f;
    out[3] = 0.0f;
    out[4] = scale;
    out[5] = 0.0f;
    out[6] = 0.0f;
    out[7] = 0.0f;
    out[8] = scale;
}

void Mat3Mul(const float a[9], const float b[9], float out[9]) noexcept {
    float tmp[9];
    tmp[0] = a[0] * b[0] + a[1] * b[3] + a[2] * b[6];
    tmp[1] = a[0] * b[1] + a[1] * b[4] + a[2] * b[7];
    tmp[2] = a[0] * b[2] + a[1] * b[5] + a[2] * b[8];

    tmp[3] = a[3] * b[0] + a[4] * b[3] + a[5] * b[6];
    tmp[4] = a[3] * b[1] + a[4] * b[4] + a[5] * b[7];
    tmp[5] = a[3] * b[2] + a[4] * b[5] + a[5] * b[8];

    tmp[6] = a[6] * b[0] + a[7] * b[3] + a[8] * b[6];
    tmp[7] = a[6] * b[1] + a[7] * b[4] + a[8] * b[7];
    tmp[8] = a[6] * b[2] + a[7] * b[5] + a[8] * b[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

void Mat3MulTpsFirst(const float a[9], const float b[9], float out[9]) noexcept {
    float tmp[9];
    tmp[0] = a[0] * b[0] + a[3] * b[3] + a[6] * b[6];
    tmp[1] = a[0] * b[1] + a[3] * b[4] + a[6] * b[7];
    tmp[2] = a[0] * b[2] + a[3] * b[5] + a[6] * b[8];

    tmp[3] = a[1] * b[0] + a[4] * b[3] + a[7] * b[6];
    tmp[4] = a[1] * b[1] + a[4] * b[4] + a[7] * b[7];
    tmp[5] = a[1] * b[2] + a[4] * b[5] + a[7] * b[8];

    tmp[6] = a[2] * b[0] + a[5] * b[3] + a[8] * b[6];
    tmp[7] = a[2] * b[1] + a[5] * b[4] + a[8] * b[7];
    tmp[8] = a[2] * b[2] + a[5] * b[5] + a[8] * b[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

void Mat3MulTpsSecond(const float a[9], const float b[9], float out[9]) noexcept {
    float tmp[9];
    tmp[0] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    tmp[1] = a[0] * b[3] + a[1] * b[4] + a[2] * b[5];
    tmp[2] = a[0] * b[6] + a[1] * b[7] + a[2] * b[8];

    tmp[3] = a[3] * b[0] + a[4] * b[1] + a[5] * b[2];
    tmp[4] = a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
    tmp[5] = a[3] * b[6] + a[4] * b[7] + a[5] * b[8];

    tmp[6] = a[6] * b[0] + a[7] * b[1] + a[8] * b[2];
    tmp[7] = a[6] * b[3] + a[7] * b[4] + a[8] * b[5];
    tmp[8] = a[6] * b[6] + a[7] * b[7] + a[8] * b[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

bool Mat3Inv(const float in[9], float out[9]) noexcept {
    const double a = static_cast<double>(in[4]) * in[8] - static_cast<double>(in[5]) * in[7];
    const double d = static_cast<double>(in[2]) * in[7] - static_cast<double>(in[1]) * in[8];
    const double g = static_cast<double>(in[1]) * in[5] - static_cast<double>(in[2]) * in[4];
    const double b = static_cast<double>(in[5]) * in[6] - static_cast<double>(in[3]) * in[8];
    const double e = static_cast<double>(in[0]) * in[8] - static_cast<double>(in[2]) * in[6];
    const double h = static_cast<double>(in[2]) * in[3] - static_cast<double>(in[0]) * in[5];
    const double c = static_cast<double>(in[3]) * in[7] - static_cast<double>(in[4]) * in[6];
    const double f = static_cast<double>(in[1]) * in[6] - static_cast<double>(in[0]) * in[7];
    const double k = static_cast<double>(in[0]) * in[4] - static_cast<double>(in[1]) * in[3];

    const double det = static_cast<double>(in[0]) * a + static_cast<double>(in[1]) * b +
                       static_cast<double>(in[2]) * c;
    if (!std::isfinite(det) || std::fabs(det) <= 1e-12) {
        std::memset(out, 0, 9u * sizeof(float));
        return false;
    }
    const double inv_det = 1.0 / det;
    out[0] = static_cast<float>(a * inv_det);
    out[1] = static_cast<float>(d * inv_det);
    out[2] = static_cast<float>(g * inv_det);
    out[3] = static_cast<float>(b * inv_det);
    out[4] = static_cast<float>(e * inv_det);
    out[5] = static_cast<float>(h * inv_det);
    out[6] = static_cast<float>(c * inv_det);
    out[7] = static_cast<float>(f * inv_det);
    out[8] = static_cast<float>(k * inv_det);
    return true;
}

bool ParamsValid(float dt_s, const VqfParams &p) noexcept {
    if (!std::isfinite(dt_s) || !(dt_s > 0.0f) || dt_s > 0.1f) {
        return false;
    }
    return std::isfinite(p.tau_acc_s) && p.tau_acc_s > 0.0f &&
           std::isfinite(p.bias_sigma_init_dps) && p.bias_sigma_init_dps > 0.0f &&
           std::isfinite(p.bias_forgetting_time_s) && p.bias_forgetting_time_s > 0.0f &&
           std::isfinite(p.bias_clip_dps) && p.bias_clip_dps >= 0.0f &&
           std::isfinite(p.bias_sigma_motion_dps) && p.bias_sigma_motion_dps > 0.0f &&
           std::isfinite(p.bias_vertical_forgetting_factor) &&
           p.bias_vertical_forgetting_factor >= 0.0f && std::isfinite(p.bias_sigma_rest_dps) &&
           p.bias_sigma_rest_dps > 0.0f && std::isfinite(p.rest_min_time_s) &&
           p.rest_min_time_s > 0.0f && std::isfinite(p.rest_filter_tau_s) &&
           p.rest_filter_tau_s > 0.0f && std::isfinite(p.rest_th_gyr_dps) &&
           p.rest_th_gyr_dps > 0.0f && std::isfinite(p.rest_th_acc_mps2) &&
           p.rest_th_acc_mps2 > 0.0f;
}

} // namespace

void Vqf::Reset() noexcept {
    if (!initialized_) {
        return;
    }

    const double qnan_d = std::numeric_limits<double>::quiet_NaN();
    const float qnan_f = std::numeric_limits<float>::quiet_NaN();

    gyr_quat_[0] = 1.0f;
    gyr_quat_[1] = 0.0f;
    gyr_quat_[2] = 0.0f;
    gyr_quat_[3] = 0.0f;
    acc_quat_[0] = 1.0f;
    acc_quat_[1] = 0.0f;
    acc_quat_[2] = 0.0f;
    acc_quat_[3] = 0.0f;
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
    rest_detected_ = false;
    yaw_initialized_ = false;
    std::memset(last_acc_lp_, 0, sizeof(last_acc_lp_));
    bias_rad_s_ = {};
    Mat3ScaledIdentity(bias_p0_, bias_p_);

    for (std::size_t i = 0u; i < 6u; ++i) {
        acc_lp_state_[i] = qnan_d;
        rest_gyr_lp_state_[i] = qnan_d;
        rest_acc_lp_state_[i] = qnan_d;
    }
    for (std::size_t i = 0u; i < 18u; ++i) {
        motion_r_lp_state_[i] = qnan_d;
    }
    for (std::size_t i = 0u; i < 4u; ++i) {
        motion_bias_lp_state_[i] = qnan_d;
    }
    for (std::size_t i = 0u; i < 3u; ++i) {
        rest_last_gyr_lp_[i] = qnan_f;
        rest_last_acc_lp_[i] = 0.0f;
    }
    rest_last_sq_dev_[0] = 0.0f;
    rest_last_sq_dev_[1] = 0.0f;
    rest_time_s_ = 0.0f;

    euler_rad_ = {};
    yaw_laps_ = 0;
    last_yaw_rad_ = 0.0f;
    yaw_total_rad_ = 0.0f;
    r_mat_ = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
}

bool Vqf::Init(float dt_s, const VqfParams &params) noexcept {
    initialized_ = false;
    if (!ParamsValid(dt_s, params)) {
        return false;
    }

    params_ = params;
    gyr_ts_s_ = dt_s;
    acc_ts_s_ = dt_s;

    FilterCoeffs(params_.tau_acc_s, acc_ts_s_, acc_lp_b_, acc_lp_a_);
    bias_p0_ = Square(params_.bias_sigma_init_dps * 100.0f);
    bias_v_ = Square(0.1f * 100.0f) * acc_ts_s_ / params_.bias_forgetting_time_s;

    const float p_motion = Square(params_.bias_sigma_motion_dps * 100.0f);
    bias_motion_w_ = Square(p_motion) / bias_v_ + p_motion;
    bias_vertical_w_ =
        bias_motion_w_ / MaxVal(params_.bias_vertical_forgetting_factor, 1e-10f);

    const float p_rest = Square(params_.bias_sigma_rest_dps * 100.0f);
    bias_rest_w_ = Square(p_rest) / bias_v_ + p_rest;

    FilterCoeffs(params_.rest_filter_tau_s, gyr_ts_s_, rest_gyr_lp_b_, rest_gyr_lp_a_);
    FilterCoeffs(params_.rest_filter_tau_s, acc_ts_s_, rest_acc_lp_b_, rest_acc_lp_a_);

    initialized_ = true;
    Reset();
    return true;
}

void Vqf::UpdateFilter(const float gyro_rad_s[3], const float accel_m_s2[3]) noexcept {
    if (!initialized_ || gyro_rad_s == nullptr || accel_m_s2 == nullptr) {
        return;
    }
    const float gx = gyro_rad_s[0];
    const float gy = gyro_rad_s[1];
    const float gz = gyro_rad_s[2];
    const float ax = accel_m_s2[0];
    const float ay = accel_m_s2[1];
    const float az = accel_m_s2[2];
    if (!std::isfinite(gx + gy + gz + ax + ay + az)) {
        return;
    }

    const float gyr[3] = {gx, gy, gz};
    const float acc[3] = {ax, ay, az};

    /* 陀螺静止残差检测与四元数积分。 */
    if (params_.rest_bias_est_enabled) {
        FilterVec(gyr, 3u, params_.rest_filter_tau_s, gyr_ts_s_, rest_gyr_lp_b_, rest_gyr_lp_a_,
                  rest_gyr_lp_state_, rest_last_gyr_lp_);
        rest_last_sq_dev_[0] = Square(gyr[0] - rest_last_gyr_lp_[0]) +
                               Square(gyr[1] - rest_last_gyr_lp_[1]) +
                               Square(gyr[2] - rest_last_gyr_lp_[2]);

        const float bias_clip = params_.bias_clip_dps * kDegToRad;
        if (rest_last_sq_dev_[0] >= Square(params_.rest_th_gyr_dps * kDegToRad) ||
            std::fabs(rest_last_gyr_lp_[0]) > bias_clip ||
            std::fabs(rest_last_gyr_lp_[1]) > bias_clip ||
            std::fabs(rest_last_gyr_lp_[2]) > bias_clip) {
            rest_time_s_ = 0.0f;
            rest_detected_ = false;
        }
    }

    const float gyr_no_bias[3] = {
        gyr[0] - bias_rad_s_[0],
        gyr[1] - bias_rad_s_[1],
        gyr[2] - bias_rad_s_[2],
    };
    const float gyr_norm_sq = gyr_no_bias[0] * gyr_no_bias[0] + gyr_no_bias[1] * gyr_no_bias[1] +
                              gyr_no_bias[2] * gyr_no_bias[2];

    if (gyr_norm_sq > 1e-12f) {
        const float gyr_norm = std::sqrt(gyr_norm_sq);
        const float half_angle = 0.5f * gyr_norm * gyr_ts_s_;
        const bool small_angle = (half_angle < 0.1f);
        const float ha2 = half_angle * half_angle;

        /* 小角度用四阶泰勒展开，单精度下无精度损失且减少三角函数开销。 */
        const float c = small_angle ? (1.0f - 0.5f * ha2 + (1.0f / 24.0f) * ha2 * ha2)
                                    : std::cos(half_angle);
        const float s_norm =
            small_angle
                ? ((0.5f * gyr_ts_s_) * (1.0f - (1.0f / 6.0f) * ha2 + (1.0f / 120.0f) * ha2 * ha2))
                : (std::sin(half_angle) / gyr_norm);

        const float step_q[4] = {
            c,
            s_norm * gyr_no_bias[0],
            s_norm * gyr_no_bias[1],
            s_norm * gyr_no_bias[2],
        };
        QuatMultiply(gyr_quat_, step_q, gyr_quat_);
        Normalize4(gyr_quat_);
    }

    /* 零加速度矢量跳过倾角修正与零偏更新。 */
    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f) {
        return;
    }

    if (params_.rest_bias_est_enabled) {
        FilterVec(acc, 3u, params_.rest_filter_tau_s, acc_ts_s_, rest_acc_lp_b_, rest_acc_lp_a_,
                  rest_acc_lp_state_, rest_last_acc_lp_);
        rest_last_sq_dev_[1] = Square(acc[0] - rest_last_acc_lp_[0]) +
                               Square(acc[1] - rest_last_acc_lp_[1]) +
                               Square(acc[2] - rest_last_acc_lp_[2]);

        const bool acc_moving = (rest_last_sq_dev_[1] >= Square(params_.rest_th_acc_mps2));
        rest_time_s_ = acc_moving ? 0.0f : (rest_time_s_ + acc_ts_s_);
        if (acc_moving) {
            rest_detected_ = false;
        }
        if (!acc_moving && rest_time_s_ >= params_.rest_min_time_s) {
            rest_detected_ = true;
        }
    }

    /* 惯性系重力低通与无偏航耦合倾角修正（acc_corr_q[3] = 0）。 */
    float acc_earth[3];
    QuatRotate(gyr_quat_, acc, acc_earth);
    FilterVec(acc_earth, 3u, params_.tau_acc_s, acc_ts_s_, acc_lp_b_, acc_lp_a_, acc_lp_state_,
              last_acc_lp_);

    QuatRotate(acc_quat_, last_acc_lp_, acc_earth);
    Normalize3(acc_earth);

    const float q_w = std::sqrt(std::fmax((acc_earth[2] + 1.0f) * 0.5f, 0.0f));
    const bool regular_corr = (q_w > 1e-6f);
    const float half_inv_qw = regular_corr ? (0.5f / q_w) : 0.0f;
    const float acc_corr_q[4] = {
        regular_corr ? q_w : 0.0f,
        regular_corr ? (acc_earth[1] * half_inv_qw) : 1.0f,
        regular_corr ? (-acc_earth[0] * half_inv_qw) : 0.0f,
        0.0f,
    };
    QuatMultiply(acc_corr_q, acc_quat_, acc_quat_);
    Normalize4(acc_quat_);

    /* 静止与运动双模式 3x3 卡尔曼陀螺零偏估计。 */
    if (!params_.motion_bias_est_enabled && !params_.rest_bias_est_enabled) {
        return;
    }

    const float bias_clip = params_.bias_clip_dps * kDegToRad;
    float acc_gyr_q[4];
    float r_mat[9];
    float bias_lp[2];

    QuatMultiply(acc_quat_, gyr_quat_, acc_gyr_q);

    const float q0 = acc_gyr_q[0];
    const float q1 = acc_gyr_q[1];
    const float q2 = acc_gyr_q[2];
    const float q3 = acc_gyr_q[3];
    const float x2 = q1 + q1;
    const float y2 = q2 + q2;
    const float z2 = q3 + q3;
    const float xx = q1 * x2;
    const float yy = q2 * y2;
    const float zz = q3 * z2;
    const float xy = q1 * y2;
    const float xz = q1 * z2;
    const float yz = q2 * z2;
    const float wx = q0 * x2;
    const float wy = q0 * y2;
    const float wz = q0 * z2;

    r_mat[0] = 1.0f - (yy + zz);
    r_mat[1] = xy - wz;
    r_mat[2] = xz + wy;
    r_mat[3] = xy + wz;
    r_mat[4] = 1.0f - (xx + zz);
    r_mat[5] = yz - wx;
    r_mat[6] = xz - wy;
    r_mat[7] = yz + wx;
    r_mat[8] = 1.0f - (xx + yy);

    bias_lp[0] =
        r_mat[0] * bias_rad_s_[0] + r_mat[1] * bias_rad_s_[1] + r_mat[2] * bias_rad_s_[2];
    bias_lp[1] =
        r_mat[3] * bias_rad_s_[0] + r_mat[4] * bias_rad_s_[1] + r_mat[5] * bias_rad_s_[2];

    FilterVec(r_mat, 9u, params_.tau_acc_s, acc_ts_s_, acc_lp_b_, acc_lp_a_, motion_r_lp_state_,
              r_mat);
    FilterVec(bias_lp, 2u, params_.tau_acc_s, acc_ts_s_, acc_lp_b_, acc_lp_a_,
              motion_bias_lp_state_, bias_lp);

    float w[3] = {-1.0f, -1.0f, -1.0f};
    float e[3] = {0.0f, 0.0f, 0.0f};
    const bool is_rest_update = rest_detected_ && params_.rest_bias_est_enabled;

    if (is_rest_update) {
        e[0] = rest_last_gyr_lp_[0] - bias_rad_s_[0];
        e[1] = rest_last_gyr_lp_[1] - bias_rad_s_[1];
        e[2] = rest_last_gyr_lp_[2] - bias_rad_s_[2];
        w[0] = bias_rest_w_;
        w[1] = bias_rest_w_;
        w[2] = bias_rest_w_;
    }
    if (!is_rest_update && params_.motion_bias_est_enabled) {
        const float inv_ts = 1.0f / acc_ts_s_;
        e[0] = -acc_earth[1] * inv_ts + bias_lp[0] -
               (r_mat[0] * bias_rad_s_[0] + r_mat[1] * bias_rad_s_[1] + r_mat[2] * bias_rad_s_[2]);
        e[1] = acc_earth[0] * inv_ts + bias_lp[1] -
               (r_mat[3] * bias_rad_s_[0] + r_mat[4] * bias_rad_s_[1] + r_mat[5] * bias_rad_s_[2]);
        e[2] = -(r_mat[6] * bias_rad_s_[0] + r_mat[7] * bias_rad_s_[1] + r_mat[8] * bias_rad_s_[2]);
        w[0] = bias_motion_w_;
        w[1] = bias_motion_w_;
        w[2] = bias_vertical_w_;
    }

    if (bias_p_[0] < bias_p0_) {
        bias_p_[0] += bias_v_;
    }
    if (bias_p_[4] < bias_p0_) {
        bias_p_[4] += bias_v_;
    }
    if (bias_p_[8] < bias_p0_) {
        bias_p_[8] += bias_v_;
    }

    if (w[0] < 0.0f) {
        return;
    }

    ClipVec(e, 3u, -bias_clip, bias_clip);
    float k_gain[9];
    bool inv_ok = false;

    if (is_rest_update) {
        /* 静止态观测矩阵 R = I，省去两侧旋转矩阵乘法。 */
        std::memcpy(k_gain, bias_p_, sizeof(k_gain));
        k_gain[0] += w[0];
        k_gain[4] += w[1];
        k_gain[8] += w[2];
        inv_ok = Mat3Inv(k_gain, k_gain);
        if (inv_ok) {
            Mat3Mul(bias_p_, k_gain, k_gain);
        }
    }
    if (!is_rest_update) {
        Mat3MulTpsSecond(bias_p_, r_mat, k_gain);
        Mat3Mul(r_mat, k_gain, k_gain);
        k_gain[0] += w[0];
        k_gain[4] += w[1];
        k_gain[8] += w[2];
        inv_ok = Mat3Inv(k_gain, k_gain);
        if (inv_ok) {
            Mat3MulTpsFirst(r_mat, k_gain, k_gain);
            Mat3Mul(bias_p_, k_gain, k_gain);
        }
    }

    if (!inv_ok) {
        return;
    }

    bias_rad_s_[0] += k_gain[0] * e[0] + k_gain[1] * e[1] + k_gain[2] * e[2];
    bias_rad_s_[1] += k_gain[3] * e[0] + k_gain[4] * e[1] + k_gain[5] * e[2];
    bias_rad_s_[2] += k_gain[6] * e[0] + k_gain[7] * e[1] + k_gain[8] * e[2];

    if (!is_rest_update) {
        Mat3Mul(k_gain, r_mat, k_gain);
    }
    Mat3Mul(k_gain, bias_p_, k_gain);

    for (std::size_t i = 0u; i < 9u; ++i) {
        bias_p_[i] -= k_gain[i];
    }
    ClipVec(bias_rad_s_.data(), 3u, -bias_clip, bias_clip);
}

void Vqf::Output() noexcept {
    if (!initialized_) {
        return;
    }

    QuatMultiply(acc_quat_, gyr_quat_, q_.data());
    Normalize4(q_.data());

    const float q0 = q_[0];
    const float q1 = q_[1];
    const float q2 = q_[2];
    const float q3 = q_[3];
    const float x2 = q1 + q1;
    const float y2 = q2 + q2;
    const float z2 = q3 + q3;
    const float xx = q1 * x2;
    const float yy = q2 * y2;
    const float zz = q3 * z2;
    const float xy = q1 * y2;
    const float xz = q1 * z2;
    const float yz = q2 * z2;
    const float wx = q0 * x2;
    const float wy = q0 * y2;
    const float wz = q0 * z2;

    r_mat_[0][0] = 1.0f - (yy + zz);
    r_mat_[0][1] = xy - wz;
    r_mat_[0][2] = xz + wy;
    r_mat_[1][0] = xy + wz;
    r_mat_[1][1] = 1.0f - (xx + zz);
    r_mat_[1][2] = yz - wx;
    r_mat_[2][0] = xz - wy;
    r_mat_[2][1] = yz + wx;
    r_mat_[2][2] = 1.0f - (xx + yy);

    const float sinp = Clamp(2.0f * (q0 * q2 - q1 * q3), -1.0f, 1.0f);
    euler_rad_[0] = std::atan2(2.0f * (q0 * q1 + q2 * q3), 1.0f - (xx + yy));
    euler_rad_[1] = std::asin(sinp);
    euler_rad_[2] = std::atan2(2.0f * (q1 * q2 + q0 * q3), 1.0f - (yy + zz));

    if (!yaw_initialized_) {
        last_yaw_rad_ = euler_rad_[2];
        yaw_total_rad_ = euler_rad_[2];
        yaw_laps_ = 0;
        yaw_initialized_ = true;
        return;
    }

    float yaw_diff = euler_rad_[2] - last_yaw_rad_;
    if (yaw_diff > kPi) {
        yaw_diff -= kTwoPi;
        yaw_laps_ -= 1;
    }
    if (yaw_diff < -kPi) {
        yaw_diff += kTwoPi;
        yaw_laps_ += 1;
    }
    yaw_total_rad_ += yaw_diff;
    last_yaw_rad_ = euler_rad_[2];
}

} // namespace jf
