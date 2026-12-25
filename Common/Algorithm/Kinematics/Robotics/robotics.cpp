/**
 * @file robotics.cpp
 * @brief 通用 N 轴串联机械臂正逆运动学、雅可比与重力补偿实现。
 */

#include "robotics.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstring>

namespace jf {

namespace {

inline constexpr float kDefaultDamping = 0.05f;
inline constexpr float kMaxStepRad = 0.5f;
inline constexpr float kDetMin = 1e-12f;

using Mat4 = std::array<std::array<float, 4>, 4>;

Mat4 Mat4Identity() noexcept {
    Mat4 m{};
    m[0][0] = 1.0f;
    m[1][1] = 1.0f;
    m[2][2] = 1.0f;
    m[3][3] = 1.0f;
    return m;
}

Mat4 Mat4Mul(const Mat4 &a, const Mat4 &b) noexcept {
    Mat4 res{};
    for (uint8_t i = 0u; i < 4u; ++i) {
        for (uint8_t j = 0u; j < 4u; ++j) {
            res[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] +
                        a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    return res;
}

Mat4 DhTransform(const RoboticsArm::JointDh &j, float q_rad) noexcept {
    const float th = q_rad + j.theta0_rad;
    const float ct = std::cos(th);
    const float st = std::sin(th);
    const float ca = std::cos(j.alpha_rad);
    const float sa = std::sin(j.alpha_rad);

    Mat4 t{};
    t[0] = {ct, -st * ca, st * sa, j.a_m * ct};
    t[1] = {st, ct * ca, -ct * sa, j.a_m * st};
    t[2] = {0.0f, sa, ca, j.d_m};
    t[3] = {0.0f, 0.0f, 0.0f, 1.0f};
    return t;
}

bool Solve3x3(const float a[3][3], const float b[3], float x[3]) noexcept {
    const float c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    const float c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
    const float c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    const float det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if (!std::isfinite(det) || std::fabs(det) < kDetMin) {
        return false;
    }

    const float id = 1.0f / det;
    float inv[3][3];
    inv[0][0] = c00 * id;
    inv[1][0] = c01 * id;
    inv[2][0] = c02 * id;
    inv[0][1] = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]) * id;
    inv[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * id;
    inv[2][1] = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]) * id;
    inv[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * id;
    inv[1][2] = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]) * id;
    inv[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * id;

    for (uint8_t i = 0u; i < 3u; ++i) {
        x[i] = inv[i][0] * b[0] + inv[i][1] * b[1] + inv[i][2] * b[2];
    }
    return true;
}

} // namespace

bool RoboticsArm::Init(uint8_t dof, const JointDh *joints, const float *gravity_world) noexcept {
    valid_ = false;
    dof_ = 0u;
    joints_ = {};
    gravity_world_ = {0.0f, 0.0f, -9.81f};

    if (joints == nullptr || dof == 0u || dof > kMaxDof) {
        return false;
    }

    for (uint8_t i = 0u; i < dof; ++i) {
        joints_[i] = joints[i];
    }

    if (gravity_world != nullptr) {
        gravity_world_ = {gravity_world[0], gravity_world[1], gravity_world[2]};
    }

    dof_ = dof;
    valid_ = true;
    return true;
}

bool RoboticsArm::Init(uint8_t dof, const JointDh *joints,
                       const std::array<float, 3> &gravity_world) noexcept {
    return Init(dof, joints, gravity_world.data());
}

bool RoboticsArm::ForwardKinematics(const float *q_rad, Pose &pose_out) const noexcept {
    if (!valid_ || q_rad == nullptr) {
        return false;
    }

    Mat4 cur = Mat4Identity();
    for (uint8_t i = 0u; i < dof_; ++i) {
        cur = Mat4Mul(cur, DhTransform(joints_[i], q_rad[i]));
    }

    pose_out.t = cur;
    pose_out.pos = {cur[0][3], cur[1][3], cur[2][3]};
    return true;
}

bool RoboticsArm::Jacobian(const float *q_rad, JacobianMatrix &jac_out) const noexcept {
    if (!valid_ || q_rad == nullptr) {
        return false;
    }

    jac_out = {};

    float origins[kMaxDof + 1u][3];
    float z_axes[kMaxDof + 1u][3];
    Mat4 cur = Mat4Identity();

    origins[0][0] = 0.0f;
    origins[0][1] = 0.0f;
    origins[0][2] = 0.0f;
    z_axes[0][0] = 0.0f;
    z_axes[0][1] = 0.0f;
    z_axes[0][2] = 1.0f;

    for (uint8_t i = 0u; i < dof_; ++i) {
        cur = Mat4Mul(cur, DhTransform(joints_[i], q_rad[i]));
        origins[i + 1u][0] = cur[0][3];
        origins[i + 1u][1] = cur[1][3];
        origins[i + 1u][2] = cur[2][3];
        z_axes[i + 1u][0] = cur[0][2];
        z_axes[i + 1u][1] = cur[1][2];
        z_axes[i + 1u][2] = cur[2][2];
    }

    const float *pe = origins[dof_];
    for (uint8_t i = 0u; i < dof_; ++i) {
        const float r[3] = {pe[0] - origins[i][0], pe[1] - origins[i][1], pe[2] - origins[i][2]};
        float jv[3];
        Vec3Cross(z_axes[i], r, jv);
        jac_out[0][i] = jv[0];
        jac_out[1][i] = jv[1];
        jac_out[2][i] = jv[2];
        jac_out[3][i] = z_axes[i][0];
        jac_out[4][i] = z_axes[i][1];
        jac_out[5][i] = z_axes[i][2];
    }
    return true;
}

bool RoboticsArm::InverseKinematicsPos(const std::array<float, 3> &target_pos,
                                       const float *q_init_rad, float damping, float pos_tol_m,
                                       uint16_t max_iter, float *q_out_rad) const noexcept {
    if (!valid_ || q_out_rad == nullptr || max_iter == 0u ||
        !std::isfinite(pos_tol_m) || pos_tol_m <= 0.0f) {
        return false;
    }

    const float lam = (std::isfinite(damping) && damping > 0.0f) ? damping : kDefaultDamping;
    const float lam2 = lam * lam;

    float q[kMaxDof] = {};
    if (q_init_rad != nullptr) {
        std::memcpy(q, q_init_rad, static_cast<std::size_t>(dof_) * sizeof(float));
    }

    for (uint16_t iter = 0u; iter < max_iter; ++iter) {
        Pose pose{};
        if (!ForwardKinematics(q, pose)) {
            return false;
        }

        const float err[3] = {
            target_pos[0] - pose.pos[0],
            target_pos[1] - pose.pos[1],
            target_pos[2] - pose.pos[2],
        };
        if (Vec3Norm(err) <= pos_tol_m) {
            std::memcpy(q_out_rad, q, static_cast<std::size_t>(dof_) * sizeof(float));
            return true;
        }

        JacobianMatrix jac{};
        if (!Jacobian(q, jac)) {
            return false;
        }

        /* 阻尼最小二乘：dq = J_v^T * (J_v * J_v^T + lam^2 * I)^-1 * err。 */
        float jjt[3][3];
        for (uint8_t r = 0u; r < 3u; ++r) {
            for (uint8_t c = 0u; c < 3u; ++c) {
                float s = (r == c) ? lam2 : 0.0f;
                for (uint8_t k = 0u; k < dof_; ++k) {
                    s += jac[r][k] * jac[c][k];
                }
                jjt[r][c] = s;
            }
        }

        float y[3];
        if (!Solve3x3(jjt, err, y)) {
            return false;
        }

        for (uint8_t k = 0u; k < dof_; ++k) {
            const float dq = jac[0][k] * y[0] + jac[1][k] * y[1] + jac[2][k] * y[2];
            q[k] += AbsClamp(dq, kMaxStepRad);
            if (joints_[k].q_min_rad < joints_[k].q_max_rad) {
                q[k] = Clamp(q[k], joints_[k].q_min_rad, joints_[k].q_max_rad);
            }
        }
    }

    std::memcpy(q_out_rad, q, static_cast<std::size_t>(dof_) * sizeof(float));
    return false;
}

bool RoboticsArm::GravityTorque(const float *q_rad, float *tau_out_nm) const noexcept {
    if (!valid_ || q_rad == nullptr || tau_out_nm == nullptr) {
        return false;
    }

    std::memset(tau_out_nm, 0, static_cast<std::size_t>(dof_) * sizeof(float));

    float origins[kMaxDof + 1u][3];
    float z_axes[kMaxDof + 1u][3];
    Mat4 cur = Mat4Identity();

    origins[0][0] = 0.0f;
    origins[0][1] = 0.0f;
    origins[0][2] = 0.0f;
    z_axes[0][0] = 0.0f;
    z_axes[0][1] = 0.0f;
    z_axes[0][2] = 1.0f;

    for (uint8_t link = 0u; link < dof_; ++link) {
        cur = Mat4Mul(cur, DhTransform(joints_[link], q_rad[link]));

        origins[link + 1u][0] = cur[0][3];
        origins[link + 1u][1] = cur[1][3];
        origins[link + 1u][2] = cur[2][3];
        z_axes[link + 1u][0] = cur[0][2];
        z_axes[link + 1u][1] = cur[1][2];
        z_axes[link + 1u][2] = cur[2][2];

        const float m = joints_[link].mass_kg;
        if (m <= 0.0f) {
            continue;
        }

        const auto &cl = joints_[link].com_local;
        const float com_w[3] = {
            cur[0][0] * cl[0] + cur[0][1] * cl[1] + cur[0][2] * cl[2] + cur[0][3],
            cur[1][0] * cl[0] + cur[1][1] * cl[1] + cur[1][2] * cl[2] + cur[1][3],
            cur[2][0] * cl[0] + cur[2][1] * cl[1] + cur[2][2] * cl[2] + cur[2][3],
        };
        const float f_comp[3] = {
            -m * gravity_world_[0],
            -m * gravity_world_[1],
            -m * gravity_world_[2],
        };

        for (uint8_t j = 0u; j <= link; ++j) {
            const float r[3] = {
                com_w[0] - origins[j][0],
                com_w[1] - origins[j][1],
                com_w[2] - origins[j][2],
            };
            float jv[3];
            Vec3Cross(z_axes[j], r, jv);
            tau_out_nm[j] += Vec3Dot(jv, f_comp);
        }
    }

    return true;
}

} // namespace jf
