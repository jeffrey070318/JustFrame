/**
 * @file linear_mpc.cpp
 * @brief 无堆实时线性 MPC（FISTA 投影梯度 QP 求解器）实现。
 */

#include "linear_mpc.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstring>

namespace jf {

namespace {

void MatMulNx(uint8_t nx, const float a[kMpcMaxNx][kMpcMaxNx],
              const float b[kMpcMaxNx][kMpcMaxNx], float out[kMpcMaxNx][kMpcMaxNx]) noexcept {
    float tmp[kMpcMaxNx][kMpcMaxNx]{};
    for (uint8_t i = 0u; i < nx; ++i) {
        for (uint8_t j = 0u; j < nx; ++j) {
            float s = 0.0f;
            for (uint8_t k = 0u; k < nx; ++k) {
                s += a[i][k] * b[k][j];
            }
            tmp[i][j] = s;
        }
    }
    std::memcpy(out, tmp, sizeof(tmp));
}

float EstimateMaxEig(const float h[kMpcMaxZ][kMpcMaxZ], uint8_t nz) noexcept {
    float v[kMpcMaxZ]{};
    const float inv_s = 1.0f / std::sqrt(static_cast<float>(nz));
    for (uint8_t i = 0u; i < nz; ++i) {
        v[i] = inv_s;
    }

    float eig = 1.0f;
    for (uint8_t it = 0u; it < 20u; ++it) {
        float w[kMpcMaxZ]{};
        float norm2 = 0.0f;
        for (uint8_t i = 0u; i < nz; ++i) {
            float s = 0.0f;
            for (uint8_t j = 0u; j < nz; ++j) {
                s += h[i][j] * v[j];
            }
            w[i] = s;
            norm2 += s * s;
        }
        const float norm = std::sqrt(norm2);
        if (!std::isfinite(norm) || norm < 1e-12f) {
            break;
        }
        eig = norm;
        for (uint8_t i = 0u; i < nz; ++i) {
            v[i] = w[i] / norm;
        }
    }
    return std::fmax(eig, 1e-6f);
}

} // namespace

bool LinearMpcCore::Init(const LinearMpcConfig &cfg) noexcept {
    if (cfg.nx == 0u || cfg.nx > kMpcMaxNx || cfg.nu == 0u || cfg.nu > kMpcMaxNu ||
        cfg.horizon == 0u || cfg.horizon > kMpcMaxHorizon) {
        return false;
    }

    for (uint8_t i = 0u; i < cfg.nu; ++i) {
        if (!std::isfinite(cfg.r_diag[i]) || cfg.r_diag[i] <= 0.0f ||
            !std::isfinite(cfg.u_min[i]) || !std::isfinite(cfg.u_max[i]) ||
            cfg.u_min[i] > cfg.u_max[i]) {
            return false;
        }
    }

    const LinearMpcConfig copy = cfg;
    cfg_ = copy;
    std::memset(s_mat_, 0, sizeof(s_mat_));
    std::memset(m_mat_, 0, sizeof(m_mat_));
    std::memset(h_mat_, 0, sizeof(h_mat_));
    std::memset(g_vec_, 0, sizeof(g_vec_));
    std::memset(z_, 0, sizeof(z_));
    std::memset(y_, 0, sizeof(y_));
    t_fista_ = 1.0f;
    iter_done_ = 0u;
    converged_ = false;
    initialized_ = false;

    if (cfg_.tol <= 0.0f) {
        cfg_.tol = 1e-4f;
    }
    if (cfg_.max_iter == 0u) {
        cfg_.max_iter = 60u;
    }

    const uint8_t nx = cfg_.nx;
    const uint8_t nu = cfg_.nu;
    const uint8_t horizon = cfg_.horizon;
    const uint8_t nz = static_cast<uint8_t>(nu * horizon);
    const uint8_t nx_n = static_cast<uint8_t>(nx * horizon);
    nz_ = nz;

    /* 构造预测矩阵：X = M * x0 + S * U，其中 X = [x_1; x_2; ...; x_N]。 */
    float a_pow[kMpcMaxHorizon][kMpcMaxNx][kMpcMaxNx]{};
    for (uint8_t i = 0u; i < nx; ++i) {
        a_pow[0][i][i] = 1.0f;
    }
    for (uint8_t k = 1u; k < horizon; ++k) {
        MatMulNx(nx, a_pow[k - 1u], cfg_.a, a_pow[k]);
    }

    /* M 块第 k 行 = A^(k+1)。 */
    float a_cur[kMpcMaxNx][kMpcMaxNx]{};
    std::memcpy(a_cur, cfg_.a, sizeof(a_cur));
    for (uint8_t k = 0u; k < horizon; ++k) {
        for (uint8_t r = 0u; r < nx; ++r) {
            for (uint8_t c = 0u; c < nx; ++c) {
                m_mat_[k * nx + r][c] = a_cur[r][c];
            }
        }
        if ((k + 1u) < horizon) {
            MatMulNx(nx, a_cur, cfg_.a, a_cur);
        }
    }

    /* S 块 (k, j)（j <= k）= A^(k-j) * B。 */
    for (uint8_t k = 0u; k < horizon; ++k) {
        for (uint8_t j = 0u; j <= k; ++j) {
            const uint8_t p = static_cast<uint8_t>(k - j);
            for (uint8_t r = 0u; r < nx; ++r) {
                for (uint8_t c = 0u; c < nu; ++c) {
                    float s = 0.0f;
                    for (uint8_t m = 0u; m < nx; ++m) {
                        s += a_pow[p][r][m] * cfg_.b[m][c];
                    }
                    s_mat_[k * nx + r][j * nu + c] = s;
                }
            }
        }
    }

    /* Hessian H = S^T * Q_bar * S + R_bar。 */
    for (uint8_t i = 0u; i < nz; ++i) {
        for (uint8_t j = i; j < nz; ++j) {
            float s = (i == j) ? cfg_.r_diag[i % nu] : 0.0f;
            for (uint8_t r = 0u; r < nx_n; ++r) {
                s += s_mat_[r][i] * cfg_.q_diag[r % nx] * s_mat_[r][j];
            }
            h_mat_[i][j] = s;
            h_mat_[j][i] = s;
        }
    }

    const float l_max = EstimateMaxEig(h_mat_, nz);
    step_size_ = 0.95f / l_max;
    initialized_ = true;
    return true;
}

bool LinearMpcCore::UpdateBounds(const float *u_min, const float *u_max) noexcept {
    if (!initialized_ || u_min == nullptr || u_max == nullptr) {
        return false;
    }
    for (uint8_t i = 0u; i < cfg_.nu; ++i) {
        if (!std::isfinite(u_min[i]) || !std::isfinite(u_max[i]) || u_min[i] > u_max[i]) {
            return false;
        }
    }
    for (uint8_t i = 0u; i < cfg_.nu; ++i) {
        cfg_.u_min[i] = u_min[i];
        cfg_.u_max[i] = u_max[i];
    }
    return true;
}

bool LinearMpcCore::Begin(const float *x0, const float *x_ref) noexcept {
    if (!initialized_ || x0 == nullptr) {
        return false;
    }

    const uint8_t nx = cfg_.nx;
    const uint8_t nu = cfg_.nu;
    const uint8_t horizon = cfg_.horizon;
    const uint8_t nx_n = static_cast<uint8_t>(nx * horizon);

    /* 计算无控预测误差 e_free = M * x0 - X_ref，再求 g = S^T * Q_bar * e_free。 */
    float q_efree[kMpcMaxHorizon * kMpcMaxNx]{};
    for (uint8_t r = 0u; r < nx_n; ++r) {
        float mx = 0.0f;
        for (uint8_t c = 0u; c < nx; ++c) {
            mx += m_mat_[r][c] * x0[c];
        }
        const float xr = (x_ref != nullptr) ? x_ref[r % nx] : 0.0f;
        q_efree[r] = cfg_.q_diag[r % nx] * (mx - xr);
    }

    for (uint8_t i = 0u; i < nz_; ++i) {
        float s = 0.0f;
        for (uint8_t r = 0u; r < nx_n; ++r) {
            s += s_mat_[r][i] * q_efree[r];
        }
        g_vec_[i] = s;
    }

    /* 平移上一拍解作热启动并投影至当前约束箱内。 */
    for (uint8_t k = 0u; k < static_cast<uint8_t>(horizon - 1u); ++k) {
        for (uint8_t c = 0u; c < nu; ++c) {
            z_[k * nu + c] = z_[(k + 1u) * nu + c];
        }
    }
    for (uint8_t i = 0u; i < nz_; ++i) {
        const uint8_t c = static_cast<uint8_t>(i % nu);
        z_[i] = Clamp(z_[i], cfg_.u_min[c], cfg_.u_max[c]);
        y_[i] = z_[i];
    }

    t_fista_ = 1.0f;
    iter_done_ = 0u;
    converged_ = false;
    return true;
}

bool LinearMpcCore::Step(uint16_t max_steps) noexcept {
    if (!initialized_) {
        return false;
    }

    const uint8_t nu = cfg_.nu;
    for (uint16_t step = 0u; step < max_steps && !converged_; ++step) {
        float z_next[kMpcMaxZ]{};
        float max_diff = 0.0f;

        for (uint8_t i = 0u; i < nz_; ++i) {
            float grad = g_vec_[i];
            for (uint8_t j = 0u; j < nz_; ++j) {
                grad += h_mat_[i][j] * y_[j];
            }
            const uint8_t c = static_cast<uint8_t>(i % nu);
            z_next[i] = Clamp(y_[i] - step_size_ * grad, cfg_.u_min[c], cfg_.u_max[c]);
            const float diff = std::fabs(z_next[i] - z_[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }

        const float t_next = 0.5f * (1.0f + std::sqrt(1.0f + 4.0f * t_fista_ * t_fista_));
        const float beta = (t_fista_ - 1.0f) / t_next;

        for (uint8_t i = 0u; i < nz_; ++i) {
            y_[i] = z_next[i] + beta * (z_next[i] - z_[i]);
            z_[i] = z_next[i];
        }

        t_fista_ = t_next;
        iter_done_ += 1u;
        if (max_diff <= cfg_.tol) {
            converged_ = true;
        }
    }

    return converged_;
}

void LinearMpcCore::GetU0(float *u0_out) const noexcept {
    if (!initialized_ || u0_out == nullptr) {
        return;
    }
    for (uint8_t i = 0u; i < cfg_.nu; ++i) {
        u0_out[i] = z_[i];
    }
}

bool LinearMpcCore::Solve(const float *x0, const float *x_ref, float *u0_out) noexcept {
    if (!initialized_ || u0_out == nullptr) {
        return false;
    }
    if (!Begin(x0, x_ref)) {
        return false;
    }
    (void)Step(cfg_.max_iter);
    GetU0(u0_out);
    return true;
}

} // namespace jf
