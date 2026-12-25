/**
 * @file heave_roll_mpc.hpp
 * @brief 4 态高度-横滚 200 Hz 矩阵无关伴随 FISTA MPC（H=15，支持终端代价 P、输入变化率惩罚与盒约束）。
 */

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "math_utils.hpp"

namespace bi {

class HeaveRollMpc {
public:
    static constexpr std::size_t kNx = 4u; /* [roll, droll, H, dH] */
    static constexpr std::size_t kNu = 2u; /* [F_R, F_L] */
    static constexpr std::size_t kHorizon = 15u;

    struct Config {
        float dt_s{0.005f}; /* 200 Hz */
        float mass_kg{10.77f};
        float i_roll_kg_m2{0.1389f};
        float half_track_m{0.2075f};
        std::array<float, kNx> q_diag{2600.0f, 1.2f, 64000.0f, 8.0f};
        std::array<float, kNx> p_diag{5200.0f, 2.4f, 128000.0f, 16.0f};
        std::array<float, kNu> r_diag{0.004f, 0.004f};
        std::array<float, kNu> r_delta{0.002f, 0.002f};
        float f_min_n{-40.0f};
        float f_max_n{140.0f};
        float step_size{0.0008f};
        uint8_t max_iters{16u};
    };

    void Init(const Config &cfg) noexcept {
        cfg_ = cfg;
        Reset();
    }

    void Reset() noexcept {
        for (auto &u : u_seq_)
            u.fill(0.0f);
        u_prev_.fill(0.0f);
    }

    /* 矩阵无关前向展开 + 伴随反向梯度 + FISTA 自适应重启。 */
    std::array<float, kNu> Solve(const std::array<float, kNx> &x0,
                                 const std::array<float, kNx> &x_ref) noexcept {
        const float dt = cfg_.dt_s;
        const float inv_m = 1.0f / cfg_.mass_kg;
        const float inv_ir = 1.0f / cfg_.i_roll_kg_m2;
        const float half_w = cfg_.half_track_m;

        /* 热启动移位。 */
        for (std::size_t k = 0u; k + 1u < kHorizon; ++k)
            u_seq_[k] = u_seq_[k + 1u];

        auto y = u_seq_;
        float t = 1.0f;

        std::array<std::array<float, kNx>, kHorizon + 1u> x{};
        std::array<std::array<float, kNx>, kHorizon + 1u> lam{};
        std::array<std::array<float, kNu>, kHorizon> grad{};

        for (uint8_t it = 0u; it < cfg_.max_iters; ++it) {
            /* 1. 前向仿真。 */
            x[0] = x0;
            for (std::size_t k = 0u; k < kHorizon; ++k) {
                const float f_sum = y[k][0] + y[k][1];
                const float f_diff = y[k][1] - y[k][0];
                x[k + 1u][0] = x[k][0] + dt * x[k][1];
                x[k + 1u][1] = x[k][1] + dt * (half_w * inv_ir * f_diff);
                x[k + 1u][2] = x[k][2] + dt * x[k][3];
                x[k + 1u][3] = x[k][3] + dt * (inv_m * f_sum);
            }

            /* 2. 伴随反向传播。 */
            for (std::size_t i = 0u; i < kNx; ++i)
                lam[kHorizon][i] = cfg_.p_diag[i] * (x[kHorizon][i] - x_ref[i]);

            for (std::size_t k = kHorizon; k-- > 0u;) {
                const auto &u_prev_k = (k == 0u) ? u_prev_ : y[k - 1u];
                const float b_r_f0 = -dt * half_w * inv_ir;
                const float b_r_f1 = dt * half_w * inv_ir;
                const float b_h = dt * inv_m;

                grad[k][0] = cfg_.r_diag[0] * y[k][0] +
                             cfg_.r_delta[0] * (y[k][0] - u_prev_k[0]) +
                             b_r_f0 * lam[k + 1u][1] + b_h * lam[k + 1u][3];
                grad[k][1] = cfg_.r_diag[1] * y[k][1] +
                             cfg_.r_delta[1] * (y[k][1] - u_prev_k[1]) +
                             b_r_f1 * lam[k + 1u][1] + b_h * lam[k + 1u][3];
                if (k + 1u < kHorizon) {
                    grad[k][0] -= cfg_.r_delta[0] * (y[k + 1u][0] - y[k][0]);
                    grad[k][1] -= cfg_.r_delta[1] * (y[k + 1u][1] - y[k][1]);
                }

                lam[k][0] = cfg_.q_diag[0] * (x[k][0] - x_ref[0]) + lam[k + 1u][0];
                lam[k][1] = cfg_.q_diag[1] * (x[k][1] - x_ref[1]) + lam[k + 1u][1] + dt * lam[k + 1u][0];
                lam[k][2] = cfg_.q_diag[2] * (x[k][2] - x_ref[2]) + lam[k + 1u][2];
                lam[k][3] = cfg_.q_diag[3] * (x[k][3] - x_ref[3]) + lam[k + 1u][3] + dt * lam[k + 1u][2];
            }

            /* 3. 投影梯度步 + 自适应重启。 */
            float restart_dot = 0.0f;
            auto u_next = u_seq_;
            for (std::size_t k = 0u; k < kHorizon; ++k) {
                for (std::size_t j = 0u; j < kNu; ++j) {
                    u_next[k][j] = jf::Clamp(y[k][j] - cfg_.step_size * grad[k][j],
                                             cfg_.f_min_n, cfg_.f_max_n);
                    restart_dot += (y[k][j] - u_next[k][j]) * (u_next[k][j] - u_seq_[k][j]);
                }
            }

            if (restart_dot > 0.0f) {
                t = 1.0f;
                y = u_next;
            } else {
                const float t_next = 0.5f * (1.0f + std::sqrt(1.0f + 4.0f * t * t));
                const float beta = (t - 1.0f) / t_next;
                for (std::size_t k = 0u; k < kHorizon; ++k) {
                    for (std::size_t j = 0u; j < kNu; ++j) {
                        y[k][j] = jf::Clamp(u_next[k][j] + beta * (u_next[k][j] - u_seq_[k][j]),
                                            cfg_.f_min_n, cfg_.f_max_n);
                    }
                }
                t = t_next;
            }
            u_seq_ = u_next;
        }

        u_prev_ = u_seq_[0];
        return u_seq_[0];
    }

private:
    Config cfg_{};
    std::array<std::array<float, kNu>, kHorizon> u_seq_{};
    std::array<float, kNu> u_prev_{};
};

} // namespace bi
