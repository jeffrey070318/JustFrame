/**
 * @file linear_mpc.hpp
 * @brief 无堆实时线性 MPC（FISTA 加速投影梯度 QP 求解器，支持热启动、动态限幅与分片迭代）。
 *
 * 离散模型：x_{k+1} = A * x_k + B * u_k，最小化：
 *   sum_{k=0}^{N-1} [ (x_{k+1}-x_ref)^T Q (x_{k+1}-x_ref) + u_k^T R u_k ]
 * 约束：u_min <= u_k <= u_max。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace jf {

inline constexpr uint8_t kMpcMaxNx = 6u;
inline constexpr uint8_t kMpcMaxNu = 2u;
inline constexpr uint8_t kMpcMaxHorizon = 10u;
inline constexpr uint8_t kMpcMaxZ = static_cast<uint8_t>(kMpcMaxNu * kMpcMaxHorizon);

struct LinearMpcConfig {
    uint8_t nx{0u};
    uint8_t nu{0u};
    uint8_t horizon{0u};
    float a[kMpcMaxNx][kMpcMaxNx]{};
    float b[kMpcMaxNx][kMpcMaxNu]{};
    float q_diag[kMpcMaxNx]{}; /* 状态权重对角阵（均 >= 0） */
    float r_diag[kMpcMaxNu]{}; /* 控制权重对角阵（均 > 0） */
    float u_min[kMpcMaxNu]{};
    float u_max[kMpcMaxNu]{};
    float tol{0.0f};        /* 梯度步收敛判据（<= 0 时默认 1e-4） */
    uint16_t max_iter{0u};  /* 单次完整求解最大迭代次数（0 时默认 60） */
};

class LinearMpcCore {
public:
    LinearMpcCore() noexcept = default;

    /* 预计算稠密预测矩阵与 Hessian 最大特征值，在初始化或模型变更时调用一次。 */
    bool Init(const LinearMpcConfig &cfg) noexcept;

    /* 运行期动态调整输入箱式约束（无需重算 Hessian）。 */
    bool UpdateBounds(const float *u_min, const float *u_max) noexcept;

    /* 启动新控制拍：构造线性项 g 并用上一拍解平移热启动。 */
    bool Begin(const float *x0, const float *x_ref = nullptr) noexcept;

    /* 执行最多 max_steps 次 FISTA 迭代（便于高实时任务分片求解）；收敛返回 true。 */
    bool Step(uint16_t max_steps) noexcept;

    /* 一步完整求解并提取首拍控制量 u0_out[nu]。 */
    bool Solve(const float *x0, const float *x_ref, float *u0_out) noexcept;

    void GetU0(float *u0_out) const noexcept;

    const LinearMpcConfig &Config() const noexcept { return cfg_; }
    uint8_t Nz() const noexcept { return nz_; }
    float StepSize() const noexcept { return step_size_; }
    uint16_t IterDone() const noexcept { return iter_done_; }
    bool Converged() const noexcept { return converged_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    LinearMpcConfig cfg_{};
    uint8_t nz_{0u}; /* nu * horizon */
    /* 稠密 QP：min 0.5 * z^T H z + g^T z，其中 H = S^T Q_bar S + R_bar。 */
    float s_mat_[kMpcMaxHorizon * kMpcMaxNx][kMpcMaxZ]{};
    float m_mat_[kMpcMaxHorizon * kMpcMaxNx][kMpcMaxNx]{};
    float h_mat_[kMpcMaxZ][kMpcMaxZ]{};
    float step_size_{0.0f}; /* 1 / L_max（由幂迭代估计 H 最大特征值） */

    /* FISTA 迭代与热启动状态（支持实时任务分片步进）。 */
    float g_vec_[kMpcMaxZ]{};
    float z_[kMpcMaxZ]{};
    float y_[kMpcMaxZ]{};
    float t_fista_{1.0f};
    uint16_t iter_done_{0u};
    bool converged_{false};
    bool initialized_{false};
};

template <std::size_t Nx, std::size_t Nu, std::size_t Horizon>
class LinearMpc {
    static_assert(Nx >= 1u && Nx <= kMpcMaxNx, "LinearMpc Nx 越界");
    static_assert(Nu >= 1u && Nu <= kMpcMaxNu, "LinearMpc Nu 越界");
    static_assert(Horizon >= 1u && Horizon <= kMpcMaxHorizon, "LinearMpc Horizon 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;

    LinearMpc() noexcept = default;

    bool Init(const LinearMpcConfig &cfg) noexcept {
        LinearMpcConfig c = cfg;
        c.nx = static_cast<uint8_t>(Nx);
        c.nu = static_cast<uint8_t>(Nu);
        c.horizon = static_cast<uint8_t>(Horizon);
        return core_.Init(c);
    }

    bool UpdateBounds(const InputVec &u_min, const InputVec &u_max) noexcept {
        return core_.UpdateBounds(u_min.data(), u_max.data());
    }

    bool Solve(const StateVec &x0, const StateVec &x_ref, InputVec &u0_out) noexcept {
        return core_.Solve(x0.data(), x_ref.data(), u0_out.data());
    }

    bool Begin(const StateVec &x0, const StateVec &x_ref) noexcept {
        return core_.Begin(x0.data(), x_ref.data());
    }

    bool Step(uint16_t max_steps) noexcept { return core_.Step(max_steps); }

    InputVec CurrentU0() const noexcept {
        InputVec u0{};
        core_.GetU0(u0.data());
        return u0;
    }

    const LinearMpcCore &Core() const noexcept { return core_; }
    uint16_t IterDone() const noexcept { return core_.IterDone(); }
    bool Converged() const noexcept { return core_.Converged(); }
    bool Initialized() const noexcept { return core_.Initialized(); }

private:
    LinearMpcCore core_{};
};

} // namespace jf
