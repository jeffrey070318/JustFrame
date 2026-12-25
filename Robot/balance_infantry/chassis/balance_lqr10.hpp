/**
 * @file balance_lqr10.hpp
 * @brief 10DOF 轮腿平衡稀疏 20x20 增益调度表查表（空洞拒绝 + 域外拒绝）与 LQR 控制器。
 */

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "math_utils.hpp"

namespace bi {

inline constexpr std::size_t kBal10Nx = 10u;
inline constexpr std::size_t kBal10Nu = 4u;

struct Schedule10Node {
    float gain[kBal10Nu][kBal10Nx]{};
    struct {
        float data[kBal10Nx]{};
    } equilibrium_state{};
    struct {
        float data[kBal10Nu]{};
    } equilibrium_input{};
    float axial_feedforward[2]{};
    bool valid{false};
};

struct Balance10LookupResult {
    float gain[kBal10Nu][kBal10Nx]{};
    float x_eq[kBal10Nx]{};
    float u_eq[kBal10Nu]{};
    float axial_ff[2]{};
    bool ok{false};
};

class BalanceLqr10 {
public:
    /* 稀疏 2D 双线性插值：域外或四顶点任一为无效空洞时直接拒绝（不钳位不外推）。 */
    static Balance10LookupResult Lookup(const float *left_grid, std::size_t n_left,
                                        const float *right_grid, std::size_t n_right,
                                        const Schedule10Node *nodes,
                                        float len_left_m, float len_right_m) noexcept {
        Balance10LookupResult out{};
        if (left_grid == nullptr || right_grid == nullptr || nodes == nullptr ||
            n_left < 2u || n_right < 2u ||
            !std::isfinite(len_left_m) || !std::isfinite(len_right_m))
            return out;

        if (len_left_m < left_grid[0] || len_left_m > left_grid[n_left - 1u] ||
            len_right_m < right_grid[0] || len_right_m > right_grid[n_right - 1u])
            return out;

        auto find_cell = [](const float *grid, std::size_t n, float x,
                            std::size_t &i0, float &t) noexcept -> bool {
            for (std::size_t i = 0u; i + 1u < n; ++i) {
                if (x >= grid[i] && x <= grid[i + 1u]) {
                    const float span = grid[i + 1u] - grid[i];
                    if (span <= 1e-9f)
                        return false;
                    i0 = i;
                    t = (x - grid[i]) / span;
                    return true;
                }
            }
            return false;
        };

        std::size_t il = 0u;
        std::size_t ir = 0u;
        float tl = 0.0f;
        float tr = 0.0f;
        if (!find_cell(left_grid, n_left, len_left_m, il, tl) ||
            !find_cell(right_grid, n_right, len_right_m, ir, tr))
            return out;

        const auto &n00 = nodes[il * n_right + ir];
        const auto &n01 = nodes[il * n_right + (ir + 1u)];
        const auto &n10 = nodes[(il + 1u) * n_right + ir];
        const auto &n11 = nodes[(il + 1u) * n_right + (ir + 1u)];
        if (!n00.valid || !n01.valid || !n10.valid || !n11.valid)
            return out;

        const float w00 = (1.0f - tl) * (1.0f - tr);
        const float w01 = (1.0f - tl) * tr;
        const float w10 = tl * (1.0f - tr);
        const float w11 = tl * tr;

        for (std::size_t u = 0u; u < kBal10Nu; ++u) {
            out.u_eq[u] = w00 * n00.equilibrium_input.data[u] +
                          w01 * n01.equilibrium_input.data[u] +
                          w10 * n10.equilibrium_input.data[u] +
                          w11 * n11.equilibrium_input.data[u];
            for (std::size_t x = 0u; x < kBal10Nx; ++x) {
                out.gain[u][x] = w00 * n00.gain[u][x] + w01 * n01.gain[u][x] +
                                 w10 * n10.gain[u][x] + w11 * n11.gain[u][x];
            }
        }
        for (std::size_t x = 0u; x < kBal10Nx; ++x) {
            out.x_eq[x] = w00 * n00.equilibrium_state.data[x] +
                          w01 * n01.equilibrium_state.data[x] +
                          w10 * n10.equilibrium_state.data[x] +
                          w11 * n11.equilibrium_state.data[x];
        }
        for (int i = 0; i < 2; ++i) {
            out.axial_ff[i] = w00 * n00.axial_feedforward[i] +
                              w01 * n01.axial_feedforward[i] +
                              w10 * n10.axial_feedforward[i] +
                              w11 * n11.axial_feedforward[i];
        }
        out.ok = true;
        return out;
    }

    /* 10 态 LQR 求解：u = u_eq - K * (x - x_ref)，其中 x[2]=yaw 自动做 [-pi, pi) 折回。 */
    static bool Compute(const Balance10LookupResult &sched,
                        const std::array<float, kBal10Nx> &x_meas,
                        const std::array<float, kBal10Nx> &x_ref,
                        const std::array<float, kBal10Nu> &u_limit,
                        std::array<float, kBal10Nu> &u_out) noexcept {
        u_out.fill(0.0f);
        if (!sched.ok)
            return false;

        std::array<float, kBal10Nx> err{};
        for (std::size_t i = 0u; i < kBal10Nx; ++i) {
            if (!std::isfinite(x_meas[i]) || !std::isfinite(x_ref[i]))
                return false;
            err[i] = (i == 2u) ? jf::WrapRad(x_meas[i] - x_ref[i]) : (x_meas[i] - x_ref[i]);
        }

        for (std::size_t u = 0u; u < kBal10Nu; ++u) {
            float val = sched.u_eq[u];
            for (std::size_t x = 0u; x < kBal10Nx; ++x)
                val -= sched.gain[u][x] * err[x];
            if (!std::isfinite(val)) {
                u_out.fill(0.0f);
                return false;
            }
            u_out[u] = jf::Clamp(val, -u_limit[u], u_limit[u]);
        }
        return true;
    }
};

} // namespace bi
