/**
 * @file lqr.cpp
 * @brief 通用状态反馈 LQR 与 1D/2D 增益调度实现。
 */

#include "lqr.hpp"
#include "math_utils.hpp"
#include <cmath>
#include <cstddef>
#include <cstring>

namespace jf {

namespace {

bool FindBracket(const float *grid, uint8_t n, float q, uint8_t &i0, uint8_t &i1,
                 float &t) noexcept {
    if (grid == nullptr || n == 0u || !std::isfinite(q)) {
        return false;
    }
    for (uint8_t i = 1u; i < n; ++i) {
        if (grid[i] <= grid[i - 1u]) {
            return false;
        }
    }
    if (n == 1u || q <= grid[0]) {
        i0 = 0u;
        i1 = 0u;
        t = 0.0f;
        return true;
    }
    if (q >= grid[n - 1u]) {
        i0 = static_cast<uint8_t>(n - 1u);
        i1 = static_cast<uint8_t>(n - 1u);
        t = 0.0f;
        return true;
    }
    for (uint8_t i = 0u; i < static_cast<uint8_t>(n - 1u); ++i) {
        if (q >= grid[i] && q <= grid[i + 1u]) {
            i0 = i;
            i1 = static_cast<uint8_t>(i + 1u);
            t = (q - grid[i]) / (grid[i + 1u] - grid[i]);
            return true;
        }
    }
    return false;
}

} // namespace

bool LqrCore::Init(uint8_t nx, uint8_t nu, const float *k_row_major) noexcept {
    if (nx == 0u || nx > kLqrMaxStates || nu == 0u || nu > kLqrMaxInputs) {
        return false;
    }

    std::memset(k_, 0, sizeof(k_));
    std::memset(u_min_, 0, sizeof(u_min_));
    std::memset(u_max_, 0, sizeof(u_max_));
    use_limits_ = false;
    nx_ = nx;
    nu_ = nu;

    if (k_row_major != nullptr) {
        for (uint8_t i = 0u; i < nu; ++i) {
            for (uint8_t j = 0u; j < nx; ++j) {
                k_[i][j] = k_row_major[static_cast<std::size_t>(i) * nx + j];
            }
        }
    }
    return true;
}

void LqrCore::SetLimits(const float *u_min, const float *u_max) noexcept {
    if (u_min == nullptr || u_max == nullptr) {
        return;
    }
    for (uint8_t i = 0u; i < nu_; ++i) {
        u_min_[i] = u_min[i];
        u_max_[i] = u_max[i];
    }
    use_limits_ = true;
}

bool LqrCore::Compute(const float *x, const float *x_ref, const float *u_ff, float *u_out,
                      uint32_t *sat_mask_out) const noexcept {
    if (x == nullptr || u_out == nullptr || nx_ == 0u || nu_ == 0u) {
        return false;
    }

    uint32_t sat_mask = 0u;
    for (uint8_t i = 0u; i < nu_; ++i) {
        float u = (u_ff != nullptr) ? u_ff[i] : 0.0f;
        for (uint8_t j = 0u; j < nx_; ++j) {
            const float err = x[j] - ((x_ref != nullptr) ? x_ref[j] : 0.0f);
            if (!std::isfinite(err)) {
                return false;
            }
            u -= k_[i][j] * err;
        }
        if (use_limits_ && u_min_[i] <= u_max_[i]) {
            if (u < u_min_[i]) {
                u = u_min_[i];
                sat_mask |= (1u << i);
            }
            if (u > u_max_[i]) {
                u = u_max_[i];
                sat_mask |= (1u << i);
            }
        }
        u_out[i] = u;
    }

    if (sat_mask_out != nullptr) {
        *sat_mask_out = sat_mask;
    }
    return true;
}

bool LqrCore::Interp1D(const float *points, uint8_t count, const float *gains, uint8_t stride,
                       float query, float *out_gain) noexcept {
    if (gains == nullptr || out_gain == nullptr || stride == 0u) {
        return false;
    }

    uint8_t i0 = 0u;
    uint8_t i1 = 0u;
    float t = 0.0f;
    if (!FindBracket(points, count, query, i0, i1, t)) {
        return false;
    }

    const float *g0 = &gains[static_cast<std::size_t>(i0) * stride];
    const float *g1 = &gains[static_cast<std::size_t>(i1) * stride];
    for (uint8_t k = 0u; k < stride; ++k) {
        out_gain[k] = Lerp(g0[k], g1[k], t);
    }
    return true;
}

bool LqrCore::EvalPoly(const float *coeffs, uint8_t degree, uint8_t stride, float query,
                       float *out_gain) noexcept {
    if (coeffs == nullptr || out_gain == nullptr || stride == 0u || !std::isfinite(query)) {
        return false;
    }

    const uint8_t terms = static_cast<uint8_t>(degree + 1u);
    for (uint8_t s = 0u; s < stride; ++s) {
        const float *c = &coeffs[static_cast<std::size_t>(s) * terms];
        float acc = c[degree];
        for (int16_t d = static_cast<int16_t>(degree) - 1; d >= 0; --d) {
            acc = acc * query + c[d];
        }
        out_gain[s] = acc;
    }
    return true;
}

bool LqrCore::Interp2D(const float *grid_x, uint8_t nx_grid, const float *grid_y, uint8_t ny_grid,
                       const float *table, uint8_t stride, float qx, float qy,
                       float *out_gain) noexcept {
    if (table == nullptr || out_gain == nullptr || stride == 0u) {
        return false;
    }

    uint8_t ix0 = 0u;
    uint8_t ix1 = 0u;
    uint8_t iy0 = 0u;
    uint8_t iy1 = 0u;
    float tx = 0.0f;
    float ty = 0.0f;
    if (!FindBracket(grid_x, nx_grid, qx, ix0, ix1, tx) ||
        !FindBracket(grid_y, ny_grid, qy, iy0, iy1, ty)) {
        return false;
    }

    const float *g00 = &table[(static_cast<std::size_t>(iy0) * nx_grid + ix0) * stride];
    const float *g10 = &table[(static_cast<std::size_t>(iy0) * nx_grid + ix1) * stride];
    const float *g01 = &table[(static_cast<std::size_t>(iy1) * nx_grid + ix0) * stride];
    const float *g11 = &table[(static_cast<std::size_t>(iy1) * nx_grid + ix1) * stride];

    for (uint8_t k = 0u; k < stride; ++k) {
        const float gx0 = Lerp(g00[k], g10[k], tx);
        const float gx1 = Lerp(g01[k], g11[k], tx);
        out_gain[k] = Lerp(gx0, gx1, ty);
    }
    return true;
}

} // namespace jf
