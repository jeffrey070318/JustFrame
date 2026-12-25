/**
 * @file mimo_leso.cpp
 * @brief 多变量线性扩张状态观测器实现。
 */

#include "mimo_leso.hpp"
#include <cmath>
#include <cstddef>
#include <cstring>

namespace jf {

bool MimoLeso::Init(uint8_t nz, uint8_t nu, uint8_t ny, const float *a_rm, const float *b_rm,
                    const float *c_rm, const float *l_rm) noexcept {
    if (nz == 0u || nz > kMimoLesoMaxNz || nu == 0u || nu > kMimoLesoMaxNu ||
        ny == 0u || ny > kMimoLesoMaxNy || a_rm == nullptr || b_rm == nullptr ||
        c_rm == nullptr || l_rm == nullptr) {
        return false;
    }

    std::memset(a_, 0, sizeof(a_));
    std::memset(b_, 0, sizeof(b_));
    std::memset(c_, 0, sizeof(c_));
    std::memset(l_, 0, sizeof(l_));
    std::memset(z_, 0, sizeof(z_));
    nz_ = nz;
    nu_ = nu;
    ny_ = ny;

    for (uint8_t i = 0u; i < nz; ++i) {
        for (uint8_t j = 0u; j < nz; ++j) {
            a_[i][j] = a_rm[static_cast<std::size_t>(i) * nz + j];
        }
        for (uint8_t j = 0u; j < nu; ++j) {
            b_[i][j] = b_rm[static_cast<std::size_t>(i) * nu + j];
        }
        for (uint8_t j = 0u; j < ny; ++j) {
            l_[i][j] = l_rm[static_cast<std::size_t>(i) * ny + j];
        }
    }
    for (uint8_t i = 0u; i < ny; ++i) {
        for (uint8_t j = 0u; j < nz; ++j) {
            c_[i][j] = c_rm[static_cast<std::size_t>(i) * nz + j];
        }
    }

    initialized_ = true;
    return true;
}

void MimoLeso::Reset(const float *z_init) noexcept {
    if (!initialized_) {
        return;
    }
    std::memset(z_, 0, sizeof(z_));
    if (z_init != nullptr) {
        std::memcpy(z_, z_init, static_cast<std::size_t>(nz_) * sizeof(float));
    }
}

bool MimoLeso::Step(const float *u, const float *y, float dt_s) noexcept {
    if (!initialized_ || u == nullptr || y == nullptr || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    float innov[kMimoLesoMaxNy]{};
    for (uint8_t i = 0u; i < ny_; ++i) {
        float cz = 0.0f;
        for (uint8_t j = 0u; j < nz_; ++j) {
            cz += c_[i][j] * z_[j];
        }
        innov[i] = y[i] - cz;
    }

    float z_next[kMimoLesoMaxNz]{};
    for (uint8_t i = 0u; i < nz_; ++i) {
        float dz = 0.0f;
        for (uint8_t j = 0u; j < nz_; ++j) {
            dz += a_[i][j] * z_[j];
        }
        for (uint8_t j = 0u; j < nu_; ++j) {
            dz += b_[i][j] * u[j];
        }
        for (uint8_t j = 0u; j < ny_; ++j) {
            dz += l_[i][j] * innov[j];
        }
        z_next[i] = z_[i] + dt_s * dz;
        if (!std::isfinite(z_next[i])) {
            return false;
        }
    }

    std::memcpy(z_, z_next, static_cast<std::size_t>(nz_) * sizeof(float));
    return true;
}

} // namespace jf
