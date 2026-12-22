/**
 * @file algorithms.hpp
 * @brief C++17 核心算法定维模板封装：Rls<Dim>、Qekf、Vqf、Mahony、Madgwick、Biquad 与 TrajectoryProfile。
 */

#pragma once

#include <array>
#include <cstdint>
#include "ballistic_solver.h"
#include "biquad_filter.h"
#include "madgwick.h"
#include "mahony.h"
#include "qekf.h"
#include "rls.h"
#include "td_fhan.h"
#include "trajectory_profile.h"
#include "vqf.h"

namespace jf {

template <std::size_t Dim>
class Rls {
    static_assert(Dim >= 1u && Dim <= RLS_MAX_DIM, "Rls 维度须在 [1, RLS_MAX_DIM]");

public:
    using Vec = std::array<float, Dim>;

    Rls() noexcept = default;

    bool Init(const rls_cfg_t &cfg, const Vec &theta_init) noexcept {
        rls_cfg_t c = cfg;
        c.dim = static_cast<uint8_t>(Dim);
        return rls_init(&rls_, &c, theta_init.data());
    }

    void Reset(const Vec &theta_init) noexcept { rls_reset(&rls_, theta_init.data()); }

    bool Update(const Vec &phi, float y) noexcept { return rls_update(&rls_, phi.data(), y); }

    float Predict(const Vec &phi) const noexcept { return rls_predict(&rls_, phi.data()); }

    Vec Theta() const noexcept {
        Vec out{};
        for (std::size_t i = 0u; i < Dim; ++i) {
            out[i] = rls_.theta[i];
        }
        return out;
    }

    uint32_t AcceptCount() const noexcept { return rls_.accept_count; }
    uint32_t RejectCount() const noexcept { return rls_.reject_count; }
    const rls_t &Raw() const noexcept { return rls_; }

private:
    rls_t rls_{};
};

class Qekf {
public:
    Qekf() noexcept = default;
    explicit Qekf(const qekf_cfg_t &cfg) noexcept { (void)qekf_init(&ekf_, &cfg); }

    bool Init(const qekf_cfg_t &cfg) noexcept { return qekf_init(&ekf_, &cfg); }
    void Reset() noexcept { qekf_reset(&ekf_); }
    bool Update(const std::array<float, 3> &gyro, const std::array<float, 3> &accel,
                float dt_s) noexcept {
        return qekf_update(&ekf_, gyro.data(), accel.data(), dt_s);
    }

    const qekf_t &Raw() const noexcept { return ekf_; }

private:
    qekf_t ekf_{};
};

class Vqf {
public:
    Vqf() noexcept = default;

    bool Init(float dt_s) noexcept { return vqf_init(&vqf_, dt_s); }
    bool Init(float dt_s, const vqf_params_t &params) noexcept {
        return vqf_init_with_params(&vqf_, dt_s, &params);
    }
    void Reset() noexcept { vqf_reset(&vqf_); }
    void Update(const std::array<float, 3> &gyro, const std::array<float, 3> &accel) noexcept {
        vqf_update(&vqf_, gyro.data(), accel.data());
        vqf_output(&vqf_);
    }

    const vqf_t &Raw() const noexcept { return vqf_; }

private:
    vqf_t vqf_{};
};

class Biquad {
public:
    Biquad() noexcept = default;

    bool InitLpf(float fs_hz, float fc_hz) noexcept { return biquad_init_lpf(&bq_, fs_hz, fc_hz); }
    bool InitHpf(float fs_hz, float fc_hz) noexcept { return biquad_init_hpf(&bq_, fs_hz, fc_hz); }
    bool InitNotch(float fs_hz, float center_hz, float bw_hz) noexcept {
        return biquad_init_notch(&bq_, fs_hz, center_hz, bw_hz);
    }
    bool InitBpf(float fs_hz, float center_hz, float bw_hz) noexcept {
        return biquad_init_bpf(&bq_, fs_hz, center_hz, bw_hz);
    }
    void Reset(float x = 0.0f) noexcept { biquad_reset(&bq_, x); }
    float Update(float x) noexcept { return biquad_update(&bq_, x); }

private:
    biquad_filter_t bq_{};
};

} // namespace jf
