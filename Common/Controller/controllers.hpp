/**
 * @file controllers.hpp
 * @brief C++17 控制器统一模板封装：Pid、定维 Lqr<Nx, Nu>、Smc、定维 Leso<Nx, Nu>、Ldob、定维 LinearMpc<Nx, Nu, Horizon> 与 Agc。
 */

#pragma once

#include <array>
#include <cstdint>
#include "agc.h"
#include "ldob.h"
#include "leso.h"
#include "linear_mpc.h"
#include "lqr.h"
#include "pid.h"
#include "smc.h"

namespace jf {

class Pid {
public:
    Pid() noexcept = default;
    explicit Pid(const pid_cfg_t &cfg) noexcept { (void)pid_init(&pid_, &cfg); }

    bool Init(const pid_cfg_t &cfg) noexcept { return pid_init(&pid_, &cfg); }
    bool SetConfig(const pid_cfg_t &cfg) noexcept { return pid_set_config(&pid_, &cfg); }
    void Reset(float measure = 0.0f) noexcept { pid_reset(&pid_, measure); }

    float Step(const pid_input_t &in) noexcept { return pid_step(&pid_, &in); }
    float Update(float ref, float measure, float dt_s) noexcept {
        return pid_update(&pid_, ref, measure, dt_s);
    }
    float UpdateFF(float ref, float measure, float ff, float dt_s) noexcept {
        return pid_update_ff(&pid_, ref, measure, ff, dt_s);
    }
    float UpdateExt(float measure, float error, float measure_rate, float dt_s) noexcept {
        return pid_update_ext(&pid_, measure, error, measure_rate, dt_s);
    }

    bool TrackApplied(float applied) noexcept { return pid_track_applied(&pid_, applied); }
    bool ReconfigureTracked(const pid_cfg_t &cfg, const pid_input_t &in,
                            float target_output) noexcept {
        return pid_reconfigure_tracked(&pid_, &cfg, &in, target_output);
    }

    const pid_state_t &State() const noexcept { return pid_.state; }
    const pid_diag_t &Diag() const noexcept { return pid_.state.diag; }
    const pid_t &Raw() const noexcept { return pid_; }

private:
    pid_t pid_{};
};

template <std::size_t Nx, std::size_t Nu>
class Lqr {
    static_assert(Nx >= 1u && Nx <= LQR_MAX_STATES, "Lqr Nx 越界");
    static_assert(Nu >= 1u && Nu <= LQR_MAX_INPUTS, "Lqr Nu 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;
    using GainMat = std::array<float, Nu * Nx>;

    Lqr() noexcept = default;
    explicit Lqr(const GainMat &k_row_major) noexcept { (void)Init(k_row_major); }

    bool Init(const GainMat &k_row_major) noexcept {
        return lqr_init(&lqr_, static_cast<uint8_t>(Nx), static_cast<uint8_t>(Nu),
                        k_row_major.data());
    }

    void SetLimits(const InputVec &u_min, const InputVec &u_max) noexcept {
        lqr_set_limits(&lqr_, u_min.data(), u_max.data());
    }

    bool Compute(const StateVec &x, InputVec &u_out, uint32_t *sat_mask = nullptr) const noexcept {
        return lqr_compute(&lqr_, x.data(), nullptr, nullptr, u_out.data(), sat_mask);
    }

    bool Compute(const StateVec &x, const StateVec &x_ref, const InputVec &u_ff, InputVec &u_out,
                 uint32_t *sat_mask = nullptr) const noexcept {
        return lqr_compute(&lqr_, x.data(), x_ref.data(), u_ff.data(), u_out.data(), sat_mask);
    }

    template <std::size_t Points>
    static bool Interp1D(const std::array<float, Points> &pts,
                         const std::array<float, Points * Nu * Nx> &table, float query,
                         GainMat &out_gain) noexcept {
        return lqr_interp_1d(pts.data(), static_cast<uint8_t>(Points), table.data(),
                             static_cast<uint8_t>(Nu * Nx), query, out_gain.data());
    }

private:
    lqr_t lqr_{};
};

class Smc {
public:
    Smc() noexcept = default;
    explicit Smc(const smc_cfg_t &cfg) noexcept { (void)smc_init(&smc_, &cfg); }

    bool Init(const smc_cfg_t &cfg) noexcept { return smc_init(&smc_, &cfg); }
    void Reset(float ref = 0.0f, float dref = 0.0f) noexcept { smc_reset(&smc_, ref, dref); }
    float Update(float x, float dx, float ref, float dt_s) noexcept {
        return smc_update(&smc_, x, dx, ref, dt_s);
    }

    const smc_t &Raw() const noexcept { return smc_; }

private:
    smc_t smc_{};
};

template <std::size_t Nx, std::size_t Nu>
class Leso {
    static_assert(Nx >= 1u && Nx <= LESO_MAX_STATES, "Leso Nx 越界");
    static_assert(Nu >= 1u && Nu <= LESO_MAX_INPUTS, "Leso Nu 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;

    Leso() noexcept = default;

    leso_status_t Init(const leso_cfg_t &cfg, const StateVec &initial) noexcept {
        float init_buf[LESO_MAX_STATES] = {};
        for (std::size_t i = 0u; i < Nx; ++i) {
            init_buf[i] = initial[i];
        }
        leso_cfg_t c = cfg;
        c.nx = static_cast<uint8_t>(Nx);
        c.nu = static_cast<uint8_t>(Nu);
        return leso_init(&obs_, &c, init_buf);
    }

    leso_status_t Update(const StateVec &meas, const InputVec &applied, float dt_s, bool enabled,
                         StateVec &state_out, InputVec &dist_out) noexcept {
        float m_buf[LESO_MAX_STATES] = {};
        float u_buf[LESO_MAX_INPUTS] = {};
        for (std::size_t i = 0u; i < Nx; ++i) {
            m_buf[i] = meas[i];
        }
        for (std::size_t i = 0u; i < Nu; ++i) {
            u_buf[i] = applied[i];
        }
        leso_out_t raw_out{};
        const leso_status_t st = leso_update(&obs_, m_buf, u_buf, dt_s, enabled, &raw_out);
        for (std::size_t i = 0u; i < Nx; ++i) {
            state_out[i] = raw_out.state[i];
        }
        for (std::size_t i = 0u; i < Nu; ++i) {
            dist_out[i] = raw_out.disturbance[i];
        }
        return st;
    }

private:
    leso_t obs_{};
};

class Ldob {
public:
    Ldob() noexcept = default;
    explicit Ldob(const ldob_cfg_t &cfg) noexcept { (void)ldob_init(&dob_, &cfg); }

    bool Init(const ldob_cfg_t &cfg) noexcept { return ldob_init(&dob_, &cfg); }
    void Reset(float vel = 0.0f) noexcept { ldob_reset(&dob_, vel); }
    float Update(float u_applied, float vel, float dt_s) noexcept {
        return ldob_update(&dob_, u_applied, vel, dt_s);
    }

private:
    ldob_t dob_{};
};

template <std::size_t Nx, std::size_t Nu, std::size_t Horizon>
class LinearMpc {
    static_assert(Nx >= 1u && Nx <= MPC_MAX_NX, "LinearMpc Nx 越界");
    static_assert(Nu >= 1u && Nu <= MPC_MAX_NU, "LinearMpc Nu 越界");
    static_assert(Horizon >= 1u && Horizon <= MPC_MAX_HORIZON, "LinearMpc Horizon 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;

    LinearMpc() noexcept = default;

    bool Init(const linear_mpc_cfg_t &cfg) noexcept {
        linear_mpc_cfg_t c = cfg;
        c.nx = static_cast<uint8_t>(Nx);
        c.nu = static_cast<uint8_t>(Nu);
        c.horizon = static_cast<uint8_t>(Horizon);
        return linear_mpc_init(&mpc_, &c);
    }

    bool UpdateBounds(const InputVec &u_min, const InputVec &u_max) noexcept {
        return linear_mpc_update_bounds(&mpc_, u_min.data(), u_max.data());
    }

    bool Solve(const StateVec &x0, const StateVec &x_ref, InputVec &u0_out) noexcept {
        return linear_mpc_solve(&mpc_, x0.data(), x_ref.data(), u0_out.data());
    }

    bool Begin(const StateVec &x0, const StateVec &x_ref) noexcept {
        return linear_mpc_begin(&mpc_, x0.data(), x_ref.data());
    }

    bool Step(uint16_t max_steps) noexcept { return linear_mpc_step(&mpc_, max_steps); }

    InputVec CurrentU0() const noexcept {
        InputVec u0{};
        linear_mpc_get_u0(&mpc_, u0.data());
        return u0;
    }

private:
    linear_mpc_t mpc_{};
};

class Agc {
public:
    Agc() noexcept = default;
    Agc(const agc_cfg_t &cfg, float init_out) noexcept { (void)agc_init(&agc_, &cfg, init_out); }

    bool Init(const agc_cfg_t &cfg, float init_out) noexcept {
        return agc_init(&agc_, &cfg, init_out);
    }
    float Step(float measured_vpp) noexcept { return agc_step(&agc_, measured_vpp); }
    bool Locked() const noexcept { return agc_.locked; }
    float Output() const noexcept { return agc_.out; }

private:
    agc_t agc_{};
};

} // namespace jf
