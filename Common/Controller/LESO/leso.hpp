/**
 * @file leso.hpp
 * @brief 连续时间全状态线性扩张状态观测器（LESO），估计状态与输入通道匹配总扰动。
 *
 * 模型形式：xhat' = A*xhat + B*(u_applied + dhat) + offset + Lx*(y - xhat)
 *          dhat' = Ld*(y - xhat)
 * 前向欧拉离散化，u_applied 须传入上一拍经全部限幅后的实际执行器输入。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace jf {

inline constexpr uint8_t kLesoMaxStates = 10u;
inline constexpr uint8_t kLesoMaxInputs = 4u;

enum class LesoStatus : uint8_t {
    kOk = 0u,
    kDisabled,
    kErrArg,
    kErrCfg,
    kErrData,
    kErrNotInit
};

struct LesoConfig {
    uint8_t nx{0u};
    uint8_t nu{0u};
    float sample_time_s{0.0f};
    float a[kLesoMaxStates][kLesoMaxStates]{};
    float b[kLesoMaxStates][kLesoMaxInputs]{};
    float offset[kLesoMaxStates]{};
    float lx[kLesoMaxStates][kLesoMaxStates]{};
    float ld[kLesoMaxInputs][kLesoMaxStates]{};
    float disturbance_limit[kLesoMaxInputs]{};
};

struct LesoOutput {
    float state[kLesoMaxStates]{};
    float disturbance[kLesoMaxInputs]{};
};

class LesoCore {
public:
    LesoCore() noexcept = default;

    static bool ConfigValid(const LesoConfig &cfg) noexcept;

    LesoStatus Init(const LesoConfig &cfg, const float *initial) noexcept;
    LesoStatus Reset(const float *initial) noexcept;
    LesoStatus Update(const float *measurement, const float *applied, float dt_s, bool enabled,
                      LesoOutput &out) noexcept;

    const LesoConfig &Config() const noexcept { return cfg_; }
    const float *State() const noexcept { return state_; }
    const float *Disturbance() const noexcept { return disturbance_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    LesoConfig cfg_{};
    float state_[kLesoMaxStates]{};
    float disturbance_[kLesoMaxInputs]{};
    bool initialized_{false};
};

template <std::size_t Nx, std::size_t Nu>
class Leso {
    static_assert(Nx >= 1u && Nx <= kLesoMaxStates, "Leso Nx 越界");
    static_assert(Nu >= 1u && Nu <= kLesoMaxInputs, "Leso Nu 越界");

public:
    using StateVec = std::array<float, Nx>;
    using InputVec = std::array<float, Nu>;

    Leso() noexcept = default;

    LesoStatus Init(const LesoConfig &cfg, const StateVec &initial) noexcept {
        float init_buf[kLesoMaxStates]{};
        for (std::size_t i = 0u; i < Nx; ++i) {
            init_buf[i] = initial[i];
        }
        LesoConfig c = cfg;
        c.nx = static_cast<uint8_t>(Nx);
        c.nu = static_cast<uint8_t>(Nu);
        return core_.Init(c, init_buf);
    }

    LesoStatus Reset(const StateVec &initial) noexcept {
        float init_buf[kLesoMaxStates]{};
        for (std::size_t i = 0u; i < Nx; ++i) {
            init_buf[i] = initial[i];
        }
        return core_.Reset(init_buf);
    }

    LesoStatus Update(const StateVec &meas, const InputVec &applied, float dt_s, bool enabled,
                      StateVec &state_out, InputVec &dist_out) noexcept {
        float m_buf[kLesoMaxStates]{};
        float u_buf[kLesoMaxInputs]{};
        for (std::size_t i = 0u; i < Nx; ++i) {
            m_buf[i] = meas[i];
        }
        for (std::size_t i = 0u; i < Nu; ++i) {
            u_buf[i] = applied[i];
        }
        LesoOutput raw_out{};
        const LesoStatus st = core_.Update(m_buf, u_buf, dt_s, enabled, raw_out);
        for (std::size_t i = 0u; i < Nx; ++i) {
            state_out[i] = raw_out.state[i];
        }
        for (std::size_t i = 0u; i < Nu; ++i) {
            dist_out[i] = raw_out.disturbance[i];
        }
        return st;
    }

    const LesoCore &Core() const noexcept { return core_; }

private:
    LesoCore core_{};
};

} // namespace jf
