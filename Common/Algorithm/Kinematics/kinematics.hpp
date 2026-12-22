/**
 * @file kinematics.hpp
 * @brief C++17 运动学与静态多态底盘解算策略标签（供 Chassis<KinT> 编译期零虚函数开销派发）。
 */

#pragma once

#include <array>
#include <cstdint>
#include "crank_slider.h"
#include "differential.h"
#include "five_bar.h"
#include "mecanum.h"
#include "omni3.h"
#include "omni4.h"
#include "robotics.h"
#include "serial_leg_cad.h"
#include "swerve.h"

namespace jf {

struct Omni4Kin {
    static constexpr uint8_t WHEEL_COUNT = 4u;
    static constexpr bool HAS_STEER = false;
    using Config = omni4_cfg_t;

    bool Init(const Config &cfg) noexcept { return omni4_init(&kin_, &cfg); }
    bool Inverse(float vx, float vy, float wz, const float *, std::array<float, 4> &wheel_out,
                 std::array<float, 4> &, float &scale_out) const noexcept {
        return omni4_inverse(&kin_, vx, vy, wz, wheel_out.data(), &scale_out);
    }
    bool Forward(const std::array<float, 4> &wheel, const float *, float &vx, float &vy,
                 float &wz) const noexcept {
        return omni4_forward(&kin_, wheel.data(), &vx, &vy, &wz);
    }
    bool ForceToTorque(float fx, float fy, float mz, std::array<float, 4> &tau_out) const noexcept {
        return omni4_force_to_torque(&kin_, fx, fy, mz, tau_out.data());
    }

    const omni4_t &Raw() const noexcept { return kin_; }

private:
    omni4_t kin_{};
};

struct Omni3Kin {
    static constexpr uint8_t WHEEL_COUNT = 3u;
    static constexpr bool HAS_STEER = false;
    using Config = omni3_cfg_t;

    bool Init(const Config &cfg) noexcept { return omni3_init(&kin_, &cfg); }
    bool Inverse(float vx, float vy, float wz, const float *, std::array<float, 4> &wheel_out,
                 std::array<float, 4> &, float &scale_out) const noexcept {
        wheel_out[3] = 0.0f;
        return omni3_inverse(&kin_, vx, vy, wz, wheel_out.data(), &scale_out);
    }
    bool Forward(const std::array<float, 4> &wheel, const float *, float &vx, float &vy,
                 float &wz) const noexcept {
        return omni3_forward(&kin_, wheel.data(), &vx, &vy, &wz);
    }

    const omni3_t &Raw() const noexcept { return kin_; }

private:
    omni3_t kin_{};
};

struct MecanumKin {
    static constexpr uint8_t WHEEL_COUNT = 4u;
    static constexpr bool HAS_STEER = false;
    using Config = mecanum_cfg_t;

    bool Init(const Config &cfg) noexcept { return mecanum_init(&kin_, &cfg); }
    bool Inverse(float vx, float vy, float wz, const float *, std::array<float, 4> &wheel_out,
                 std::array<float, 4> &, float &scale_out) const noexcept {
        return mecanum_inverse(&kin_, vx, vy, wz, wheel_out.data(), &scale_out);
    }
    bool Forward(const std::array<float, 4> &wheel, const float *, float &vx, float &vy,
                 float &wz) const noexcept {
        return mecanum_forward(&kin_, wheel.data(), &vx, &vy, &wz);
    }
    bool ForceToTorque(float fx, float fy, float mz, std::array<float, 4> &tau_out) const noexcept {
        return mecanum_force_to_torque(&kin_, fx, fy, mz, tau_out.data());
    }

    const mecanum_t &Raw() const noexcept { return kin_; }

private:
    mecanum_t kin_{};
};

struct SwerveKin {
    static constexpr uint8_t WHEEL_COUNT = 4u;
    static constexpr bool HAS_STEER = true;
    using Config = swerve_cfg_t;

    bool Init(const Config &cfg) noexcept { return swerve_init(&kin_, &cfg); }
    bool Inverse(float vx, float vy, float wz, const float *cur_steer,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &steer_out,
                 float &scale_out) const noexcept {
        return swerve_inverse(&kin_, vx, vy, wz, cur_steer, steer_out.data(), wheel_out.data(),
                              &scale_out);
    }
    bool Forward(const std::array<float, 4> &wheel, const float *steer, float &vx, float &vy,
                 float &wz) const noexcept {
        if (steer == nullptr) {
            return false;
        }
        return swerve_forward(&kin_, steer, wheel.data(), &vx, &vy, &wz);
    }

    const swerve_t &Raw() const noexcept { return kin_; }

private:
    swerve_t kin_{};
};

struct DifferentialKin {
    static constexpr uint8_t WHEEL_COUNT = 2u;
    static constexpr bool HAS_STEER = false;
    using Config = diff_cfg_t;

    bool Init(const Config &cfg) noexcept { return diff_kin_init(&kin_, &cfg); }
    bool Inverse(float vx, float, float wz, const float *, std::array<float, 4> &wheel_out,
                 std::array<float, 4> &, float &scale_out) const noexcept {
        wheel_out[2] = 0.0f;
        wheel_out[3] = 0.0f;
        return diff_kin_inverse(&kin_, vx, wz, &wheel_out[0], &wheel_out[1], &scale_out);
    }
    bool Forward(const std::array<float, 4> &wheel, const float *, float &vx, float &vy,
                 float &wz) const noexcept {
        vy = 0.0f;
        return diff_kin_forward(&kin_, wheel[0], wheel[1], &vx, &wz);
    }

    const diff_kin_t &Raw() const noexcept { return kin_; }

private:
    diff_kin_t kin_{};
};

} // namespace jf
