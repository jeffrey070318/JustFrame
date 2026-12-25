/**
 * @file motor_interface.hpp
 * @brief 统一零堆 C++17 电机多态基类、SI 反馈结构与通用控制指令。
 */

#pragma once

#include <cstdint>
#include "bsp_status.h"
#include "cycle_value.hpp"

namespace jf {

/* 统一 SI 单位电机状态反馈（rad、rad/s、N·m、A、℃）。 */
struct MotorFeedback {
    CycleAngle abs_angle{};
    float total_angle_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float current_a{0.0f};
    float temp_c{0.0f};
    bool valid{false};
    bool online{false};
    bool overtemp{false};
};

/* 通用电机控制指令，按 mode 解释对应物理量字段。 */
struct MotorCmd {
    enum class Mode : uint8_t {
        RELAX = 0u,
        CURRENT,
        TORQUE,
        VELOCITY,
        POS_VEL,
        MIT
    };

    Mode mode{Mode::RELAX};
    float current_a{0.0f};
    float torque_nm{0.0f};
    float vel_rad_s{0.0f};
    float pos_rad{0.0f};
    float kp{0.0f};
    float kd{0.0f};

    static constexpr MotorCmd Relax() noexcept { return MotorCmd{}; }

    static constexpr MotorCmd Current(float a) noexcept {
        MotorCmd c{};
        c.mode = Mode::CURRENT;
        c.current_a = a;
        return c;
    }

    static constexpr MotorCmd Torque(float nm) noexcept {
        MotorCmd c{};
        c.mode = Mode::TORQUE;
        c.torque_nm = nm;
        return c;
    }

    static constexpr MotorCmd Velocity(float rad_s) noexcept {
        MotorCmd c{};
        c.mode = Mode::VELOCITY;
        c.vel_rad_s = rad_s;
        return c;
    }

    static constexpr MotorCmd PosVel(float rad, float max_vel_rad_s) noexcept {
        MotorCmd c{};
        c.mode = Mode::POS_VEL;
        c.pos_rad = rad;
        c.vel_rad_s = max_vel_rad_s;
        return c;
    }

    static constexpr MotorCmd Mit(float pos, float vel, float kp_v, float kd_v,
                                  float torque) noexcept {
        MotorCmd c{};
        c.mode = Mode::MIT;
        c.pos_rad = pos;
        c.vel_rad_s = vel;
        c.kp = kp_v;
        c.kd = kd_v;
        c.torque_nm = torque;
        return c;
    }
};

/* 零堆多态电机基类；非虚保护析构禁止通过基类指针 delete，避免拉入 operator delete。 */
class IMotor {
public:
    virtual bsp_status_t Enable() noexcept = 0;
    virtual bsp_status_t Disable() noexcept = 0;
    virtual bsp_status_t Relax() noexcept { return Control(MotorCmd::Relax()); }
    virtual bsp_status_t Control(const MotorCmd &cmd) noexcept = 0;
    virtual MotorFeedback GetFeedback() const noexcept = 0;
    virtual bool IsOnline() const noexcept = 0;
    virtual bsp_status_t ClearError() noexcept { return BSP_OK; }
    virtual bsp_status_t SaveZero() noexcept { return BSP_ERR_UNSUPPORTED; }

protected:
    ~IMotor() = default;
};

} // namespace jf
