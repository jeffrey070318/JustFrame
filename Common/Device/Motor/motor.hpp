/**
 * @file motor.hpp
 * @brief 统一零堆 C++17 电机抽象接口（借鉴 XRobot Motor.hpp：统一 SI 反馈、模式指令、多态基类与过温保护，同时保留 JustFrame 确定性合帧与毛刺过滤）。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "bsp_status.h"
#include "cycle_value.hpp"
#include "dc_motor.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "lk_motor.h"
#include "lz_motor.h"

namespace jf {

struct MotorFeedback {
    CycleAngle abs_angle{};      /* 单圈归一化角 [0, 2pi) [rad] */
    float total_angle_rad{0.0f}; /* 多圈连续角度 [rad] */
    float vel_rad_s{0.0f};       /* 输出轴角速度 [rad/s] */
    float torque_nm{0.0f};       /* 输出轴转矩 [N·m] */
    float current_a{0.0f};       /* 电机电流 [A] */
    float temp_c{0.0f};          /* 驱动/线圈温度 [℃] */
    bool valid{false};
    bool online{false};
    bool overtemp{false};
};

struct MotorCmd {
    enum class Mode : uint8_t {
        RELAX = 0u,
        CURRENT,   /* 电流控制（current_a [A]） */
        TORQUE,    /* 力矩控制（torque_nm [N·m]） */
        VELOCITY,  /* 速度控制（vel_rad_s [rad/s]） */
        POS_VEL,   /* 位置速度控制（pos_rad [rad], vel_rad_s [rad/s]） */
        MIT        /* MIT 混合阻抗（pos_rad, vel_rad_s, kp, kd, torque_nm） */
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
        MotorCmd c;
        c.mode = Mode::CURRENT;
        c.current_a = a;
        return c;
    }
    static constexpr MotorCmd Torque(float nm) noexcept {
        MotorCmd c;
        c.mode = Mode::TORQUE;
        c.torque_nm = nm;
        return c;
    }
    static constexpr MotorCmd Velocity(float rad_s) noexcept {
        MotorCmd c;
        c.mode = Mode::VELOCITY;
        c.vel_rad_s = rad_s;
        return c;
    }
    static constexpr MotorCmd PosVel(float rad, float max_vel_rad_s) noexcept {
        MotorCmd c;
        c.mode = Mode::POS_VEL;
        c.pos_rad = rad;
        c.vel_rad_s = max_vel_rad_s;
        return c;
    }
    static constexpr MotorCmd Mit(float pos, float vel, float kp_v, float kd_v,
                                  float torque) noexcept {
        MotorCmd c;
        c.mode = Mode::MIT;
        c.pos_rad = pos;
        c.vel_rad_s = vel;
        c.kp = kp_v;
        c.kd = kd_v;
        c.torque_nm = torque;
        return c;
    }
};

/* 零堆多态电机基类：供 Chassis / Gimbal / Launcher / MotorTest 统一持有，无需 RTTI/异常。 */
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
    /* 零堆框架禁止 delete 多态基类指针，非虚保护析构避免在固件中拉入 operator delete。 */
    ~IMotor() = default;
};

/* 大疆 M3508 / M2006 / GM6020：内置转矩常数 Kt（含减速比换算）与可选过温归零保护。 */
class DjiMotor final : public IMotor {
public:
    static void ResetRegistry() noexcept { dji_motor_reset_registry(); }
    static bsp_status_t FlushAll() noexcept { return dji_motor_flush_all(); }

    /* 默认输出轴转矩常数 [N·m / A]（未乘减速比时为电机轴常数；M3508=0.3/19.2, M2006=0.18/36, GM6020=0.741）。 */
    static float DefaultKtNmPerA(dji_motor_type_t type, float gear_ratio) noexcept {
        const float gr = (gear_ratio > 0.0f) ? gear_ratio : 1.0f;
        switch (type) {
        case DJI_MOTOR_M3508:       return (0.30f / 19.2032f) * gr;
        case DJI_MOTOR_M2006:       return (0.18f / 36.0f) * gr;
        case DJI_MOTOR_GM6020_CURR: return 0.741f * gr;
        case DJI_MOTOR_GM6020_VOLT: return 0.741f * gr;
        default:                    return 0.0f;
        }
    }

    DjiMotor() noexcept = default;

    bsp_status_t Init(const dji_motor_cfg_t &cfg, float overtemp_c = 75.0f,
                      float custom_kt_nm_per_a = 0.0f) noexcept {
        const bsp_status_t st = dji_motor_init(&dev_, &cfg);
        if (st != BSP_OK) {
            return st;
        }
        overtemp_c_ = overtemp_c;
        kt_nm_per_a_ = (custom_kt_nm_per_a > 0.0f)
                           ? custom_kt_nm_per_a
                           : DefaultKtNmPerA(cfg.type, cfg.gear_ratio);
        return BSP_OK;
    }

    bsp_status_t Enable() noexcept override {
        dji_motor_set_enable(&dev_, true);
        return BSP_OK;
    }

    bsp_status_t Disable() noexcept override {
        dji_motor_set_enable(&dev_, false);
        return BSP_OK;
    }

    bsp_status_t Control(const MotorCmd &cmd) noexcept override {
        dji_motor_state_t st{};
        dji_motor_get_state(&dev_, &st);
        if (overtemp_c_ > 0.0f && static_cast<float>(st.temp_c) >= overtemp_c_) {
            (void)dji_motor_set_raw(&dev_, 0);
            return BSP_ERR_BUSY;
        }

        if (cmd.mode == MotorCmd::Mode::RELAX) {
            return dji_motor_set_raw(&dev_, 0);
        }
        if (cmd.mode == MotorCmd::Mode::CURRENT) {
            return dji_motor_set_current_a(&dev_, cmd.current_a);
        }
        if (cmd.mode == MotorCmd::Mode::TORQUE) {
            if (kt_nm_per_a_ <= 1e-6f) {
                return BSP_ERR_UNSUPPORTED;
            }
            return dji_motor_set_current_a(&dev_, cmd.torque_nm / kt_nm_per_a_);
        }
        return BSP_ERR_UNSUPPORTED;
    }

    MotorFeedback GetFeedback() const noexcept override {
        dji_motor_state_t st{};
        dji_motor_get_state(&dev_, &st);
        MotorFeedback fb;
        fb.abs_angle = CycleAngle(st.angle_rad);
        fb.total_angle_rad = st.total_angle_rad;
        fb.vel_rad_s = st.vel_rad_s;
        fb.current_a = st.current_a;
        fb.torque_nm = st.current_a * kt_nm_per_a_;
        fb.temp_c = static_cast<float>(st.temp_c);
        fb.valid = st.valid;
        fb.online = st.online;
        fb.overtemp = (overtemp_c_ > 0.0f) && (fb.temp_c >= overtemp_c_);
        return fb;
    }

    bool IsOnline() const noexcept override {
        dji_motor_state_t st{};
        dji_motor_get_state(&dev_, &st);
        return st.online;
    }

    bsp_status_t SetZeroEcd(uint16_t ecd) noexcept { return dji_motor_set_zero_ecd(&dev_, ecd); }
    bool ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept {
        return dji_motor_parse_frame(&dev_, data, now_ms);
    }
    dji_motor_t &Raw() noexcept { return dev_; }
    const dji_motor_t &Raw() const noexcept { return dev_; }

private:
    dji_motor_t dev_{};
    float kt_nm_per_a_{0.0f};
    float overtemp_c_{75.0f};
};

/* 达妙 DM 系列：MIT / 位置速度 / 纯速度 / 纯力矩统一控制 + 内置毛刺保护与过温自动失能。 */
class DmMotor final : public IMotor {
public:
    DmMotor() noexcept = default;

    bsp_status_t Init(const dm_motor_cfg_t &cfg, float overtemp_mos_c = 85.0f,
                      float overtemp_rotor_c = 90.0f) noexcept {
        overtemp_mos_c_ = overtemp_mos_c;
        overtemp_rotor_c_ = overtemp_rotor_c;
        return dm_motor_init(&dev_, &cfg);
    }

    bsp_status_t Enable() noexcept override { return dm_motor_enable(&dev_); }
    bsp_status_t Disable() noexcept override { return dm_motor_disable(&dev_); }
    bsp_status_t ClearError() noexcept override { return dm_motor_clear_error(&dev_); }
    bsp_status_t SaveZero() noexcept override { return dm_motor_save_zero(&dev_); }

    bsp_status_t Control(const MotorCmd &cmd) noexcept override {
        dm_motor_state_t st{};
        dm_motor_get_state(&dev_, &st);
        if ((overtemp_mos_c_ > 0.0f && st.mos_temp_c >= overtemp_mos_c_) ||
            (overtemp_rotor_c_ > 0.0f && st.rotor_temp_c >= overtemp_rotor_c_)) {
            (void)dm_motor_disable(&dev_);
            return BSP_ERR_BUSY;
        }

        switch (cmd.mode) {
        case MotorCmd::Mode::RELAX:    return dm_motor_send_torque(&dev_, 0.0f);
        case MotorCmd::Mode::TORQUE:   return dm_motor_send_torque(&dev_, cmd.torque_nm);
        case MotorCmd::Mode::VELOCITY: return dm_motor_send_vel(&dev_, cmd.vel_rad_s);
        case MotorCmd::Mode::POS_VEL:  return dm_motor_send_pos_vel(&dev_, cmd.pos_rad, cmd.vel_rad_s);
        case MotorCmd::Mode::MIT:
            return dm_motor_send_mit(&dev_, cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd,
                                     cmd.torque_nm);
        default:
            return BSP_ERR_UNSUPPORTED;
        }
    }

    MotorFeedback GetFeedback() const noexcept override {
        dm_motor_state_t st{};
        dm_motor_get_state(&dev_, &st);
        MotorFeedback fb;
        fb.abs_angle = CycleAngle(st.pos_rad);
        fb.total_angle_rad = st.pos_rad;
        fb.vel_rad_s = st.vel_rad_s;
        fb.torque_nm = st.torque_nm;
        fb.temp_c = (st.rotor_temp_c > st.mos_temp_c) ? st.rotor_temp_c : st.mos_temp_c;
        fb.valid = st.valid;
        fb.online = st.online;
        fb.overtemp = (overtemp_mos_c_ > 0.0f && st.mos_temp_c >= overtemp_mos_c_) ||
                      (overtemp_rotor_c_ > 0.0f && st.rotor_temp_c >= overtemp_rotor_c_);
        return fb;
    }

    bool IsOnline() const noexcept override {
        dm_motor_state_t st{};
        dm_motor_get_state(&dev_, &st);
        return st.online;
    }

    bsp_status_t SetZeroOffset(float rad) noexcept { return dm_motor_set_zero_offset(&dev_, rad); }
    bool ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept {
        return dm_motor_parse_frame(&dev_, data, now_ms);
    }
    dm_motor_t &Raw() noexcept { return dev_; }
    const dm_motor_t &Raw() const noexcept { return dev_; }

private:
    dm_motor_t dev_{};
    float overtemp_mos_c_{85.0f};
    float overtemp_rotor_c_{90.0f};
};

/* 瓴控 LK 系列电机（MF9025 / MG）。 */
class LkMotor final : public IMotor {
public:
    LkMotor() noexcept = default;

    bsp_status_t Init(const lk_motor_cfg_t &cfg, float kt_nm_per_a = 0.32f) noexcept {
        kt_nm_per_a_ = kt_nm_per_a;
        return lk_motor_init(&dev_, &cfg);
    }

    bsp_status_t Enable() noexcept override { return lk_motor_enable(&dev_); }
    bsp_status_t Disable() noexcept override { return lk_motor_disable(&dev_); }

    bsp_status_t Control(const MotorCmd &cmd) noexcept override {
        if (cmd.mode == MotorCmd::Mode::RELAX) {
            return lk_motor_set_current_a(&dev_, 0.0f);
        }
        if (cmd.mode == MotorCmd::Mode::CURRENT) {
            return lk_motor_set_current_a(&dev_, cmd.current_a);
        }
        if (cmd.mode == MotorCmd::Mode::TORQUE && kt_nm_per_a_ > 1e-6f) {
            return lk_motor_set_current_a(&dev_, cmd.torque_nm / kt_nm_per_a_);
        }
        return BSP_ERR_UNSUPPORTED;
    }

    MotorFeedback GetFeedback() const noexcept override {
        lk_motor_state_t st{};
        lk_motor_get_state(&dev_, &st);
        MotorFeedback fb;
        fb.abs_angle = CycleAngle(st.angle_rad);
        fb.total_angle_rad = st.total_angle_rad;
        fb.vel_rad_s = st.vel_rad_s;
        fb.current_a = st.current_a;
        fb.torque_nm = st.current_a * kt_nm_per_a_;
        fb.temp_c = static_cast<float>(st.temp_c);
        fb.valid = (st.rx_count > 0u);
        fb.online = st.online;
        return fb;
    }

    bool IsOnline() const noexcept override {
        lk_motor_state_t st{};
        lk_motor_get_state(&dev_, &st);
        return st.online;
    }

    lk_motor_t &Raw() noexcept { return dev_; }

private:
    lk_motor_t dev_{};
    float kt_nm_per_a_{0.32f};
};

/* 灵足时代 RS00~RS06 一体化关节电机。 */
class LzMotor final : public IMotor {
public:
    LzMotor() noexcept = default;

    bsp_status_t Init(const lz_motor_cfg_t &cfg) noexcept { return lz_motor_init(&dev_, &cfg); }
    bsp_status_t Enable() noexcept override { return lz_motor_enable(&dev_); }
    bsp_status_t Disable() noexcept override { return lz_motor_disable(&dev_, false); }
    bsp_status_t ClearError() noexcept override { return lz_motor_disable(&dev_, true); }
    bsp_status_t SaveZero() noexcept override { return lz_motor_set_zero(&dev_); }

    bsp_status_t Control(const MotorCmd &cmd) noexcept override {
        switch (cmd.mode) {
        case MotorCmd::Mode::RELAX:
            return lz_motor_send_motion(&dev_, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        case MotorCmd::Mode::TORQUE:
            return lz_motor_send_motion(&dev_, cmd.torque_nm, 0.0f, 0.0f, 0.0f, 0.0f);
        case MotorCmd::Mode::CURRENT:
            return lz_motor_send_current(&dev_, cmd.current_a);
        case MotorCmd::Mode::VELOCITY:
            return lz_motor_send_speed(&dev_, cmd.vel_rad_s, 0.0f);
        case MotorCmd::Mode::POS_VEL:
            return lz_motor_send_pos_csp(&dev_, cmd.pos_rad, cmd.vel_rad_s);
        case MotorCmd::Mode::MIT:
            return lz_motor_send_motion(&dev_, cmd.torque_nm, cmd.pos_rad, cmd.vel_rad_s, cmd.kp,
                                        cmd.kd);
        default:
            return BSP_ERR_UNSUPPORTED;
        }
    }

    MotorFeedback GetFeedback() const noexcept override {
        lz_motor_state_t st{};
        lz_motor_get_state(&dev_, &st);
        MotorFeedback fb;
        fb.abs_angle = CycleAngle(st.pos_rad);
        fb.total_angle_rad = st.pos_rad;
        fb.vel_rad_s = st.vel_rad_s;
        fb.torque_nm = st.torque_nm;
        fb.temp_c = st.temp_c;
        fb.valid = (st.rx_count > 0u);
        fb.online = st.online;
        fb.overtemp = (st.fault_bits & LZ_FAULT_OVERTEMP) != 0u;
        return fb;
    }

    bool IsOnline() const noexcept override {
        lz_motor_state_t st{};
        lz_motor_get_state(&dev_, &st);
        return st.online;
    }

    lz_motor_t &Raw() noexcept { return dev_; }

private:
    lz_motor_t dev_{};
};

/* 6P 直流编码电机（电赛/差速车直接复用统一 IMotor 接口）。 */
class DcMotor final : public IMotor {
public:
    DcMotor() noexcept = default;

    bsp_status_t Init(const dc_motor_cfg_t &cfg) noexcept { return dc_motor_init(&dev_, &cfg); }
    bsp_status_t Enable() noexcept override {
        dc_motor_set_enable(&dev_, true);
        return BSP_OK;
    }
    bsp_status_t Disable() noexcept override {
        dc_motor_stop(&dev_);
        return BSP_OK;
    }
    bsp_status_t Control(const MotorCmd &cmd) noexcept override {
        if (cmd.mode == MotorCmd::Mode::RELAX) {
            return dc_motor_set_duty(&dev_, 0.0f);
        }
        /* CURRENT 字段直接按归一化占空比 [-1, 1] 下发。 */
        if (cmd.mode == MotorCmd::Mode::CURRENT) {
            return dc_motor_set_duty(&dev_, cmd.current_a);
        }
        return BSP_ERR_UNSUPPORTED;
    }
    bsp_status_t Update(float dt_s) noexcept { return dc_motor_update(&dev_, dt_s); }

    MotorFeedback GetFeedback() const noexcept override {
        dc_motor_state_t st{};
        dc_motor_get_state(&dev_, &st);
        MotorFeedback fb;
        fb.abs_angle = CycleAngle(st.angle_rad);
        fb.total_angle_rad = st.angle_rad;
        fb.vel_rad_s = st.speed_rad_s;
        fb.valid = dev_.initialized;
        fb.online = dev_.initialized;
        return fb;
    }

    bool IsOnline() const noexcept override { return dev_.initialized; }
    dc_motor_t &Raw() noexcept { return dev_; }

private:
    dc_motor_t dev_{};
};

} // namespace jf
