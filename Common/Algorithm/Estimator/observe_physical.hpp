/**
 * @file observe_physical.hpp
 * @brief 机器人物理观测工具：IMU 偏心杆臂补偿、欧拉角导数、防打滑速度-加速度融合 KF 与迟滞触地检测。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf
{

/* 消除 IMU 偏心安装的切向与向心加速度：a_ref = a_imu - alpha x r - omega x (omega x r)。 */
void ObserveLeverAccel(const float a_imu[3], const float omega[3], const float alpha[3],
                       const float lever_r_m[3], float a_ref_out[3]) noexcept;

std::array<float, 3> ObserveLeverAccel(const std::array<float, 3>& a_imu,
                                       const std::array<float, 3>& omega,
                                       const std::array<float, 3>& alpha,
                                       const std::array<float, 3>& lever_r_m) noexcept;

/* 机体系角速度 {p,q,r} 转 ZYX 欧拉角导数 {droll, dpitch, dyaw} [rad/s]；接近奇异俯仰时返回 false。 */
bool ObserveEulerRates(float roll_rad, float pitch_rad, const float omega_body[3],
                       float euler_rates_out[3]) noexcept;

bool ObserveEulerRates(float roll_rad, float pitch_rad, const std::array<float, 3>& omega_body,
                       std::array<float, 3>& euler_rates_out) noexcept;

/* 防打滑速度-加速度零偏融合卡尔曼观测器配置（状态 x = [v, b_a]^T）。 */
struct ObserveVelConfig
{
    float q_vel = 0.01f;         /* 速度过程噪声方差 */
    float q_bias = 0.001f;       /* 加速度零偏过程噪声方差 */
    float r_wheel = 0.05f;       /* 单轮速度量测方差（须 > 0） */
    float slip_sigma_th = 3.5f;  /* 马氏残差打滑门限（典型 3.0 .. 4.0，<= 0 关闭） */
};

class ObserveVel
{
public:
    bool Init(const ObserveVelConfig& cfg) noexcept;
    void Reset(float init_vel_m_s = 0.0f) noexcept;

    /* 融合纵向机体加速度 accel_x 与左右轮线速度，自动剔除打滑车轮并估计加速度零偏。 */
    float Update(float accel_x_m_s2, float wheel_v_l_m_s, float wheel_v_r_m_s,
                 float dt_s) noexcept;

    const ObserveVelConfig& Config() const noexcept { return cfg_; }
    float Velocity() const noexcept { return vel_m_s_; }
    float AccelBias() const noexcept { return accel_bias_m_s2_; }
    /* bit0=左轮打滑, bit1=右轮打滑 */
    uint8_t SlipMask() const noexcept { return slip_mask_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    bool ScalarUpdate(float z_vel) noexcept;

    ObserveVelConfig cfg_{};
    float vel_m_s_ = 0.0f;
    float accel_bias_m_s2_ = 0.0f;
    std::array<std::array<float, 2>, 2> p_{};
    uint8_t slip_mask_ = 0u;
    bool initialized_ = false;
};

/* 双阈值+持续时间迟滞足端触地检测配置。 */
struct ObserveContactConfig
{
    float contact_on_n = 20.0f;  /* 判定接地力下限 [N] */
    float contact_off_n = 10.0f; /* 判定离地力上限 [N]（须 <= contact_on_n） */
    uint32_t on_hold_ms = 10u;   /* 连续高于 on 阈值多少 ms 确认接地 */
    uint32_t off_hold_ms = 10u;  /* 连续低于 off 阈值多少 ms 确认离地 */
};

class ObserveContact
{
public:
    bool Init(const ObserveContactConfig& cfg, bool init_contact = false) noexcept;
    bool Update(float fn_n, uint32_t dt_ms) noexcept;

    const ObserveContactConfig& Config() const noexcept { return cfg_; }
    bool InContact() const noexcept { return in_contact_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    ObserveContactConfig cfg_{};
    bool in_contact_ = false;
    uint32_t on_ms_ = 0u;
    uint32_t off_ms_ = 0u;
    bool initialized_ = false;
};

} /* namespace jf */
