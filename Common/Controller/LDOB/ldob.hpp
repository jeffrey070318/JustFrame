/**
 * @file ldob.hpp
 * @brief 一阶线性扰动观测器（LDOB）：基于名义惯量阻尼模型逆与低通 Q 滤波器在线估计外部扰动。
 */

#pragma once

namespace jf {

struct LdobConfig {
    float nominal_j{0.0f};   /* 名义惯量 J（kg·m^2，须 > 0） */
    float nominal_b{0.0f};   /* 名义粘性阻尼 B（N·m/(rad/s)） */
    float q_cutoff_hz{0.0f}; /* Q 滤波器截止频率（Hz，须 > 0） */
    float max_dist_nm{0.0f}; /* 扰动估计限幅（N·m，<= 0 表示不限幅） */
};

class Ldob {
public:
    Ldob() noexcept = default;
    explicit Ldob(const LdobConfig &cfg) noexcept { (void)Init(cfg); }

    bool Init(const LdobConfig &cfg) noexcept;
    void Reset(float init_vel = 0.0f) noexcept;

    /* 利用 Q(s)=wc/(s+wc) 实现无直接角速度微分的扰动估计：d_hat = Q(s)*u - Q(s)*(J*s + B)*w。 */
    float Update(float u_applied_nm, float vel_rad_s, float dt_s) noexcept;

    const LdobConfig &Config() const noexcept { return cfg_; }
    float Disturbance() const noexcept { return dist_est_nm_; }
    float FilteredInput() const noexcept { return q_u_; }
    float FilteredVel() const noexcept { return q_vel_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    LdobConfig cfg_{};
    float q_u_{0.0f};
    float q_vel_{0.0f};
    float dist_est_nm_{0.0f};
    bool has_prev_{false};
    bool initialized_{false};
};

} // namespace jf
