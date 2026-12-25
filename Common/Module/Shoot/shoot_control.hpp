/**
 * @file shoot_control.hpp
 * @brief 硬件无关发射机构控制与本地热量预测状态机（摩擦轮起转/掉速检弹/弹速微调 + 堵转退弹 + 热量降频/门控 + 点射计数）。
 */

#pragma once

#include <cstdint>

namespace jf {

enum class ShootState : uint8_t {
    Idle = 0u,
    Spinup,
    Ready,
    Firing,
    Unjam,
    Fault
};

struct ShootCtrlConfig {
    float fric_target_rad_s{0.0f};      /* 摩擦轮基准目标转速 [rad/s]（须 > 0） */
    float fric_ready_tol_rad_s{0.0f};   /* 摩擦轮就绪容差 [rad/s] */
    float fric_ramp_rad_s2{0.0f};       /* 摩擦轮斜坡加速度 [rad/s^2] */
    float feed_vel_rad_s{0.0f};         /* 拨弹盘正转供弹基准转速 [rad/s] */
    float unjam_vel_rad_s{0.0f};        /* 退弹反转转速 [rad/s]（取负值） */
    float jam_current_th{0.0f};         /* 堵转判定电流阈值 */
    float jam_vel_th_rad_s{0.0f};       /* 堵转判定低速阈值 [rad/s] */
    uint32_t jam_detect_ms{150u};       /* 堵转持续确认时长 [ms] */
    uint32_t unjam_duration_ms{120u};   /* 退弹持续时长 [ms] */
    uint8_t max_unjam_retries{3u};      /* 连续退弹最大次数，超限进入 Fault */
    float heat_per_bullet{10.0f};       /* 单发热量（17mm=10, 42mm=100） */
    float heat_margin{0.0f};            /* 预留安全热量裕量 */

    /* 可选实战增强参数（全 0 关闭） */
    float fric_drop_detect_rad_s{0.0f};   /* 摩擦轮掉速检弹阈值 [rad/s] */
    uint32_t fric_drop_cooldown_ms{40u};  /* 摩擦轮掉速检弹消抖冷却 [ms] */
    float bullet_speed_target_m_s{0.0f};  /* 裁判弹速闭环目标 [m/s] */
    float bullet_speed_kp{0.0f};          /* 弹速闭环微调比例 [(rad/s)/(m/s)] */
    float fric_trim_max_rad_s{0.0f};      /* 摩擦轮弹速微调最大幅值 [rad/s] */
    float heat_throttle_start{0.0f};      /* 剩余可用热量低于该值时线性降供弹转速 */
    float heat_throttle_min_ratio{0.25f}; /* 低余热降频最低供弹转速比例 (0, 1] */
};

struct ShootCtrlInput {
    bool fric_enable{false};
    bool fire_req{false};
    float fric_meas_rad_s{0.0f};
    float feeder_vel_rad_s{0.0f};
    float feeder_current{0.0f};
    bool referee_heat_valid{false};
    float referee_heat{0.0f};
    float heat_limit{0.0f};
    float cooling_rate_per_s{0.0f};
    bool bullet_fired_event{false}; /* 外部测速/拨弹一格计数触发单发热量累加 */
    bool bullet_speed_valid{false}; /* 裁判 0x0207 新发弹速度脉冲有效标志 */
    float bullet_speed_m_s{0.0f};   /* 实测弹丸初速度 [m/s] */
};

struct ShootCtrlOutput {
    ShootState state{ShootState::Idle};
    float fric_ref_rad_s{0.0f};
    float feeder_ref_rad_s{0.0f};
    float local_heat{0.0f};
    float fric_trim_rad_s{0.0f};     /* 弹速闭环当前微调量 [rad/s] */
    bool heat_allow_fire{false};
    bool shot_detected{false};       /* 本拍检测到出弹（外部事件或摩擦轮掉速） */
    uint8_t unjam_count{0u};
    uint16_t burst_remaining{0u};    /* 剩余点射发数 */
    uint32_t total_fired_count{0u};  /* 累计检测发弹数 */
};

class ShootController {
public:
    ShootController() noexcept = default;

    bool Init(const ShootCtrlConfig &cfg) noexcept;
    void ClearFault() noexcept;

    /* 追加点射发数（如单发传 1、三连发传 3），每次检测到出弹自动递减。 */
    void RequestBurst(uint16_t count) noexcept;
    void CancelBurst() noexcept;

    bool Step(const ShootCtrlInput &in, float dt_s, ShootCtrlOutput &out) noexcept;

    ShootState State() const noexcept { return state_; }
    float LocalHeat() const noexcept { return local_heat_; }
    uint32_t TotalFiredCount() const noexcept { return total_fired_count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    ShootCtrlConfig cfg_{};
    ShootState state_{ShootState::Idle};
    float fric_ref_rad_s_{0.0f};
    float fric_trim_rad_s_{0.0f};
    float local_heat_{0.0f};
    uint32_t jam_timer_ms_{0u};
    uint32_t unjam_timer_ms_{0u};
    uint32_t fric_drop_cool_ms_{0u};
    uint8_t unjam_retries_{0u};
    uint16_t burst_remaining_{0u};
    uint32_t total_fired_count_{0u};
    bool initialized_{false};
};

} // namespace jf
