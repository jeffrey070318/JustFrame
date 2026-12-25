/**
 * @file ballistic_solver.hpp
 * @brief RoboMaster 空气阻力弹道迭代解算与陀螺目标装甲板选板器（SI 单位 [m]/[rad]/[s]）。
 */

#pragma once

#include <cstdint>

namespace jf {

struct BallisticConfig {
    float bullet_speed_m_s{25.0f}; /* 弹丸初速 [m/s] */
    float air_drag_k{0.038f};      /* 空气阻力系数 k [1/m]（17mm 弹丸约 0.038） */
    float gravity_m_s2{9.81f};     /* 重力加速度 [m/s^2]（<= 0 时默认 9.81） */
    float system_delay_s{0.0f};    /* 视觉链路与发弹机构总延迟 [s] */
    float z_bias_m{0.0f};          /* 枪口相对云台旋转中心 Z 偏置 [m] */
    uint8_t max_iter{15u};         /* 弹道迭代次数（0 时默认 15） */
};

/* 旋转目标（小陀螺）状态观测输入。 */
struct BallisticTarget {
    float xc_m{0.0f};
    float yc_m{0.0f};
    float zc_m{0.0f};
    float vx_m_s{0.0f};
    float vy_m_s{0.0f};
    float vz_m_s{0.0f};
    float yaw_rad{0.0f};      /* 0 号装甲板当前朝向角 [rad] */
    float v_yaw_rad_s{0.0f};  /* 旋转角速度 [rad/s] */
    float r1_m{0.0f};         /* 偶数号装甲板半径 [m] */
    float r2_m{0.0f};         /* 奇数号装甲板半径 [m]（对称车填 r1_m） */
    float dz_m{0.0f};         /* 奇偶装甲板高度差 [m] */
    uint8_t armor_count{4u};  /* 装甲板数量（2/3/4） */
};

struct BallisticSolution {
    float aim_x_m{0.0f};
    float aim_y_m{0.0f};
    float aim_z_m{0.0f};
    float yaw_rad{0.0f};       /* 云台目标 Yaw [rad] */
    float pitch_rad{0.0f};     /* 云台目标 Pitch [rad]（向上为正） */
    float flight_time_s{0.0f}; /* 弹丸飞行时间 [s] */
    uint8_t chosen_armor{0u};
    bool valid{false};
};

class BallisticSolver {
public:
    BallisticSolver() noexcept = default;
    explicit BallisticSolver(const BallisticConfig &cfg) noexcept : cfg_(cfg) {}

    void SetConfig(const BallisticConfig &cfg) noexcept { cfg_ = cfg; }
    const BallisticConfig &Config() const noexcept { return cfg_; }

    /* 静态目标水平距离 horiz_dist_m 与高度差 target_z_m 迭代求解带空气阻力仰角与飞行时间。 */
    static bool SolvePitch(const BallisticConfig &cfg, float horiz_dist_m, float target_z_m,
                           float &pitch_rad_out, float &flight_time_s_out) noexcept;

    /* 针对运动与旋转目标执行飞行时间外推和最优装甲板选板，输出云台目标角度。 */
    static bool SolveTarget(const BallisticConfig &cfg, const BallisticTarget &target,
                            float cur_yaw_rad, BallisticSolution &out) noexcept;

    bool SolvePitch(float horiz_dist_m, float target_z_m, float &pitch_rad_out,
                    float &flight_time_s_out) const noexcept {
        return SolvePitch(cfg_, horiz_dist_m, target_z_m, pitch_rad_out, flight_time_s_out);
    }

    bool SolveTarget(const BallisticTarget &target, float cur_yaw_rad,
                     BallisticSolution &out) const noexcept {
        return SolveTarget(cfg_, target, cur_yaw_rad, out);
    }

private:
    BallisticConfig cfg_{};
};

} // namespace jf
