/**
 * @file serial_leg_cad.hpp
 * @brief 串联/闭链轮腿正运动学、解析雅可比与 VMC 力矩映射。
 *
 * 几何约定：髋关节位于原点 (0, 0)，大腿长 l1（髋绝对角 q1），小腿长 l2（膝相对角 q2），
 * 足端位置 C(x, y)，虚拟腿极坐标 l0 = |OC|，phi0 = atan2(y, x)，角度以 +X 轴逆时针为正。
 */

#pragma once

#include <array>

namespace jf {

class SerialLeg {
public:
    struct Config {
        float l1_m{0.0f};    /* 大腿长度 [m]，须 > 0 */
        float l2_m{0.0f};    /* 小腿长度 [m]，须 > 0 */
        float det_min{0.0f}; /* 奇异判定行列式下限（<= 0 时默认 1e-5） */
    };

    struct State {
        float x_m{0.0f};
        float y_m{0.0f};
        float l0_m{0.0f};
        float phi0_rad{0.0f};
        /* 雅可比转置 J^T：[tau1, tau2]^T = J^T * [F0, Tp]^T，[dL0, dphi0]^T = J * [dq1, dq2]^T。 */
        std::array<std::array<float, 2>, 2> jt{};
        float det{0.0f};
        bool singular{true};
    };

    SerialLeg() noexcept = default;

    bool Init(const Config &cfg) noexcept;

    /* 正解与解析雅可比：q1 为髋绝对角 [rad]，q2 为膝相对角 [rad]。 */
    bool Forward(float q1_rad, float q2_rad, State &out) const noexcept;

    /* 逆解：由虚拟腿极坐标 (l0, phi0) 求 (q1, q2)；elbow_up 控制膝关节装配分支。 */
    bool Inverse(float l0_m, float phi0_rad, bool elbow_up, float &q1_rad_out,
                 float &q2_rad_out) const noexcept;

    /* VMC 正映射：由虚拟腿广义力 (F0 [N], Tp [N·m]) 计算关节扭矩 (tau1, tau2) [N·m]。 */
    static bool ForceToTorque(const State &st, float f0_n, float tp_nm, float &tau1_nm_out,
                              float &tau2_nm_out) noexcept;

    /* VMC 逆映射：由关节扭矩 (tau1, tau2) [N·m] 反算虚拟腿广义力 (F0 [N], Tp [N·m])。 */
    static bool TorqueToForce(const State &st, float tau1_nm, float tau2_nm, float &f0_n_out,
                              float &tp_nm_out) noexcept;

    /* 圆-圆交点通用几何辅助：求两圆 (x1, y1, r1) 与 (x2, y2, r2) 交点（left_branch=true 取 P1->P2 左侧交点）。 */
    static bool CircleIntersect(float x1, float y1, float r1, float x2, float y2, float r2,
                                bool left_branch, float &xo, float &yo) noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }

private:
    Config cfg_{};
    bool valid_{false};
};

} // namespace jf
