/**
 * @file five_bar.h
 * @brief 平面五连杆（共轴对称等效串腿与非共轴双髋距五连杆）正逆运动学、雅可比与 VMC 映射（纯 C，零 HAL 依赖）。
 *
 * 几何与坐标系约定（腿平面，SI 单位 [m]、[rad]、[N]、[N·m]）：
 * - 原点 O 为两髋关节 A、E 连线中点；A 位于 (-l5/2, 0)，E 位于 (+l5/2, 0)，共轴构型 l5 = 0。
 * - 主动大腿 AB 长度 l1（关节角 phi1），从动小腿 BC 长度 l2（连杆角 phi2）；
 *   主动大腿 ED 长度 l4（关节角 phi4），从动小腿 DC 长度 l3（连杆角 phi3），足端交点为 C(xc, yc)。
 * - 角度均以 +X 轴逆时针为正；固定装配分支满足 phi1 > phi0 > phi4（膝关节向外张开）。
 * - 虚拟腿极坐标：l0 = |OC|，phi0 = atan2(yc, xc)；雅可比按转置 J^T 存储：
 *   [t1, t4]^T = J^T * [F0, Tp]^T，[dL0, dphi0]^T = J * [dphi1, dphi4]^T。
 */

#ifndef FIVE_BAR_H
#define FIVE_BAR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    FIVE_BAR_OK = 0u,
    FIVE_BAR_ERR_NONFINITE = 1u,    /* 输入或解算结果含非有限值，或实例未初始化 */
    FIVE_BAR_ERR_UNREACHABLE = 2u,  /* B-D 间距越界或重合，小腿圆交点退化 */
    FIVE_BAR_ERR_OUT_OF_RANGE = 3u, /* 落入机械死点安全裕量之外 */
    FIVE_BAR_ERR_SINGULAR = 4u      /* 雅可比行列式过小或条件数超限 */
} five_bar_status_t;

typedef struct
{
    float l1_m;                /* 主动大腿 AB 长度 [m]，必须 > 0 */
    float l2_m;                /* 从动小腿 BC 长度 [m]，必须 > 0 */
    float l3_m;                /* 从动小腿 DC 长度 [m]，必须 > 0 */
    float l4_m;                /* 主动大腿 ED 长度 [m]，必须 > 0 */
    float l5_m;                /* 髋关节间距 AE [m]（>= 0；0 表示共轴） */
    float l0_min_m;            /* 运行允许最小虚拟腿长 [m]（0 表示不限下界） */
    float l0_max_m;            /* 运行允许最大虚拟腿长 [m]（0 表示不限上界） */
    float dead_point_margin_m; /* 几何死点安全裕量 [m]（0 时默认 0.003 m） */
    float det_min;             /* 雅可比行列式最小阈值（0 时默认 1e-5） */
    float cond_max;            /* 雅可比条件数代理 ||J^T||_F^2 / |det| 上限（0 时默认 100，非零须 >= 2） */
} five_bar_cfg_t;

typedef struct
{
    five_bar_cfg_t cfg;
    float dead_point_margin_m;
    float det_min;
    float cond_max;
    bool coaxial_symmetric;    /* l5=0、l1==l4、l2==l3 且 l2>l1 时启用无 0/0 闭式解 */
    bool valid;
} five_bar_t;

typedef struct
{
    float xc_m;
    float yc_m;
    float l0_m;
    float phi0_rad;
    float phi2_rad;
    float phi3_rad;
    /* 存储雅可比转置 J^T：jt[0]={dL0/dphi1, dphi0/dphi1}，jt[1]={dL0/dphi4, dphi0/dphi4}。 */
    float jt[2][2];
    float det;
    five_bar_status_t status;
} five_bar_state_t;

/* 校验连杆几何与奇异门限并初始化五连杆实例。 */
bool five_bar_init(five_bar_t *fb, const five_bar_cfg_t *cfg);

/* 正运动学 + 雅可比 + 几何有效性校验：由关节角 (phi1, phi4) [rad] 一次求出足端极坐标、J^T 与状态。 */
five_bar_status_t five_bar_forward(const five_bar_t *fb, float phi1_rad, float phi4_rad,
                                   five_bar_state_t *state_out);

/* 逆运动学：由连续虚拟腿极坐标 (l0, phi0) 求解同圈主动关节角 (phi1, phi4)，保留圈数；
 * enforce_limits 为 true 时校验 [l0_min_m, l0_max_m] 运行范围，false 时仅校验几何可达性；
 * 失败返回 false 且不改写输出指针。 */
bool five_bar_inverse(const five_bar_t *fb, float l0_m, float phi0_rad, bool enforce_limits,
                      float *phi1_rad_out, float *phi4_rad_out);

/* 速度正解：由主动关节角速度 [rad/s] 经雅可比计算虚拟腿伸缩速度 dL0 [m/s] 与摆动角速度 dphi0 [rad/s]。 */
bool five_bar_velocity_forward(const five_bar_state_t *state, float dphi1_rad_s, float dphi4_rad_s,
                               float *dl0_m_s_out, float *dphi0_rad_s_out);

/* VMC 正映射：由虚拟腿轴向力 F0 [N] 与虚拟髋力矩 Tp [N·m] 计算关节输出扭矩 (t1, t4) [N·m]。 */
bool five_bar_force_to_torque(const five_bar_state_t *state, float f0_n, float tp_nm,
                              float *t1_nm_out, float *t4_nm_out);

/* VMC 逆映射：由关节实测扭矩 (t1, t4) [N·m] 经 (J^T)^-1 反算实际广义力 (F0, Tp)；奇异或无效返回 false。 */
bool five_bar_torque_to_force(const five_bar_t *fb, const five_bar_state_t *state,
                              float t1_nm, float t4_nm, float *f0_n_out, float *tp_nm_out);

/* 关节力矩同比饱和缩放：任一关节超出 max_abs_torque_nm 时等比压缩，保持足端力方向不变。 */
void five_bar_scale_torques(float *t1_nm, float *t4_nm, float max_abs_torque_nm);

/* 计算足端大地法向支持力 Fn [N]：Fn = (F0 + f_passive)*cos(theta) + Tp*sin(theta)/l0 + m_w*(g + az_w)。 */
float five_bar_ground_normal_force(const five_bar_state_t *state,
                                   float f0_n, float f_passive_n, float tp_nm,
                                   float leg_tilt_rad, float wheel_mass_kg,
                                   float wheel_az_m_s2, float gravity_m_s2);

#ifdef __cplusplus
}
#endif

#endif
