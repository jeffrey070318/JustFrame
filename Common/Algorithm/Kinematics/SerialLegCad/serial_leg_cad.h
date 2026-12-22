/**
 * @file serial_leg_cad.h
 * @brief 串联/闭链轮腿正运动学、隐函数解析雅可比与 VMC 力矩映射（纯 C 零外部依赖）。
 *
 * 几何约定：髋关节位于原点 (0,0)，大腿长 l1（关节角 q1），小腿长 l2（关节角 q2 相对大腿），
 * 足端位置 C(x, y)，虚拟腿极坐标 l0 = |OC|，phi0 = atan2(y, x)。
 */

#ifndef SERIAL_LEG_CAD_H
#define SERIAL_LEG_CAD_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float l1_m;      /* 大腿长度 [m]，须 > 0 */
    float l2_m;      /* 小腿长度 [m]，须 > 0 */
    float det_min;   /* 奇异判定行列式下限（0 时默认 1e-5） */
} serial_leg_cfg_t;

typedef struct
{
    serial_leg_cfg_t cfg;
    bool valid;
} serial_leg_t;

typedef struct
{
    float x_m;
    float y_m;
    float l0_m;
    float phi0_rad;
    /* 雅可比转置 J^T：[tau1, tau2]^T = J^T * [F0, Tp]^T，[dL0, dphi0]^T = J * [dq1, dq2]^T。 */
    float jt[2][2];
    float det;
    bool singular;
} serial_leg_state_t;

bool serial_leg_init(serial_leg_t *leg, const serial_leg_cfg_t *cfg);

/* 正解与解析雅可比：q1 为髋绝对角 [rad]，q2 为膝相对角 [rad]。 */
bool serial_leg_forward(const serial_leg_t *leg, float q1_rad, float q2_rad,
                        serial_leg_state_t *out);

/* 逆解：由虚拟腿极坐标 (l0, phi0) 求 (q1, q2)；elbow_up 控制膝关节装配分支。 */
bool serial_leg_inverse(const serial_leg_t *leg, float l0_m, float phi0_rad, bool elbow_up,
                        float *q1_rad_out, float *q2_rad_out);

bool serial_leg_force_to_torque(const serial_leg_state_t *st, float f0_n, float tp_nm,
                                float *tau1_nm_out, float *tau2_nm_out);

bool serial_leg_torque_to_force(const serial_leg_state_t *st, float tau1_nm, float tau2_nm,
                                float *f0_n_out, float *tp_nm_out);

/* 圆-圆交点通用几何辅助：求两圆 (x1,y1,r1) 与 (x2,y2,r2) 交点（left_branch=true 取向量 P1->P2 左侧交点）。 */
bool serial_leg_circle_intersect(float x1, float y1, float r1,
                                 float x2, float y2, float r2,
                                 bool left_branch, float *xo, float *yo);


#ifdef __cplusplus
}
#endif

#endif
