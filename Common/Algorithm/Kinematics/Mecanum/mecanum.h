/**
 * @file mecanum.h
 * @brief 四轮麦克纳姆轮底盘正逆运动学与广义力分配（纯 C，零 HAL 依赖）。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮速与轮矩均定义在车轮输出轴（rad/s、N·m）；减速比与电机装配反转由电机驱动层处理。
 * 滚子布局为标准四麦轮（俯视顶面滚子呈 X 型、接地面滚子呈 O 型），四轮正转均驱动底盘向 +X 前进。
 */

#ifndef MECANUM_H
#define MECANUM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MECANUM_LF = 0,
    MECANUM_RF = 1,
    MECANUM_LB = 2,
    MECANUM_RB = 3
} mecanum_wheel_t;

typedef struct
{
    float wheel_radius_m;    /* 车轮半径 [m]，必须 > 0 */
    float half_wheelbase_m;  /* 前后半轴距 Lx [m]，必须 > 0 */
    float half_track_m;      /* 左右半轮距 Ly [m]，必须 > 0 */
    float center_offset_x_m; /* 旋转中心相对几何中心 X 偏移 [m]（默认 0） */
    float center_offset_y_m; /* 旋转中心相对几何中心 Y 偏移 [m]（默认 0） */
    float max_wheel_rad_s;   /* 单轮最大输出轴角速度 [rad/s]（<= 0 不限幅） */
} mecanum_cfg_t;

typedef struct
{
    mecanum_cfg_t cfg;
    bool valid;
    float j[4][3];      /* 速度雅可比 J：omega = J * [vx, vy, wz]^T */
    float j_pinv[3][4]; /* 最小二乘伪逆 J+：vel = J+ * omega，tau = (J+)^T * force */
} mecanum_t;

/* 校验几何参数并预计算雅可比与伪逆。 */
bool mecanum_init(mecanum_t *m, const mecanum_cfg_t *cfg);

/* 速度逆解：底盘速度 -> 四轮输出轴角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
bool mecanum_inverse(const mecanum_t *m, float vx_m_s, float vy_m_s, float wz_rad_s,
                     float wheel_rad_s[4], float *scale_out);

/* 速度正解：四轮实测输出轴角速度 [rad/s] -> 最小二乘底盘速度估计。 */
bool mecanum_forward(const mecanum_t *m, const float wheel_rad_s[4],
                     float *vx_m_s, float *vy_m_s, float *wz_rad_s);

/* 广义力分配：底盘期望 [Fx, Fy, Mz] -> 最小 L2 范数四轮输出轴力矩 [N·m]。 */
bool mecanum_force_to_torque(const mecanum_t *m, float fx_n, float fy_n, float mz_nm,
                             float wheel_torque_nm[4]);

/* 广义力合成：四轮输出轴力矩 [N·m] -> 底盘合成广义力 [Fx, Fy, Mz]。 */
bool mecanum_torque_to_force(const mecanum_t *m, const float wheel_torque_nm[4],
                             float *fx_n, float *fy_n, float *mz_nm);

#ifdef __cplusplus
}
#endif

#endif
