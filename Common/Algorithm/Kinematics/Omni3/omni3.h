/**
 * @file omni3.h
 * @brief 三轮 120° 等距全向轮底盘正逆运动学与广义力分配（纯 C，零 HAL 依赖）。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮速与轮矩均定义在车轮输出轴（rad/s、N·m）；减速比与电机装配反转由电机驱动层处理。
 * 三轮按 0 / 1 / 2 逆时针间隔 120° 布置于半径 R 圆周，0 号轮方位角为 wheel0_azimuth_rad，三轮正转均沿逆时针切向。
 */

#ifndef OMNI3_H
#define OMNI3_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float wheel_radius_m;     /* 车轮半径 [m]，必须 > 0 */
    float chassis_radius_m;   /* 轮心到中心半径 R [m]，必须 > 0 */
    float wheel0_azimuth_rad; /* 0 号轮相对 +X 逆时针方位角 [rad]（0 表示 0 号轮在正前 +X） */
    float center_offset_x_m;  /* 旋转中心相对几何中心 X 偏移 [m]（默认 0） */
    float center_offset_y_m;  /* 旋转中心相对几何中心 Y 偏移 [m]（默认 0） */
    float max_wheel_rad_s;    /* 单轮最大输出轴角速度 [rad/s]（<= 0 不限幅） */
} omni3_cfg_t;

typedef struct
{
    omni3_cfg_t cfg;
    bool valid;
    float j[3][3];     /* 速度雅可比 J：omega = J * [vx, vy, wz]^T */
    float j_inv[3][3]; /* 精确逆矩阵 J^-1：vel = J^-1 * omega，tau = (J^-1)^T * force */
} omni3_t;

/* 校验几何参数并预计算 3x3 雅可比及其精确逆矩阵。 */
bool omni3_init(omni3_t *o, const omni3_cfg_t *cfg);

/* 速度逆解：底盘速度 -> 三轮输出轴角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
bool omni3_inverse(const omni3_t *o, float vx_m_s, float vy_m_s, float wz_rad_s,
                   float wheel_rad_s[3], float *scale_out);

/* 速度正解：三轮实测输出轴角速度 [rad/s] -> 底盘速度。 */
bool omni3_forward(const omni3_t *o, const float wheel_rad_s[3],
                   float *vx_m_s, float *vy_m_s, float *wz_rad_s);

/* 广义力分配：底盘期望 [Fx, Fy, Mz] -> 三轮输出轴力矩 [N·m]。 */
bool omni3_force_to_torque(const omni3_t *o, float fx_n, float fy_n, float mz_nm,
                           float wheel_torque_nm[3]);

/* 广义力合成：三轮输出轴力矩 [N·m] -> 底盘合成广义力 [Fx, Fy, Mz]。 */
bool omni3_torque_to_force(const omni3_t *o, const float wheel_torque_nm[3],
                           float *fx_n, float *fy_n, float *mz_nm);

#ifdef __cplusplus
}
#endif

#endif
