/**
 * @file omni4.h
 * @brief 四轮全向轮底盘正逆运动学与广义力分配（支持 X 型 45°、X 型径向对心、十字型，纯 C，零 HAL 依赖）。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮速与轮矩均定义在车轮输出轴（rad/s、N·m）；减速比与电机装配反转由电机驱动层处理。
 * 所有布局下，各轮正转均沿绕 +Z 逆时针切向（纯逆时针旋转时四轮角速度同正）。
 */

#ifndef OMNI4_H
#define OMNI4_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    OMNI4_LAYOUT_X_45 = 0,  /* X 型四角固定 45° 安装 */
    OMNI4_LAYOUT_X_RADIAL,  /* X 型轮轴严格指向几何中心（矩形底盘与 45° 安装旋转臂不同） */
    OMNI4_LAYOUT_PLUS       /* 十字型（+ 型）安装 */
} omni4_layout_t;

/* X 型四全向轮序索引：LF(+Lx,+Ly)、RF(+Lx,-Ly)、LB(-Lx,+Ly)、RB(-Lx,-Ly)。 */
typedef enum
{
    OMNI4_LF = 0,
    OMNI4_RF = 1,
    OMNI4_LB = 2,
    OMNI4_RB = 3
} omni4_x_wheel_t;

/* 十字型四全向轮序索引：FRONT(+Lx,0)、LEFT(0,+Ly)、BACK(-Lx,0)、RIGHT(0,-Ly)。 */
typedef enum
{
    OMNI4_FRONT = 0,
    OMNI4_LEFT = 1,
    OMNI4_BACK = 2,
    OMNI4_RIGHT = 3
} omni4_plus_wheel_t;

typedef struct
{
    omni4_layout_t layout;
    float wheel_radius_m;    /* 车轮半径 [m]，必须 > 0 */
    float half_wheelbase_m;  /* 前后半轴距 Lx [m]，必须 > 0 */
    float half_track_m;      /* 左右半轮距 Ly [m]，必须 > 0 */
    float center_offset_x_m; /* 旋转中心相对几何中心 X 偏移 [m]（默认 0） */
    float center_offset_y_m; /* 旋转中心相对几何中心 Y 偏移 [m]（默认 0） */
    float max_wheel_rad_s;   /* 单轮最大输出轴角速度 [rad/s]（<= 0 不限幅） */
} omni4_cfg_t;

typedef struct
{
    omni4_cfg_t cfg;
    bool valid;
    float j[4][3];      /* 速度雅可比 J：omega = J * [vx, vy, wz]^T */
    float j_pinv[3][4]; /* 最小二乘伪逆 J+：vel = J+ * omega，tau = (J+)^T * force */
} omni4_t;

/* 校验几何参数并预计算雅可比与伪逆。 */
bool omni4_init(omni4_t *o, const omni4_cfg_t *cfg);

/* 速度逆解：底盘速度 -> 四轮输出轴角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
bool omni4_inverse(const omni4_t *o, float vx_m_s, float vy_m_s, float wz_rad_s,
                   float wheel_rad_s[4], float *scale_out);

/* 速度正解：四轮实测输出轴角速度 [rad/s] -> 最小二乘底盘速度估计。 */
bool omni4_forward(const omni4_t *o, const float wheel_rad_s[4],
                   float *vx_m_s, float *vy_m_s, float *wz_rad_s);

/* 广义力分配：底盘期望 [Fx, Fy, Mz] -> 最小 L2 范数四轮输出轴力矩 [N·m]。 */
bool omni4_force_to_torque(const omni4_t *o, float fx_n, float fy_n, float mz_nm,
                           float wheel_torque_nm[4]);

/* 广义力合成：四轮输出轴力矩 [N·m] -> 底盘合成广义力 [Fx, Fy, Mz]。 */
bool omni4_torque_to_force(const omni4_t *o, const float wheel_torque_nm[4],
                           float *fx_n, float *fy_n, float *mz_nm);

#ifdef __cplusplus
}
#endif

#endif
