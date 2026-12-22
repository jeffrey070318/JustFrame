/**
 * @file observe_physical.h
 * @brief 机器人物理观测工具：IMU 偏心杆臂补偿、欧拉角导数、防打滑速度-加速度融合 KF 与迟滞触地检测。
 */

#ifndef OBSERVE_PHYSICAL_H
#define OBSERVE_PHYSICAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 消除 IMU 偏心安装的切向与向心加速度：a_ref = a_imu - alpha x r - omega x (omega x r)。 */
void observe_lever_accel(const float a_imu[3], const float omega[3], const float alpha[3],
                         const float lever_r_m[3], float a_ref_out[3]);

/* 机体系角速度 {p,q,r} 转 ZYX 欧拉角导数 {droll, dpitch, dyaw} [rad/s]。 */
bool observe_euler_rates(float roll_rad, float pitch_rad, const float omega_body[3],
                         float euler_rates_out[3]);

/* 防打滑速度-加速度零偏融合卡尔曼观测器（状态 x = [v, b_a]^T）。 */
typedef struct
{
    float q_vel;           /* 速度过程噪声方差 */
    float q_bias;          /* 加速度零偏过程噪声方差 */
    float r_wheel;         /* 单轮速度量测方差 */
    float slip_sigma_th;   /* 马氏残差打滑门限（典型 3.0 .. 4.0，<= 0 关闭） */
} observe_vel_cfg_t;

typedef struct
{
    observe_vel_cfg_t cfg;
    float vel_m_s;
    float accel_bias_m_s2;
    float p[2][2];
    uint8_t slip_mask;     /* bit0=左轮打滑, bit1=右轮打滑 */
    bool initialized;
} observe_vel_t;

bool observe_vel_init(observe_vel_t *ov, const observe_vel_cfg_t *cfg);
void observe_vel_reset(observe_vel_t *ov, float init_vel_m_s);

/* 融合纵向机体加速度 accel_x 与左右轮线速度，自动剔除打滑车轮并估计加速度零偏。 */
float observe_vel_update(observe_vel_t *ov, float accel_x_m_s2,
                         float wheel_v_l_m_s, float wheel_v_r_m_s, float dt_s);

/* 双阈值+持续时间迟滞足端触地检测状态机。 */
typedef struct
{
    float contact_on_n;    /* 判定接地力下限 [N] */
    float contact_off_n;   /* 判定离地力上限 [N]（须 <= contact_on_n） */
    uint32_t on_hold_ms;   /* 连续高于 on 阈值多少 ms 确认接地 */
    uint32_t off_hold_ms;  /* 连续低于 off 阈值多少 ms 确认离地 */
} observe_contact_cfg_t;

typedef struct
{
    observe_contact_cfg_t cfg;
    bool in_contact;
    uint32_t on_ms;
    uint32_t off_ms;
    bool initialized;
} observe_contact_t;

bool observe_contact_init(observe_contact_t *oc, const observe_contact_cfg_t *cfg, bool init_contact);
bool observe_contact_update(observe_contact_t *oc, float fn_n, uint32_t dt_ms);


#ifdef __cplusplus
}
#endif

#endif
