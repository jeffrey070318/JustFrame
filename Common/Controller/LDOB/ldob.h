/**
 * @file ldob.h
 * @brief 一阶/二阶线性扰动观测器（LDOB）：基于名义惯量/阻尼模型逆与低通 Q 滤波器在线估计外部扰动。
 */

#ifndef JF_LDOB_H
#define JF_LDOB_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float nominal_j;     /* 名义惯量 J [kg·m^2]，须 > 0 */
    float nominal_b;     /* 名义粘性阻尼 B [N·m/(rad/s)] */
    float q_cutoff_hz;   /* Q 滤波器截止频率 [Hz]，须 > 0 */
    float max_dist_nm;   /* 扰动估计限幅 [N·m]（<= 0 不限幅） */
} ldob_cfg_t;

typedef struct
{
    ldob_cfg_t cfg;
    float q_u;           /* Q(s) * u_applied */
    float q_model;       /* Q(s) * (B*w) + J * d(Q(s)*w)/dt 的等效低通状态 */
    float q_vel;
    float dist_est_nm;
    bool has_prev;
    bool initialized;
} ldob_t;

bool ldob_init(ldob_t *dob, const ldob_cfg_t *cfg);
void ldob_reset(ldob_t *dob, float init_vel);

/* 利用 Q(s)=wc/(s+wc) 实现无直接角速度微分的扰动估计：d_hat = Q(s)*(J*s + B)*w - Q(s)*u。 */
float ldob_update(ldob_t *dob, float u_applied_nm, float vel_rad_s, float dt_s);


#ifdef __cplusplus
}
#endif

#endif
