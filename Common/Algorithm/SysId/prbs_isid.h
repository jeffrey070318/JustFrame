/**
 * @file prbs_isid.h
 * @brief 7 级 m 序列 PRBS 激励器与单轴积分型系统辨识器（辨识惯量 J、粘性阻尼 B、库仑摩擦与稳态偏置）。
 *
 * 模型：tau(t) = J * d(omega)/dt + B * omega + tau_c * tanh(omega / v_s) + tau_0，
 * 对任意区间积分可完全消除角速度数值微分噪声：
 * int(tau) = J*(omega_k - omega_{k-1}) + B*int(omega) + tau_c*int(tanh) + tau_0*dt。
 */

#ifndef PRBS_ISID_H
#define PRBS_ISID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t lfsr;        /* 7 位 LFSR（多项式 x^7 + x^6 + 1） */
    uint16_t hold_ticks; /* 每个 PRBS 码片保持拍数 */
    uint16_t tick_cnt;
    float amplitude;
    float current_out;
} prbs_gen_t;

typedef struct
{
    float j_kg_m2;
    float b_nm_s_rad;
    float tau_c_nm;
    float tau_0_nm;
    float vaf_percent;   /* 拟合方差解释率 VAF [%]，越接近 100% 越可信 */
    uint32_t sample_count;
    bool valid;
} isid_result_t;

typedef struct
{
    float coulomb_vel_eps; /* tanh 平滑速度刻度 [rad/s]（0 时默认 0.1） */
    double ata[4][4];      /* 正规方程累加矩阵 A^T * A */
    double atb[4];         /* 正规方程右端项 A^T * b */
    double sum_y;
    double sum_y2;
    float prev_omega;
    float prev_tau;
    float prev_sign;
    bool has_prev;
    uint32_t count;
} isid_estimator_t;

bool prbs_gen_init(prbs_gen_t *gen, float amplitude, uint16_t hold_ticks, uint8_t seed);
float prbs_gen_step(prbs_gen_t *gen);

void isid_init(isid_estimator_t *est, float coulomb_vel_eps);
bool isid_add_sample(isid_estimator_t *est, float tau_nm, float omega_rad_s, float dt_s);
bool isid_solve(const isid_estimator_t *est, isid_result_t *out);


#ifdef __cplusplus
}
#endif

#endif
