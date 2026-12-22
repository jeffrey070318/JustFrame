/**
 * @file kalman.h
 * @brief 静态分配通用离散线性卡尔曼滤波器（支持 1~6 维状态与量测，零 malloc、零 CMSIS-DSP 依赖）。
 *
 * 状态方程：x(k|k-1) = F * x(k-1) + B * u(k-1)
 * 量测方程：z(k)     = H * x(k)
 */

#ifndef KALMAN_H
#define KALMAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KALMAN_MAX_DIM 6u

typedef struct
{
    uint8_t nx;
    uint8_t nz;
    uint8_t nu;
    float x[KALMAN_MAX_DIM];
    float p[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    float f[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    float b[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    float h[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    float q[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    float r[KALMAN_MAX_DIM][KALMAN_MAX_DIM];
    bool initialized;
} kalman_t;

/* 初始化维度（1 <= nx <= 6，1 <= nz <= 6，0 <= nu <= 6），默认将 F/H/P 初始化为单位阵。 */
bool kalman_init(kalman_t *kf, uint8_t nx, uint8_t nz, uint8_t nu);

/* 预测步：u 可在 nu == 0 时传 NULL。 */
bool kalman_predict(kalman_t *kf, const float *u);

/* 量测更新步：奇异创新协方差或非有限值时返回 false 且不污染原状态。 */
bool kalman_correct(kalman_t *kf, const float *z);


#ifdef __cplusplus
}
#endif

#endif
