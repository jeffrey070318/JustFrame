/**
 * @file mimo_leso.h
 * @brief 多输入多输出离散线性扩张状态观测器（MIMO-LESO，最多 8 状态 / 4 输入 / 4 观测）。
 *
 * 迭代方程：z_{k+1} = z_k + dt * (A * z_k + B * u_k + L * (y_k - C * z_k))。
 */

#ifndef MIMO_LESO_H
#define MIMO_LESO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MIMO_LESO_MAX_NZ 8u
#define MIMO_LESO_MAX_NU 4u
#define MIMO_LESO_MAX_NY 4u

typedef struct
{
    uint8_t nz;
    uint8_t nu;
    uint8_t ny;
    float a[MIMO_LESO_MAX_NZ][MIMO_LESO_MAX_NZ];
    float b[MIMO_LESO_MAX_NZ][MIMO_LESO_MAX_NU];
    float c[MIMO_LESO_MAX_NY][MIMO_LESO_MAX_NZ];
    float l[MIMO_LESO_MAX_NZ][MIMO_LESO_MAX_NY];
    float z[MIMO_LESO_MAX_NZ];
    bool initialized;
} mimo_leso_t;

bool mimo_leso_init(mimo_leso_t *obs, uint8_t nz, uint8_t nu, uint8_t ny,
                    const float *a_rm, const float *b_rm, const float *c_rm, const float *l_rm);
void mimo_leso_reset(mimo_leso_t *obs, const float *z_init);
bool mimo_leso_step(mimo_leso_t *obs, const float *u, const float *y, float dt_s);


#ifdef __cplusplus
}
#endif

#endif
