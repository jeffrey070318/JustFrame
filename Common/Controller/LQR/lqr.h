/**
 * @file lqr.h
 * @brief 通用多输入状态反馈 LQR 与 1D/2D 非均匀网格增益调度查表（最多 10 状态 x 4 输入，零堆分配）。
 */

#ifndef JF_LQR_H
#define JF_LQR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LQR_MAX_STATES 10u
#define LQR_MAX_INPUTS 4u

typedef struct
{
    uint8_t nx;
    uint8_t nu;
    float k[LQR_MAX_INPUTS][LQR_MAX_STATES]; /* 反馈矩阵 K：u = u_ff - K * (x - x_ref) */
    float u_min[LQR_MAX_INPUTS];
    float u_max[LQR_MAX_INPUTS];
    bool use_limits;
} lqr_t;

bool lqr_init(lqr_t *lqr, uint8_t nx, uint8_t nu, const float *k_row_major);
void lqr_set_limits(lqr_t *lqr, const float *u_min, const float *u_max);

/* 计算状态反馈输出 u_out[nu]，可选输出饱和位掩码 sat_mask_out。 */
bool lqr_compute(const lqr_t *lqr, const float *x, const float *x_ref,
                 const float *u_ff, float *u_out, uint32_t *sat_mask_out);

/* 1D 线性分段插值增益表：points[n] 须严格递增，gains[n * stride] 为每个工作点的增益向量。 */
bool lqr_interp_1d(const float *points, uint8_t count, const float *gains,
                   uint8_t stride, float query, float *out_gain);

/* 1D 多项式拟合增益求值：g[i] = c[0] + c[1]*p + c[2]*p^2 + ... + c[deg]*p^deg。 */
bool lqr_eval_poly(const float *coeffs, uint8_t degree, uint8_t stride,
                   float query, float *out_gain);

/* 2D 非均匀网格双线性插值增益表：grid_x[nx_grid]、grid_y[ny_grid] 严格递增，
 * table 布局按 [iy * nx_grid + ix] * stride 存储。 */
bool lqr_interp_2d(const float *grid_x, uint8_t nx_grid,
                   const float *grid_y, uint8_t ny_grid,
                   const float *table, uint8_t stride,
                   float qx, float qy, float *out_gain);


#ifdef __cplusplus
}
#endif

#endif
