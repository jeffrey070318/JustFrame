/**
 * @file rls.h
 * @brief 带五重保护门的在线递推最小二乘辨识器（RLS，最多 6 维，零动态内存分配）。
 */

#ifndef JF_RLS_H
#define JF_RLS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RLS_MAX_DIM 6u

typedef struct
{
    uint8_t dim;                   /* 参数维度 [1 .. RLS_MAX_DIM] */
    float lambda;                  /* 遗忘因子 (0, 1]，典型 0.99 .. 0.9999 */
    float init_p_diag;             /* 初始协方差对角值（须 > 0） */
    float min_phi_norm2;           /* 激励门控：||phi||^2 低于该值冻结更新（0 关闭） */
    float max_abs_innov;           /* 新息门控：|y - phi^T*theta| 超限拒绝更新（0 关闭） */
    float max_p_trace;             /* 协方差迹上限保护（0 关闭） */
    bool use_bounds;               /* true 时检查参数边界 [theta_min, theta_max]，越界拒绝更新 */
    float theta_min[RLS_MAX_DIM];
    float theta_max[RLS_MAX_DIM];
} rls_cfg_t;

typedef struct
{
    rls_cfg_t cfg;
    float theta[RLS_MAX_DIM];
    float p[RLS_MAX_DIM][RLS_MAX_DIM];
    float last_innov;
    uint32_t accept_count;
    uint32_t reject_count;
    bool initialized;
} rls_t;

bool rls_init(rls_t *rls, const rls_cfg_t *cfg, const float *theta_init);
void rls_reset(rls_t *rls, const float *theta_init);

/* 输入回归向量 phi[dim] 与观测标量 y；通过门控并更新参数返回 true，拒绝冻结返回 false。 */
bool rls_update(rls_t *rls, const float *phi, float y);

float rls_predict(const rls_t *rls, const float *phi);


#ifdef __cplusplus
}
#endif

#endif
