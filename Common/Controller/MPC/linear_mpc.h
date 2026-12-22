/**
 * @file linear_mpc.h
 * @brief 无堆实时线性 MPC（FISTA 加速投影梯度 QP 求解器，支持热启动、动态限幅与分片迭代）。
 *
 * 离散模型：x_{k+1} = A * x_k + B * u_k，最小化：
 *   sum_{k=0}^{N-1} [ (x_{k+1}-x_ref)^T Q (x_{k+1}-x_ref) + u_k^T R u_k ]
 * 约束：u_min <= u_k <= u_max。
 */

#ifndef LINEAR_MPC_H
#define LINEAR_MPC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MPC_MAX_NX      6u
#define MPC_MAX_NU      2u
#define MPC_MAX_HORIZON 10u
#define MPC_MAX_Z       (MPC_MAX_NU * MPC_MAX_HORIZON)

typedef struct
{
    uint8_t nx;
    uint8_t nu;
    uint8_t horizon;
    float a[MPC_MAX_NX][MPC_MAX_NX];
    float b[MPC_MAX_NX][MPC_MAX_NU];
    float q_diag[MPC_MAX_NX]; /* 状态权重对角阵（均 >= 0） */
    float r_diag[MPC_MAX_NU]; /* 控制权重对角阵（均 > 0） */
    float u_min[MPC_MAX_NU];
    float u_max[MPC_MAX_NU];
    float tol;                /* 梯度步收敛判据（0 时默认 1e-4） */
    uint16_t max_iter;        /* 单次完整求解最大迭代次数（0 时默认 60） */
} linear_mpc_cfg_t;

typedef struct
{
    linear_mpc_cfg_t cfg;
    uint8_t nz; /* nu * horizon */
    /* 稠密 QP：min 0.5 * z^T H z + g^T z，其中 H = S^T Q_bar S + R_bar。 */
    float s_mat[MPC_MAX_HORIZON * MPC_MAX_NX][MPC_MAX_Z];
    float m_mat[MPC_MAX_HORIZON * MPC_MAX_NX][MPC_MAX_NX];
    float h_mat[MPC_MAX_Z][MPC_MAX_Z];
    float step_size; /* 1 / L_max（由幂迭代估计 H 最大特征值） */

    /* FISTA 迭代与热启动状态（支持实时任务分片步进）。 */
    float g_vec[MPC_MAX_Z];
    float z[MPC_MAX_Z];
    float y[MPC_MAX_Z];
    float t_fista;
    uint16_t iter_done;
    bool converged;
    bool initialized;
} linear_mpc_t;

/* 预计算稠密预测矩阵与 Hessian 最大特征值，须在初始化或模型变更时调用一次。 */
bool linear_mpc_init(linear_mpc_t *mpc, const linear_mpc_cfg_t *cfg);

/* 运行期动态调整输入箱式约束（无需重算 Hessian）。 */
bool linear_mpc_update_bounds(linear_mpc_t *mpc, const float *u_min, const float *u_max);

/* 启动新控制拍：构造线性项 g 并用上一拍解平移热启动。 */
bool linear_mpc_begin(linear_mpc_t *mpc, const float *x0, const float *x_ref);

/* 执行最多 max_steps 次 FISTA 迭代（便于高实时任务分片求解）；收敛返回 true。 */
bool linear_mpc_step(linear_mpc_t *mpc, uint16_t max_steps);

/* 一步完整求解并提取首拍控制量 u0_out[nu]。 */
bool linear_mpc_solve(linear_mpc_t *mpc, const float *x0, const float *x_ref, float *u0_out);

void linear_mpc_get_u0(const linear_mpc_t *mpc, float *u0_out);


#ifdef __cplusplus
}
#endif

#endif
