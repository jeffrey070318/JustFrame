/**
 * @file linear_mpc.c
 * @brief 无堆实时线性 MPC（FISTA 投影梯度 QP 求解器）实现。
 */

#include "linear_mpc.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void mat_mul_nx(uint8_t nx, const float a[MPC_MAX_NX][MPC_MAX_NX],
                       const float b[MPC_MAX_NX][MPC_MAX_NX], float out[MPC_MAX_NX][MPC_MAX_NX])
{
    float tmp[MPC_MAX_NX][MPC_MAX_NX];
    for (uint8_t i = 0u; i < nx; ++i)
    {
        for (uint8_t j = 0u; j < nx; ++j)
        {
            float s = 0.0f;
            for (uint8_t k = 0u; k < nx; ++k)
                s += a[i][k] * b[k][j];
            tmp[i][j] = s;
        }
    }
    memcpy(out, tmp, sizeof(tmp));
}

static float estimate_max_eig(const float h[MPC_MAX_Z][MPC_MAX_Z], uint8_t nz)
{
    float v[MPC_MAX_Z];
    const float inv_s = 1.0f / sqrtf((float)nz);
    for (uint8_t i = 0u; i < nz; ++i)
        v[i] = inv_s;

    float eig = 1.0f;
    for (uint8_t it = 0u; it < 20u; ++it)
    {
        float w[MPC_MAX_Z];
        float norm2 = 0.0f;
        for (uint8_t i = 0u; i < nz; ++i)
        {
            float s = 0.0f;
            for (uint8_t j = 0u; j < nz; ++j)
                s += h[i][j] * v[j];
            w[i] = s;
            norm2 += s * s;
        }
        const float norm = sqrtf(norm2);
        if (!isfinite(norm) || norm < 1e-12f)
            break;
        eig = norm;
        for (uint8_t i = 0u; i < nz; ++i)
            v[i] = w[i] / norm;
    }
    return fmaxf(eig, 1e-6f);
}

bool linear_mpc_init(linear_mpc_t *mpc, const linear_mpc_cfg_t *cfg)
{
    if (mpc == NULL || cfg == NULL ||
        cfg->nx == 0u || cfg->nx > MPC_MAX_NX ||
        cfg->nu == 0u || cfg->nu > MPC_MAX_NU ||
        cfg->horizon == 0u || cfg->horizon > MPC_MAX_HORIZON)
        return false;

    for (uint8_t i = 0u; i < cfg->nu; ++i)
    {
        if (cfg->r_diag[i] <= 0.0f || cfg->u_min[i] > cfg->u_max[i])
            return false;
    }

    memset(mpc, 0, sizeof(*mpc));
    mpc->cfg = *cfg;
    if (mpc->cfg.tol <= 0.0f)
        mpc->cfg.tol = 1e-4f;
    if (mpc->cfg.max_iter == 0u)
        mpc->cfg.max_iter = 60u;

    const uint8_t nx = cfg->nx;
    const uint8_t nu = cfg->nu;
    const uint8_t N = cfg->horizon;
    const uint8_t nz = (uint8_t)(nu * N);
    const uint8_t nxN = (uint8_t)(nx * N);
    mpc->nz = nz;

    /* 构造预测矩阵：X = M * x0 + S * U，其中 X = [x_1; x_2; ...; x_N]。 */
    float a_pow[MPC_MAX_HORIZON][MPC_MAX_NX][MPC_MAX_NX];
    memset(a_pow, 0, sizeof(a_pow));
    for (uint8_t i = 0u; i < nx; ++i)
        a_pow[0][i][i] = 1.0f;

    for (uint8_t k = 1u; k < N; ++k)
        mat_mul_nx(nx, a_pow[k - 1u], cfg->a, a_pow[k]);

    /* M 块第 k 行 = A^(k+1)。 */
    float a_cur[MPC_MAX_NX][MPC_MAX_NX];
    memcpy(a_cur, cfg->a, sizeof(a_cur));
    for (uint8_t k = 0u; k < N; ++k)
    {
        for (uint8_t r = 0u; r < nx; ++r)
        {
            for (uint8_t c = 0u; c < nx; ++c)
                mpc->m_mat[k * nx + r][c] = a_cur[r][c];
        }
        if ((k + 1u) < N)
            mat_mul_nx(nx, a_cur, cfg->a, a_cur);
    }

    /* S 块 (k, j)（j <= k）= A^(k-j) * B。 */
    for (uint8_t k = 0u; k < N; ++k)
    {
        for (uint8_t j = 0u; j <= k; ++j)
        {
            const uint8_t p = (uint8_t)(k - j);
            for (uint8_t r = 0u; r < nx; ++r)
            {
                for (uint8_t c = 0u; c < nu; ++c)
                {
                    float s = 0.0f;
                    for (uint8_t m = 0u; m < nx; ++m)
                        s += a_pow[p][r][m] * cfg->b[m][c];
                    mpc->s_mat[k * nx + r][j * nu + c] = s;
                }
            }
        }
    }

    /* Hessian H = S^T * Q_bar * S + R_bar。 */
    for (uint8_t i = 0u; i < nz; ++i)
    {
        for (uint8_t j = i; j < nz; ++j)
        {
            float s = (i == j) ? cfg->r_diag[i % nu] : 0.0f;
            for (uint8_t r = 0u; r < nxN; ++r)
                s += mpc->s_mat[r][i] * cfg->q_diag[r % nx] * mpc->s_mat[r][j];
            mpc->h_mat[i][j] = s;
            mpc->h_mat[j][i] = s;
        }
    }

    const float l_max = estimate_max_eig(mpc->h_mat, nz);
    mpc->step_size = 0.95f / l_max;
    mpc->initialized = true;
    return true;
}

bool linear_mpc_update_bounds(linear_mpc_t *mpc, const float *u_min, const float *u_max)
{
    if (mpc == NULL || !mpc->initialized || u_min == NULL || u_max == NULL)
        return false;
    for (uint8_t i = 0u; i < mpc->cfg.nu; ++i)
    {
        if (u_min[i] > u_max[i])
            return false;
    }
    for (uint8_t i = 0u; i < mpc->cfg.nu; ++i)
    {
        mpc->cfg.u_min[i] = u_min[i];
        mpc->cfg.u_max[i] = u_max[i];
    }
    return true;
}

bool linear_mpc_begin(linear_mpc_t *mpc, const float *x0, const float *x_ref)
{
    if (mpc == NULL || !mpc->initialized || x0 == NULL)
        return false;

    const uint8_t nx = mpc->cfg.nx;
    const uint8_t nu = mpc->cfg.nu;
    const uint8_t N = mpc->cfg.horizon;
    const uint8_t nxN = (uint8_t)(nx * N);

    /* 计算无控预测误差 e_free = M * x0 - X_ref，再求 g = S^T * Q_bar * e_free。 */
    float q_efree[MPC_MAX_HORIZON * MPC_MAX_NX];
    for (uint8_t r = 0u; r < nxN; ++r)
    {
        float mx = 0.0f;
        for (uint8_t c = 0u; c < nx; ++c)
            mx += mpc->m_mat[r][c] * x0[c];
        const float xr = (x_ref != NULL) ? x_ref[r % nx] : 0.0f;
        q_efree[r] = mpc->cfg.q_diag[r % nx] * (mx - xr);
    }

    for (uint8_t i = 0u; i < mpc->nz; ++i)
    {
        float s = 0.0f;
        for (uint8_t r = 0u; r < nxN; ++r)
            s += mpc->s_mat[r][i] * q_efree[r];
        mpc->g_vec[i] = s;
    }

    /* 平移上一拍解作热启动并投影至当前约束箱内。 */
    for (uint8_t k = 0u; k < (uint8_t)(N - 1u); ++k)
    {
        for (uint8_t c = 0u; c < nu; ++c)
            mpc->z[k * nu + c] = mpc->z[(k + 1u) * nu + c];
    }
    for (uint8_t i = 0u; i < mpc->nz; ++i)
    {
        const uint8_t c = (uint8_t)(i % nu);
        mpc->z[i] = math_clamp(mpc->z[i], mpc->cfg.u_min[c], mpc->cfg.u_max[c]);
        mpc->y[i] = mpc->z[i];
    }

    mpc->t_fista = 1.0f;
    mpc->iter_done = 0u;
    mpc->converged = false;
    return true;
}

bool linear_mpc_step(linear_mpc_t *mpc, uint16_t max_steps)
{
    if (mpc == NULL || !mpc->initialized)
        return false;

    const uint8_t nz = mpc->nz;
    const uint8_t nu = mpc->cfg.nu;

    for (uint16_t step = 0u; step < max_steps && !mpc->converged; ++step)
    {
        float z_next[MPC_MAX_Z];
        float max_diff = 0.0f;

        for (uint8_t i = 0u; i < nz; ++i)
        {
            float grad = mpc->g_vec[i];
            for (uint8_t j = 0u; j < nz; ++j)
                grad += mpc->h_mat[i][j] * mpc->y[j];
            const uint8_t c = (uint8_t)(i % nu);
            z_next[i] = math_clamp(mpc->y[i] - mpc->step_size * grad,
                                   mpc->cfg.u_min[c], mpc->cfg.u_max[c]);
            const float diff = fabsf(z_next[i] - mpc->z[i]);
            if (diff > max_diff)
                max_diff = diff;
        }

        const float t_next = 0.5f * (1.0f + sqrtf(1.0f + 4.0f * mpc->t_fista * mpc->t_fista));
        const float beta = (mpc->t_fista - 1.0f) / t_next;

        for (uint8_t i = 0u; i < nz; ++i)
        {
            mpc->y[i] = z_next[i] + beta * (z_next[i] - mpc->z[i]);
            mpc->z[i] = z_next[i];
        }

        mpc->t_fista = t_next;
        mpc->iter_done += 1u;
        if (max_diff <= mpc->cfg.tol)
            mpc->converged = true;
    }

    return mpc->converged;
}

void linear_mpc_get_u0(const linear_mpc_t *mpc, float *u0_out)
{
    if (mpc == NULL || !mpc->initialized || u0_out == NULL)
        return;
    for (uint8_t i = 0u; i < mpc->cfg.nu; ++i)
        u0_out[i] = mpc->z[i];
}

bool linear_mpc_solve(linear_mpc_t *mpc, const float *x0, const float *x_ref, float *u0_out)
{
    if (mpc == NULL || !mpc->initialized || u0_out == NULL)
        return false;
    if (!linear_mpc_begin(mpc, x0, x_ref))
        return false;
    (void)linear_mpc_step(mpc, mpc->cfg.max_iter);
    linear_mpc_get_u0(mpc, u0_out);
    return true;
}
