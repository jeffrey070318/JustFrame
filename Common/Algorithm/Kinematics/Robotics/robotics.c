/**
 * @file robotics.c
 * @brief 通用 N 轴串联机械臂正逆运动学、雅可比与重力补偿实现。
 */

#include "robotics.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void mat4_identity(float m[4][4])
{
    memset(m, 0, sizeof(float) * 16u);
    m[0][0] = 1.0f;
    m[1][1] = 1.0f;
    m[2][2] = 1.0f;
    m[3][3] = 1.0f;
}

static void mat4_mul(const float a[4][4], const float b[4][4], float out[4][4])
{
    float res[4][4];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        for (uint8_t j = 0u; j < 4u; ++j)
        {
            res[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] +
                        a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    memcpy(out, res, sizeof(res));
}

static void dh_transform(const robotics_joint_dh_t *j, float q_rad, float t[4][4])
{
    const float th = q_rad + j->theta0_rad;
    const float ct = cosf(th);
    const float st = sinf(th);
    const float ca = cosf(j->alpha_rad);
    const float sa = sinf(j->alpha_rad);

    t[0][0] = ct;   t[0][1] = -st * ca; t[0][2] =  st * sa; t[0][3] = j->a_m * ct;
    t[1][0] = st;   t[1][1] =  ct * ca; t[1][2] = -ct * sa; t[1][3] = j->a_m * st;
    t[2][0] = 0.0f; t[2][1] =  sa;      t[2][2] =  ca;      t[2][3] = j->d_m;
    t[3][0] = 0.0f; t[3][1] =  0.0f;    t[3][2] =  0.0f;    t[3][3] = 1.0f;
}

static bool solve_3x3(const float a[3][3], const float b[3], float x[3])
{
    const float c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    const float c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
    const float c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    const float det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if (!isfinite(det) || fabsf(det) < 1e-12f)
        return false;

    float inv[3][3];
    const float id = 1.0f / det;
    inv[0][0] = c00 * id;
    inv[1][0] = c01 * id;
    inv[2][0] = c02 * id;
    inv[0][1] = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]) * id;
    inv[1][1] =  (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * id;
    inv[2][1] = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]) * id;
    inv[0][2] =  (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * id;
    inv[1][2] = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]) * id;
    inv[2][2] =  (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * id;

    for (uint8_t i = 0u; i < 3u; ++i)
        x[i] = inv[i][0] * b[0] + inv[i][1] * b[1] + inv[i][2] * b[2];
    return true;
}

bool robotics_arm_init(robotics_arm_t *arm, uint8_t dof,
                       const robotics_joint_dh_t *joints, const float gravity_world[3])
{
    if (arm == NULL || joints == NULL || dof == 0u || dof > ROBOTICS_MAX_DOF)
        return false;

    memset(arm, 0, sizeof(*arm));
    arm->dof = dof;
    memcpy(arm->joints, joints, (size_t)dof * sizeof(robotics_joint_dh_t));
    if (gravity_world != NULL)
    {
        memcpy(arm->gravity_world, gravity_world, sizeof(arm->gravity_world));
    }
    else
    {
        arm->gravity_world[0] = 0.0f;
        arm->gravity_world[1] = 0.0f;
        arm->gravity_world[2] = -9.81f;
    }
    arm->valid = true;
    return true;
}

bool robotics_fk(const robotics_arm_t *arm, const float *q_rad, robotics_pose_t *pose_out)
{
    if (arm == NULL || !arm->valid || q_rad == NULL || pose_out == NULL)
        return false;

    float cur[4][4];
    mat4_identity(cur);
    for (uint8_t i = 0u; i < arm->dof; ++i)
    {
        float ti[4][4];
        dh_transform(&arm->joints[i], q_rad[i], ti);
        mat4_mul(cur, ti, cur);
    }

    memcpy(pose_out->t, cur, sizeof(cur));
    pose_out->pos[0] = cur[0][3];
    pose_out->pos[1] = cur[1][3];
    pose_out->pos[2] = cur[2][3];
    return true;
}

bool robotics_jacobian(const robotics_arm_t *arm, const float *q_rad,
                       float jac_out[6][ROBOTICS_MAX_DOF])
{
    if (arm == NULL || !arm->valid || q_rad == NULL || jac_out == NULL)
        return false;

    memset(jac_out, 0, sizeof(float) * 6u * ROBOTICS_MAX_DOF);

    float origins[ROBOTICS_MAX_DOF + 1u][3];
    float z_axes[ROBOTICS_MAX_DOF + 1u][3];
    float cur[4][4];
    mat4_identity(cur);

    origins[0][0] = 0.0f; origins[0][1] = 0.0f; origins[0][2] = 0.0f;
    z_axes[0][0] = 0.0f;  z_axes[0][1] = 0.0f;  z_axes[0][2] = 1.0f;

    for (uint8_t i = 0u; i < arm->dof; ++i)
    {
        float ti[4][4];
        dh_transform(&arm->joints[i], q_rad[i], ti);
        mat4_mul(cur, ti, cur);
        origins[i + 1u][0] = cur[0][3];
        origins[i + 1u][1] = cur[1][3];
        origins[i + 1u][2] = cur[2][3];
        z_axes[i + 1u][0] = cur[0][2];
        z_axes[i + 1u][1] = cur[1][2];
        z_axes[i + 1u][2] = cur[2][2];
    }

    const float *pe = origins[arm->dof];
    for (uint8_t i = 0u; i < arm->dof; ++i)
    {
        const float r[3] = {pe[0] - origins[i][0], pe[1] - origins[i][1], pe[2] - origins[i][2]};
        float jv[3];
        math_vec3_cross(z_axes[i], r, jv);
        jac_out[0][i] = jv[0];
        jac_out[1][i] = jv[1];
        jac_out[2][i] = jv[2];
        jac_out[3][i] = z_axes[i][0];
        jac_out[4][i] = z_axes[i][1];
        jac_out[5][i] = z_axes[i][2];
    }
    return true;
}

bool robotics_ik_pos(const robotics_arm_t *arm, const float target_pos[3],
                     const float *q_init_rad, float damping, float pos_tol_m,
                     uint16_t max_iter, float *q_out_rad)
{
    if (arm == NULL || !arm->valid || target_pos == NULL || q_out_rad == NULL ||
        max_iter == 0u || pos_tol_m <= 0.0f)
        return false;

    const float lam = (damping > 0.0f) ? damping : 0.05f;
    const float lam2 = lam * lam;

    float q[ROBOTICS_MAX_DOF] = {0};
    if (q_init_rad != NULL)
        memcpy(q, q_init_rad, (size_t)arm->dof * sizeof(float));

    for (uint16_t iter = 0u; iter < max_iter; ++iter)
    {
        robotics_pose_t pose;
        if (!robotics_fk(arm, q, &pose))
            return false;

        const float err[3] = {
            target_pos[0] - pose.pos[0],
            target_pos[1] - pose.pos[1],
            target_pos[2] - pose.pos[2],
        };
        if (math_vec3_norm(err) <= pos_tol_m)
        {
            memcpy(q_out_rad, q, (size_t)arm->dof * sizeof(float));
            return true;
        }

        float jac[6][ROBOTICS_MAX_DOF];
        if (!robotics_jacobian(arm, q, jac))
            return false;

        /* 阻尼最小二乘：dq = J_v^T * (J_v * J_v^T + lam^2 * I)^-1 * err。 */
        float jjt[3][3];
        for (uint8_t r = 0u; r < 3u; ++r)
        {
            for (uint8_t c = 0u; c < 3u; ++c)
            {
                float s = (r == c) ? lam2 : 0.0f;
                for (uint8_t k = 0u; k < arm->dof; ++k)
                    s += jac[r][k] * jac[c][k];
                jjt[r][c] = s;
            }
        }

        float y[3];
        if (!solve_3x3(jjt, err, y))
            return false;

        for (uint8_t k = 0u; k < arm->dof; ++k)
        {
            const float dq = jac[0][k] * y[0] + jac[1][k] * y[1] + jac[2][k] * y[2];
            q[k] += math_abs_clamp(dq, 0.5f);
            if (arm->joints[k].q_min_rad < arm->joints[k].q_max_rad)
                q[k] = math_clamp(q[k], arm->joints[k].q_min_rad, arm->joints[k].q_max_rad);
        }
    }

    memcpy(q_out_rad, q, (size_t)arm->dof * sizeof(float));
    return false;
}

bool robotics_gravity_torque(const robotics_arm_t *arm, const float *q_rad, float *tau_out_nm)
{
    if (arm == NULL || !arm->valid || q_rad == NULL || tau_out_nm == NULL)
        return false;

    memset(tau_out_nm, 0, (size_t)arm->dof * sizeof(float));

    float origins[ROBOTICS_MAX_DOF + 1u][3];
    float z_axes[ROBOTICS_MAX_DOF + 1u][3];
    float cur[4][4];
    mat4_identity(cur);

    origins[0][0] = 0.0f; origins[0][1] = 0.0f; origins[0][2] = 0.0f;
    z_axes[0][0] = 0.0f;  z_axes[0][1] = 0.0f;  z_axes[0][2] = 1.0f;

    for (uint8_t link = 0u; link < arm->dof; ++link)
    {
        float ti[4][4];
        dh_transform(&arm->joints[link], q_rad[link], ti);
        mat4_mul(cur, ti, cur);

        origins[link + 1u][0] = cur[0][3];
        origins[link + 1u][1] = cur[1][3];
        origins[link + 1u][2] = cur[2][3];
        z_axes[link + 1u][0] = cur[0][2];
        z_axes[link + 1u][1] = cur[1][2];
        z_axes[link + 1u][2] = cur[2][2];

        const float m = arm->joints[link].mass_kg;
        if (m <= 0.0f)
            continue;

        const float *cl = arm->joints[link].com_local;
        const float com_w[3] = {
            cur[0][0] * cl[0] + cur[0][1] * cl[1] + cur[0][2] * cl[2] + cur[0][3],
            cur[1][0] * cl[0] + cur[1][1] * cl[1] + cur[1][2] * cl[2] + cur[1][3],
            cur[2][0] * cl[0] + cur[2][1] * cl[1] + cur[2][2] * cl[2] + cur[2][3],
        };
        const float f_comp[3] = {
            -m * arm->gravity_world[0],
            -m * arm->gravity_world[1],
            -m * arm->gravity_world[2],
        };

        for (uint8_t j = 0u; j <= link; ++j)
        {
            const float r[3] = {com_w[0] - origins[j][0], com_w[1] - origins[j][1], com_w[2] - origins[j][2]};
            float jv[3];
            math_vec3_cross(z_axes[j], r, jv);
            tau_out_nm[j] += math_vec3_dot(jv, f_comp);
        }
    }

    return true;
}
