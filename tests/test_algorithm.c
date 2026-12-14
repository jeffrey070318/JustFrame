/**
 * @file test_algorithm.c
 * @brief 测试 Mahony、VQF 六轴姿态解算与静态维度 Kalman 滤波器。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "kalman.h"
#include "mahony.h"
#include "math_utils.h"
#include "vqf.h"

static void test_mahony_tilt_convergence(void)
{
    mahony_t f;
    mahony_init(&f, 2.0f, 0.0f);

    /* 绕 X 轴倾斜 +30 deg：机体系测量到的比力（重力反方向）为 [0, g*sin(30°), g*cos(30°)]。 */
    const float roll_true = 30.0f * MATH_DEG_TO_RAD;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float acc[3] = {0.0f, 9.80665f * sinf(roll_true), 9.80665f * cosf(roll_true)};

    for (int i = 0; i < 2000; ++i)
        assert(mahony_update(&f, gyro, acc, 0.002f));

    assert(fabsf(f.euler_rad[0] - roll_true) < 0.02f);
    assert(fabsf(f.euler_rad[1]) < 0.02f);
}

static void test_vqf_tilt_and_yaw(void)
{
    vqf_t f;
    assert(vqf_init(&f, 0.002f));

    /* 静止水平并存在 Z 轴静止后旋转测试：先水平收敛再绕 Z 轴旋转 90 deg。 */
    const float acc_flat[3] = {0.0f, 0.0f, 9.80665f};
    const float gyro_zero[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 500; ++i)
        vqf_update(&f, gyro_zero, acc_flat);
    vqf_output(&f);
    assert(fabsf(f.euler_rad[0]) < 0.02f && fabsf(f.euler_rad[1]) < 0.02f);

    /* 1 rad/s 绕 Z 轴转 1.0 s -> yaw_total_rad 约等于 1.0 rad。 */
    const float gyro_yaw[3] = {0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 500; ++i)
        vqf_update(&f, gyro_yaw, acc_flat);
    vqf_output(&f);
    assert(fabsf(f.yaw_total_rad - 1.0f) < 0.05f);
}

static void test_kalman_const_velocity(void)
{
    /* 2 维常速模型：x = [pos, vel]^T，只观测 pos。 */
    kalman_t kf;
    assert(kalman_init(&kf, 2u, 1u, 0u));

    const float dt = 0.01f;
    kf.f[0][0] = 1.0f; kf.f[0][1] = dt;
    kf.f[1][0] = 0.0f; kf.f[1][1] = 1.0f;
    kf.h[0][0] = 1.0f; kf.h[0][1] = 0.0f;
    kf.q[0][0] = 1e-4f; kf.q[1][1] = 1e-3f;
    kf.r[0][0] = 1e-2f;
    kf.p[0][0] = 10.0f; kf.p[1][1] = 10.0f;

    const float true_v = 2.0f;
    for (int k = 1; k <= 300; ++k)
    {
        const float z[1] = {true_v * (float)k * dt};
        assert(kalman_predict(&kf, NULL));
        assert(kalman_correct(&kf, z));
    }

    assert(fabsf(kf.x[0] - 6.0f) < 0.05f);
    assert(fabsf(kf.x[1] - true_v) < 0.1f);

    /* 奇异 R=0 且 P=0 时应返回 false 且不破坏状态。 */
    kf.p[0][0] = 0.0f; kf.p[0][1] = 0.0f; kf.p[1][0] = 0.0f; kf.p[1][1] = 0.0f;
    kf.r[0][0] = 0.0f;
    const float bad_z[1] = {0.0f};
    assert(!kalman_correct(&kf, bad_z));
}

int main(void)
{
    test_mahony_tilt_convergence();
    test_vqf_tilt_and_yaw();
    test_kalman_const_velocity();
    return 0;
}
