/**
 * @file test_controller.c
 * @brief 测试 math_utils、PID、SMC、LESO 与通用多电机 PowerLimit 控制律。
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "leso.h"
#include "math_utils.h"
#include "pid.h"
#include "power_limit.h"
#include "smc.h"

static void test_math_utils(void)
{
    assert(math_clamp(15.0f, -10.0f, 10.0f) == 10.0f);
    assert(math_clamp(NAN, -10.0f, 10.0f) == 0.0f);
    assert(math_deadband(0.04f, 0.05f) == 0.0f);
    assert(fabsf(math_angle_diff_rad(-3.10f, 3.10f) - (MATH_TWO_PI - 6.20f)) < 1e-4f);

    math_lpf_t lpf;
    math_lpf_init(&lpf, 0.01f, 0.0f);
    for (int i = 0; i < 200; ++i)
        (void)math_lpf_update(&lpf, 10.0f, 0.001f);
    assert(lpf.out > 9.9f && lpf.out <= 10.0f);

    math_ramp_t ramp;
    math_ramp_init(&ramp, 2.0f, 0.0f);
    assert(fabsf(math_ramp_update(&ramp, 10.0f, 0.5f) - 1.0f) < 1e-5f);
    assert(fabsf(math_ramp_update(&ramp, 10.0f, 0.5f) - 2.0f) < 1e-5f);
}

static void test_pid(void)
{
    pid_t pid;
    const pid_cfg_t cfg = {
        .kp = 4.0f,
        .ki = 2.0f,
        .kd = 0.1f,
        .max_out = 5.0f,
        .integral_limit = 3.0f,
        .error_period = MATH_TWO_PI,
        .mode = PID_MODE_POSITION,
        .derivative_on_measure = true,
        .trapezoidal_integral = true,
        .anti_windup = true,
    };
    assert(pid_init(&pid, &cfg));

    /* 跨 ±pi 最短路径：target=-3.0, measure=+3.0 应输出正向控制量。 */
    const float u0 = pid_update(&pid, -3.0f, 3.0f, 0.01f);
    assert(u0 > 0.0f);

    /* 微分先行在设定值阶跃但测量值不变时，D 项应为 0。 */
    const float u1 = pid_update(&pid, -2.5f, 3.0f, 0.01f);
    assert(isfinite(u1) && fabsf(pid.d_out) < 1e-6f);

    /* 条件抗饱和：大误差饱和后积分不应继续向上发散。 */
    pid_reset(&pid);
    for (int i = 0; i < 50; ++i)
        (void)pid_update(&pid, 2.0f, 0.0f, 0.05f);
    assert(pid.saturated && pid.i_out <= 0.1f);

    /* 非法输入安全返回 0。 */
    assert(pid_update(&pid, NAN, 0.0f, 0.01f) == 0.0f);
    assert(pid_update(&pid, 1.0f, 0.0f, 0.0f) == 0.0f);
}

static void test_smc(void)
{
    smc_t smc;
    const smc_cfg_t cfg = {
        .c = 8.0f,
        .k = 3.0f,
        .epsilon = 2.0f,
        .phi = 0.5f,
        .error_eps = 1e-3f,
        .u_max = 20.0f,
        .gx = 1.0f,
    };
    assert(smc_init(&smc, &cfg));

    float x = 0.0f;
    float dx = 0.0f;
    const float dt = 0.002f;
    for (int i = 0; i < 1500; ++i)
    {
        const float u = smc_update(&smc, x, dx, 1.0f, dt);
        assert(smc.valid);
        dx += u * dt;
        x += dx * dt;
    }
    assert(fabsf(x - 1.0f) < 0.02f);
}

static void test_leso(void)
{
    /* 一阶积分器：x' = u + d，其中真实未知扰动 d = 2.5。 */
    leso_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.nx = 1u;
    cfg.nu = 1u;
    cfg.sample_time_s = 0.002f;
    cfg.b[0][0] = 1.0f;
    cfg.lx[0][0] = 40.0f;
    cfg.ld[0][0] = 400.0f;
    cfg.disturbance_limit[0] = 10.0f;

    leso_t obs;
    const float init_x[LESO_MAX_STATES] = {0.0f};
    assert(leso_init(&obs, &cfg, init_x) == LESO_OK);

    float x_true = 0.0f;
    const float d_true = 2.5f;
    const float u_app[LESO_MAX_INPUTS] = {1.0f};
    leso_out_t out;
    for (int i = 0; i < 500; ++i)
    {
        x_true += (u_app[0] + d_true) * 0.002f;
        const float meas[LESO_MAX_STATES] = {x_true};
        assert(leso_update(&obs, meas, u_app, 0.002f, true, &out) == LESO_OK);
    }
    assert(fabsf(out.disturbance[0] - d_true) < 0.05f);

    /* 大跨步 dt 必须被拦截。 */
    const float meas[LESO_MAX_STATES] = {x_true};
    assert(leso_update(&obs, meas, u_app, 0.01f, true, &out) == LESO_ERR_DATA);
}

static void test_power_limit(void)
{
    const power_motor_model_t models[4] = {
        {.k_t = 0.3f, .k_i = 0.2f, .k_w = 0.001f, .p0 = 1.5f},
        {.k_t = 0.3f, .k_i = 0.2f, .k_w = 0.001f, .p0 = 1.5f},
        {.k_t = 0.3f, .k_i = 0.2f, .k_w = 0.001f, .p0 = 1.5f},
        {.k_t = 0.3f, .k_i = 0.2f, .k_w = 0.001f, .p0 = 1.5f},
    };
    const float cur[4] = {12.0f, 12.0f, -12.0f, -12.0f};
    const float spd[4] = {10.0f, 10.0f, -10.0f, -10.0f};

    float est_w = 0.0f;
    assert(power_limit_estimate(models, cur, spd, 4u, &est_w));
    assert(est_w > 200.0f);

    /* 预算 80 W 应精确缩放至 ~80 W。 */
    const power_limit_result_t res = power_limit_solve(models, cur, spd, 4u, 80.0f);
    assert(res.state == POWER_LIMIT_SCALED);
    assert(res.scale > 0.0f && res.scale < 1.0f);
    assert(fabsf(res.output_w - 80.0f) < 0.05f);

    /* 预算低于空载损耗（~6.4 W）时返回不可行并清零输出电流。 */
    const power_limit_result_t inf = power_limit_solve(models, cur, spd, 4u, 3.0f);
    assert(inf.state == POWER_LIMIT_INFEASIBLE && inf.scale == 0.0f);
    assert(inf.scaled_current_a[0] == 0.0f);
}

int main(void)
{
    test_math_utils();
    test_pid();
    test_smc();
    test_leso();
    test_power_limit();
    return 0;
}
