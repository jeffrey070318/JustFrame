/**
 * @file power_limit.h
 * @brief 通用多电机二次功率模型与总功率预算缩放求解器（适配两轮平衡、四轮全向/麦轮、舵轮底盘）。
 *
 * 单电机功率模型（SI 单位）：P = k_t * I * omega + k_i * I^2 + k_w * omega^2 + p0
 * 其中 I 为转矩电流 [A]，omega 为电机轴角速度 [rad/s]，P 为功率 [W]。
 */

#ifndef POWER_LIMIT_H
#define POWER_LIMIT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_LIMIT_MAX_MOTORS 8u

typedef struct
{
    float k_t; /* 机械功率系数 [W / (A * rad/s)]，通常等于转矩常数 Kt */
    float k_i; /* 铜损系数 [W / A^2] (>= 0) */
    float k_w; /* 铁损与风摩系数 [W / (rad/s)^2] (>= 0) */
    float p0;  /* 静态功耗 [W] (>= 0) */
} power_motor_model_t;

typedef enum
{
    POWER_LIMIT_INVALID = 0,
    POWER_LIMIT_OK,
    POWER_LIMIT_SCALED,
    POWER_LIMIT_INFEASIBLE
} power_limit_state_t;

typedef struct
{
    power_limit_state_t state;
    float scale;                           /* 统一缩放因子 [0, 1] */
    float request_w;                       /* 限功前总预测功率 [W] */
    float output_w;                        /* 限功后总预测功率 [W] */
    float idle_w;                          /* 零电流时的静态+转速损耗 [W] */
    float scaled_current_a[POWER_LIMIT_MAX_MOTORS];
} power_limit_result_t;

bool power_limit_model_valid(const power_motor_model_t *models, uint8_t count);

bool power_limit_estimate(const power_motor_model_t *models, const float *current_a,
                          const float *speed_rad_s, uint8_t count, float *power_w_out);

/* 按总功率预算 budget_w 求解统一电流缩放系数 scale ∈ [0, 1]。 */
power_limit_result_t power_limit_solve(const power_motor_model_t *models, const float *current_a,
                                       const float *speed_rad_s, uint8_t count, float budget_w);

/* 误差权重 + 再生制动负功回收限功求解器：
 * 负功率电机保留原电流并将回收功率计入可用总池，正功率电机按误差置信度权重（或需求比）独立分配配额并逐机解二次方程反算电流。
 * err_abs 为各电机转速误差绝对值（为 NULL 时退化为纯需求比例分配）；
 * conf_low / conf_high 定义混合置信度区间（默认 <=0 时取 [15, 20]）。 */
power_limit_result_t power_limit_solve_weighted(const power_motor_model_t *models,
                                                const float *current_a,
                                                const float *speed_rad_s,
                                                const float *err_abs,
                                                uint8_t count,
                                                float budget_w,
                                                float conf_low,
                                                float conf_high);


#ifdef __cplusplus
}
#endif

#endif
