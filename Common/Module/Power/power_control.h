/**
 * @file power_control.h
 * @brief 自适应底盘功率闭环模块：组合多源电源策略机（PowerPlanner）、五重保护 RLS 在线辨识（k_i/k_w）与多策略限功分配。
 */

#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "power_limit.h"
#include "power_planner.h"
#include "rls.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    POWER_ALLOC_UNIFORM = 0u,  /* 等比缩放全部电机电流（保底盘合力方向） */
    POWER_ALLOC_WEIGHTED,      /* 误差置信度权重 + 再生制动负功回收 */
    POWER_ALLOC_PRIORITY       /* 稳定项优先 + 运动项二分缩放（轮腿/舵轮） */
} power_alloc_mode_t;

typedef struct
{
    uint8_t motor_count;                             /* 受控电机数量 [1 .. POWER_LIMIT_MAX_MOTORS] */
    power_motor_model_t init_models[POWER_LIMIT_MAX_MOTORS]; /* 各电机初始功率模型（SI 单位） */
    power_planner_cfg_t planner;                     /* 裁判/超电/缓冲能量预算规划配置 */
    power_alloc_mode_t alloc_mode;
    float weighted_conf_low;                         /* WEIGHTED 误差置信度下限（0 时默认 15） */
    float weighted_conf_high;                        /* WEIGHTED 误差置信度上限（0 时默认 20） */

    /* 可选 2 维 RLS 在线辨识所有同型电机共享的 [k_i, k_w] */
    bool enable_rls;
    float rls_lambda;                                /* 遗忘因子（默认 0.9995） */
    float rls_init_p;                                /* 初始协方差对角（默认 1e-3） */
    float rls_min_power_w;                           /* 参与辨识的最低实测功率门槛 [W]（默认 5.0） */
    float rls_min_phi_norm2;                         /* 激励门控下限（默认 1.0） */
    float rls_max_abs_innov_w;                       /* 新息门控上限 [W]（默认 80.0） */
    float rls_max_p_trace;                           /* 协方差迹上限（默认 10.0） */
    float ki_min;                                    /* k_i 物理下界 [W/A^2] */
    float ki_max;                                    /* k_i 物理上界 [W/A^2] */
    float kw_min;                                    /* k_w 物理下界 [W/(rad/s)^2] */
    float kw_max;                                    /* k_w 物理上界 [W/(rad/s)^2] */
} power_ctrl_cfg_t;

typedef struct
{
    power_planner_in_t planner;
    /* 常规 UNIFORM / WEIGHTED 模式下填 req_current_a；PRIORITY 模式下填 stab_current_a + move_current_a */
    float req_current_a[POWER_LIMIT_MAX_MOTORS];
    float stab_current_a[POWER_LIMIT_MAX_MOTORS];
    float move_current_a[POWER_LIMIT_MAX_MOTORS];
    float meas_current_a[POWER_LIMIT_MAX_MOTORS];    /* 上拍/当前实测电流 [A]（用于 RLS 辨识） */
    float speed_rad_s[POWER_LIMIT_MAX_MOTORS];       /* 当前电机角速度 [rad/s] */
    bool has_err_abs;                                /* WEIGHTED 模式下是否提供转速误差绝对值 */
    float err_abs[POWER_LIMIT_MAX_MOTORS];
    bool measured_power_valid;                       /* 实测底盘总功率是否有效（来自超电/功率计/裁判） */
    float measured_power_w;                          /* 实测底盘总功率 [W] */
} power_ctrl_in_t;

typedef struct
{
    power_planner_out_t plan;
    power_limit_result_t limit;
    float move_scale;                                /* PRIORITY 模式下的运动项缩放系数 [0, 1] */
    float est_ki;                                    /* 当前生效铜损系数 k_i [W/A^2] */
    float est_kw;                                    /* 当前生效铁损风摩系数 k_w [W/(rad/s)^2] */
    bool rls_updated;                                /* 本拍 RLS 是否通过五重门控并更新 */
    uint32_t rls_accept_count;
    uint32_t rls_reject_count;
} power_ctrl_out_t;

typedef struct
{
    power_ctrl_cfg_t cfg;
    power_motor_model_t models[POWER_LIMIT_MAX_MOTORS];
    power_planner_t planner;
    rls_t rls;
    bool rls_ready;
    bool initialized;
} power_ctrl_t;

bool power_ctrl_init(power_ctrl_t *pc, const power_ctrl_cfg_t *cfg);
void power_ctrl_reset_rls(power_ctrl_t *pc);
bool power_ctrl_step(power_ctrl_t *pc, const power_ctrl_in_t *in, power_ctrl_out_t *out);

#ifdef __cplusplus
}
#endif

#endif
