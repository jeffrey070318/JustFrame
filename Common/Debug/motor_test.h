/**
 * @file motor_test.h
 * @brief 通用单电机台架安全自检状态机（过温/失联/堵转/超时保护 + 速度斜坡 PI 测试）。
 */

#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_TEST_ERR_NONE      0u
#define MOTOR_TEST_ERR_OFFLINE   (1u << 0)
#define MOTOR_TEST_ERR_OVERTEMP  (1u << 1)
#define MOTOR_TEST_ERR_STALL     (1u << 2)
#define MOTOR_TEST_ERR_DT_OVERRUN (1u << 3)
#define MOTOR_TEST_ERR_TX_FAIL   (1u << 4)

typedef enum
{
    MOTOR_TEST_IDLE = 0u,
    MOTOR_TEST_RUNNING,
    MOTOR_TEST_FAULT
} motor_test_state_t;

typedef struct
{
    float target_vel_rad_s;    /* 目标测试转速 [rad/s] */
    float ramp_acc_rad_s2;     /* 目标转速斜坡加速度 [rad/s^2] */
    float kp;                  /* 速度环比例增益 */
    float ki;                  /* 速度环积分增益 */
    float max_output;          /* 输出限幅（电流/力矩，须 > 0） */
    float max_temp_c;          /* 过温保护阈值 [℃]（<= 0 时默认 70 ℃） */
    float stall_vel_rad_s;     /* 堵转判定低速阈值 [rad/s] */
    float stall_out_ratio;     /* 堵转判定高输出占比 [0..1] */
    uint32_t stall_time_ms;    /* 堵转持续判定时长 [ms]（0 关闭堵转检测） */
    uint32_t offline_ms;       /* 反馈失联超时 [ms] */
    float max_dt_s;            /* 最大允许控制周期 [s]（<= 0 不检查） */
} motor_test_cfg_t;

typedef struct
{
    float vel_rad_s;
    float temp_c;
    uint32_t last_rx_ms;
    bool online;
    bool tx_ok;
} motor_test_feedback_t;

typedef struct
{
    motor_test_cfg_t cfg;
    motor_test_state_t state;
    uint32_t fault_mask;
    float vel_ref_rad_s;
    float integral;
    float output;
    uint32_t stall_ms;
    bool initialized;
} motor_test_t;

bool motor_test_init(motor_test_t *mt, const motor_test_cfg_t *cfg);
void motor_test_start(motor_test_t *mt);
void motor_test_stop(motor_test_t *mt);
void motor_test_clear_fault(motor_test_t *mt);

/* 周期更新：输入最新反馈与当前时间戳，返回本拍安全输出（非 RUNNING 或故障时强制输出 0）。 */
float motor_test_step(motor_test_t *mt, const motor_test_feedback_t *fb,
                      float dt_s, uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
