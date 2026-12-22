/**
 * @file dm_motor.h
 * @brief 达妙 DM 系列 CAN 电机纯驱动（DM8009 / DM4310 等），按实例独立配置量程与安全限幅。
 *
 * 所有物理量采用 SI 国际单位（rad、rad/s、N·m、℃）；内置单帧非物理位置毛刺拦截，
 * 支持 MIT、位置速度与纯速度控制模式，不含外层控制律。
 */

#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 控制模式对应的 CAN ID 偏移（发送 ID = tx_id + mode）。 */
typedef enum
{
    DM_MODE_MIT       = 0x000u,
    DM_MODE_POS_VEL   = 0x100u,
    DM_MODE_VEL       = 0x200u,
    DM_MODE_FORCE_POS = 0x300u
} dm_motor_mode_t;

/* 达妙反馈帧高 4 位状态/故障码。 */
typedef enum
{
    DM_STATE_DISABLED     = 0x0u,
    DM_STATE_ENABLED      = 0x1u,
    DM_STATE_OVERVOLTAGE  = 0x8u,
    DM_STATE_UNDERVOLTAGE = 0x9u,
    DM_STATE_OVERCURRENT  = 0xAu,
    DM_STATE_MOS_OVERTEMP = 0xBu,
    DM_STATE_COIL_OVERTEMP = 0xCu,
    DM_STATE_COMM_LOSS    = 0xDu,
    DM_STATE_OVERLOAD     = 0xEu,
    DM_STATE_UNKNOWN      = 0xFFu
} dm_motor_state_code_t;

/* 协议量程（须与上位机烧录到电机内部的 PMAX / VMAX / TMAX 完全一致）。 */
typedef struct
{
    float pos_max_rad;
    float vel_max_rad_s;
    float torque_max_nm;
    float kp_max;
    float kd_max;
} dm_motor_limits_t;

/* 常用型号参考量程宏（实际以电调烧录参数为准）。 */
#define DM_MOTOR_LIMITS_8009 {6.283f, 30.0f, 30.0f, 500.0f, 5.0f}
#define DM_MOTOR_LIMITS_4310 {12.5f,  30.0f, 10.0f, 500.0f, 5.0f}

typedef struct
{
    bsp_can_bus_t bus;
    uint16_t tx_id;
    uint16_t rx_id;
    dm_motor_mode_t mode;
    dm_motor_limits_t limits;
    float torque_limit_nm;
    float zero_offset_rad; /* 软零点偏置 [rad]（pos_rad = raw_pos_rad - zero_offset_rad） */
    bool reverse;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} dm_motor_cfg_t;

typedef struct
{
    uint8_t motor_id;
    dm_motor_state_code_t err_state;
    float raw_pos_rad; /* 已含 reverse 方向、未扣零点偏置的硬件反馈角 [rad] */
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float mos_temp_c;
    float rotor_temp_c;
    uint32_t rx_count;
    uint32_t glitch_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} dm_motor_state_t;

typedef struct
{
    dm_motor_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    dm_motor_state_t state;
    bool glitch_pending;
    bool initialized;
} dm_motor_t;

/* 校验电机配置中的量程与限幅合法性。 */
bool dm_motor_cfg_valid(const dm_motor_cfg_t *cfg);

/* 初始化达妙电机实例并注册精确 CAN 接收过滤。 */
bsp_status_t dm_motor_init(dm_motor_t *dev, const dm_motor_cfg_t *cfg);

/* 纯协议解码入口：按实例量程解析 8 字节反馈帧并执行单帧毛刺保护。 */
bool dm_motor_parse_frame(dm_motor_t *dev, const uint8_t data[8], uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void dm_motor_get_state(const dm_motor_t *dev, dm_motor_state_t *out);

/* 运行期更新软零点偏置 [rad]，反馈 pos_rad 与 MIT/位置指令同步生效。 */
bsp_status_t dm_motor_set_zero_offset(dm_motor_t *dev, float zero_offset_rad);

/* 模式管理指令：使能、失能、清除故障、保存当前位置为零点。 */
bsp_status_t dm_motor_enable(dm_motor_t *dev);
bsp_status_t dm_motor_disable(dm_motor_t *dev);
bsp_status_t dm_motor_clear_error(dm_motor_t *dev);
bsp_status_t dm_motor_save_zero(dm_motor_t *dev);

/* 纯编码函数：按给定限幅将 MIT 指令打包为 8 字节 CAN 帧（内部对各量限幅防止溢出翻转）。 */
bool dm_motor_pack_mit(const dm_motor_limits_t *limits, float pos_rad, float vel_rad_s,
                       float kp, float kd, float torque_nm, uint8_t out_data[8]);

/* 控制发送接口（自动按 reverse 处理符号并按 torque_limit_nm 限幅）。 */
bsp_status_t dm_motor_send_mit(dm_motor_t *dev, float pos_rad, float vel_rad_s,
                               float kp, float kd, float torque_nm);
bsp_status_t dm_motor_send_torque(dm_motor_t *dev, float torque_nm);
bsp_status_t dm_motor_send_pos_vel(dm_motor_t *dev, float pos_rad, float vel_rad_s);
bsp_status_t dm_motor_send_vel(dm_motor_t *dev, float vel_rad_s);


#ifdef __cplusplus
}
#endif

#endif
