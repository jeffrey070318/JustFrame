/**
 * @file dji_motor.h
 * @brief 大疆 DJI 系列 CAN 电机纯驱动（M3508 / M2006 / GM6020），不含控制闭环。
 *
 * 所有物理量采用 SI 国际单位（rad、rad/s、A、℃）；实例由调用方静态持有，
 * 支持单总线及多总线自动合帧发送（0x200 / 0x1FF / 0x2FF / 0x1FE / 0x2FE）。
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DJI_MOTOR_MAX_COUNT
#define DJI_MOTOR_MAX_COUNT 16u
#endif

typedef enum
{
    DJI_MOTOR_M3508 = 0,
    DJI_MOTOR_M2006,
    DJI_MOTOR_GM6020_VOLT,
    DJI_MOTOR_GM6020_CURR
} dji_motor_type_t;

/* 电机配置：motor_id 对应电调拨码 ID（M3508/M2006 为 1~8，GM6020 为 1~7）；
 * gear_ratio <= 0 时默认按 1.0 处理；daemon_timeout_ms 为 0 表示不启用内部心跳监控。 */
typedef struct
{
    bsp_can_bus_t bus;
    uint8_t motor_id;
    dji_motor_type_t type;
    float gear_ratio;
    bool reverse;
    uint16_t zero_ecd; /* 软零点原始编码器值 [0..8191]，0 表示默认不偏置 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} dji_motor_cfg_t;

/* 电机状态快照（全部换算为 SI 单位，已应用 reverse 方向与 gear_ratio 减速比）。 */
typedef struct
{
    uint16_t raw_ecd;
    int16_t raw_rpm;
    int16_t raw_current;
    int32_t total_rounds;
    float angle_rad;
    float total_angle_rad;
    float vel_rad_s;
    float current_a;
    uint8_t temp_c;
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} dji_motor_state_t;

typedef struct
{
    dji_motor_cfg_t cfg;
    uint16_t rx_id;
    uint16_t tx_group_id;
    uint8_t tx_slot;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    dji_motor_state_t state;
    int16_t cmd_raw;
    bool enabled;
    bool zero_calibrated;
    bool initialized;
} dji_motor_t;

/* 清空内部合帧发送注册表；仅用于系统启动前或主机单元测试用例隔离。 */
void dji_motor_reset_registry(void);

/* 初始化电机实例、注册精确 CAN 过滤并加入合帧发送表；上电默认处于失能态。 */
bsp_status_t dji_motor_init(dji_motor_t *dev, const dji_motor_cfg_t *cfg);

/* 纯协议解码入口：解析 8 字节大疆反馈帧并更新状态，可用于主机测试直接喂帧。 */
bool dji_motor_parse_frame(dji_motor_t *dev, const uint8_t data[8], uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void dji_motor_get_state(const dji_motor_t *dev, dji_motor_state_t *out);

/* 运行期更新软零点编码器值 [0..8191]，并同步重算当前单圈与累计角度。 */
bsp_status_t dji_motor_set_zero_ecd(dji_motor_t *dev, uint16_t zero_ecd);

/* 使能/失能输出；失能态下 cmd_raw 清零且合帧发送强制输出 0。 */
void dji_motor_set_enable(dji_motor_t *dev, bool enable);

/* 设置原始控制量或安培转矩电流；内部按型号上限限幅并应用 reverse 方向。 */
bsp_status_t dji_motor_set_raw(dji_motor_t *dev, int16_t raw_cmd);
bsp_status_t dji_motor_set_current_a(dji_motor_t *dev, float current_a);

/* 按指定总线与报文 ID 直接合帧发送 4 路控制量（无状态直发接口）。 */
bsp_status_t dji_motor_send_group(bsp_can_bus_t bus, uint16_t tx_id, const int16_t cmd[4]);

/* 将全部已注册电机按 (bus, tx_group_id) 自动合帧发送；失能或离线电机对应槽位强制发 0。 */
bsp_status_t dji_motor_flush_all(void);


#ifdef __cplusplus
}
#endif

#endif
