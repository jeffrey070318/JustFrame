/**
 * @file referee.h
 * @brief RoboMaster 裁判系统串口流式解包驱动（115200 bps 8N1，SOF 0xA5 + CRC8 + CRC16）。
 */

#ifndef REFEREE_H
#define REFEREE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define REFEREE_SOF           0xA5u
#define REFEREE_HEADER_LEN    5u
#define REFEREE_CMD_ID_LEN    2u
#define REFEREE_TAIL_LEN      2u
#define REFEREE_DATA_OFFSET   7u
#define REFEREE_MAX_FRAME_LEN 160u

typedef enum
{
    REFEREE_CMD_GAME_STATUS    = 0x0001u,
    REFEREE_CMD_ROBOT_STATUS   = 0x0201u,
    REFEREE_CMD_POWER_HEAT     = 0x0202u,
    REFEREE_CMD_ROBOT_POS      = 0x0203u,
    REFEREE_CMD_ROBOT_BUFF     = 0x0204u,
    REFEREE_CMD_ROBOT_HURT     = 0x0206u,
    REFEREE_CMD_SHOOT_DATA     = 0x0207u,
    REFEREE_CMD_PROJECTILE     = 0x0208u,
    REFEREE_CMD_RFID_STATUS    = 0x0209u,
    REFEREE_CMD_INTERACTIVE    = 0x0301u,
    REFEREE_CMD_CUSTOM_CTRL    = 0x0302u,
    REFEREE_CMD_VTM_REMOTE     = 0x0304u
} referee_cmd_id_t;

#pragma pack(push, 1)

/* 0x0001 比赛状态数据（11 字节）。 */
typedef struct
{
    uint8_t game_type_and_progress;
    uint16_t stage_remain_time_s;
    uint64_t sync_timestamp;
} referee_game_status_t;

/* 0x0201 机器人性能体系数据（13 字节）。 */
typedef struct
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t shooter_cooling_value;
    uint16_t shooter_heat_limit;
    uint16_t chassis_power_limit_w;
    uint8_t power_output_bits; /* bit0:gimbal, bit1:chassis, bit2:shooter */
} referee_robot_status_t;

/* 0x0202 实时底盘缓冲能量和射击热量数据（RM2024 为 16B，RM2025/2026 取消第 2 路 17mm 热量后为 14B）。 */
typedef struct
{
    uint16_t chassis_voltage_mv;
    uint16_t chassis_current_ma;
    float chassis_power_w;
    uint16_t buffer_energy_j;
    uint16_t shooter_17mm_1_heat;
    uint16_t shooter_17mm_2_heat;
    uint16_t shooter_42mm_heat;
} referee_power_heat_t;

/* 0x0203 机器人位置数据（RM2025/2026 为 12B，RM2024 含 4B 保留为 16B）。 */
typedef struct
{
    float x_m;
    float y_m;
    float angle_deg;
    float reserved;
} referee_robot_pos_t;

/* 0x0206 伤害状态数据（1 字节）。 */
typedef struct
{
    uint8_t armor_and_type;
} referee_hurt_t;

/* 0x0207 实时射击数据（7 字节）。 */
typedef struct
{
    uint8_t bullet_type;
    uint8_t shooter_id;
    uint8_t launching_freq_hz;
    float initial_speed_m_s;
} referee_shoot_t;

/* 0x0208 允许发弹量数据（RM2025/2026 为 8B，RM2024 前 6B 兼容）。 */
typedef struct
{
    uint16_t allowance_17mm;
    uint16_t allowance_42mm;
    uint16_t remaining_gold;
    uint16_t allowance_17mm_store;
} referee_projectile_t;

/* 0x0204 机器人增益与剩余能量数据（RM2025/2026 为 8B，RM2024 6B 兼容）。 */
typedef struct
{
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
    uint8_t remaining_energy_bits;
} referee_buff_t;

/* 0x0209 机器人 RFID 状态（RM2025/2026 含扩展高字节为 5B，兼容 4B）。 */
typedef struct
{
    uint32_t rfid_bits;
    uint8_t rfid_bits_ext;
} referee_rfid_t;

/* 0x0302 自定义控制器交互数据（30 字节）。 */
typedef struct
{
    uint8_t data[30];
} referee_custom_ctrl_t;

/* 0x0304 图传链路键鼠控制数据（12 字节）。 */
typedef struct
{
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    int8_t left_button;
    int8_t right_button;
    uint16_t key_bits;
    uint16_t reserved;
} referee_vtm_remote_t;

#pragma pack(pop)

/* 可选扩展帧回调：所有通过 CRC16 的合法帧均会通知，便于兵种按需处理自定义交互帧。 */
typedef void (*referee_frame_cb_t)(uint16_t cmd_id, const uint8_t *payload,
                                   uint16_t payload_len, void *ctx);

typedef struct
{
    referee_game_status_t game_status;
    referee_robot_status_t robot_status;
    referee_power_heat_t power_heat;
    referee_robot_pos_t robot_pos;
    referee_hurt_t hurt;
    referee_shoot_t shoot;
    referee_projectile_t projectile;
    referee_buff_t buff;
    referee_rfid_t rfid;
    referee_custom_ctrl_t custom_ctrl;
    referee_vtm_remote_t vtm_remote;
    uint32_t robot_status_seq;
    uint32_t power_heat_seq;
    uint32_t custom_ctrl_seq;
    uint32_t vtm_remote_seq;
    uint32_t rx_frame_count;
    uint32_t last_rx_ms;
    bool online;
} referee_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
    referee_frame_cb_t frame_cb;
    void *ctx;
} referee_cfg_t;

typedef struct
{
    referee_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    referee_state_t state;
    uint8_t rx_buf[REFEREE_MAX_FRAME_LEN];
    uint16_t rx_len;
    bool initialized;
} referee_t;

/* 打开串口并自动覆写为 115200 bps 8N1，启动 DMA 空闲接收。 */
bsp_status_t referee_init(referee_t *dev, const referee_cfg_t *cfg);

/* 流式喂入字节流并解包，返回本次成功校验并解析的合法帧数量。 */
uint16_t referee_feed_bytes(referee_t *dev, const uint8_t *data, size_t len, uint32_t now_ms);

/* 原子读取最新一致裁判状态快照。 */
void referee_get_state(const referee_t *dev, referee_state_t *out);

/* 通过裁判串口发送已组包数据（供自定义 UI 调度器或车间通信使用）。 */
bsp_status_t referee_send_raw(referee_t *dev, const uint8_t *data, uint16_t len,
                              bsp_uart_tx_mode_t mode);

/* 打包 0x0301 机器人交互完整帧（含 SOF/CRC8/6B 交互头/载荷/CRC16），返回总帧长，失败返回 0。 */
uint16_t referee_pack_interactive(uint8_t seq, uint16_t sub_cmd_id,
                                  uint16_t sender_id, uint16_t receiver_id,
                                  const uint8_t *payload, uint16_t payload_len,
                                  uint8_t *out_buf, size_t out_cap);

/* 打包哨兵自主决策 0x0120 交互帧（receiver_id 固定 0x8080）。 */
uint16_t referee_pack_sentry_decision(uint8_t seq, uint16_t sender_id, uint32_t decision_bits,
                                      uint8_t *out_buf, size_t out_cap);


#ifdef __cplusplus
}
#endif

#endif
