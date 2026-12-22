/**
 * @file supercap.h
 * @brief RM2025 功控板超级电容 CAN 收发驱动（默认主控发 0x061，超电回 0x051）。
 */

#ifndef SUPERCAP_H
#define SUPERCAP_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SUPERCAP_DEFAULT_TX_ID   0x061u
#define SUPERCAP_DEFAULT_RX_ID   0x051u
#define SUPERCAP_ENERGY_FULL_RAW 250.0f

typedef enum
{
    SUPERCAP_ERR_NONE = 0u,
    SUPERCAP_ERR_RECOVER_AUTO = 1u,
    SUPERCAP_ERR_RECOVER_MANUAL = 2u,
    SUPERCAP_ERR_UNRECOVERABLE = 3u
} supercap_err_level_t;

typedef enum
{
    SUPERCAP_LIMIT_REFEREE_POWER = 0u,
    SUPERCAP_LIMIT_CAP_VOLT_MAX = 1u,
    SUPERCAP_LIMIT_CAP_VOLT_NORMAL = 2u,
    SUPERCAP_LIMIT_CURRENT = 3u
} supercap_limit_factor_t;

#pragma pack(push, 1)

/* 超电 -> 主控（8 字节小端）。 */
typedef struct
{
    uint8_t status_code;
    float chassis_power_w;
    uint16_t chassis_power_limit_w;
    uint8_t cap_energy_raw;
} supercap_rx_frame_t;

/* 主控 -> 超电（8 字节小端）。 */
typedef struct
{
    uint8_t enable_dcdc : 1;
    uint8_t system_restart : 1;
    uint8_t resv0 : 3;
    uint8_t clear_error : 1;
    uint8_t enable_active_charge_limit : 1;
    uint8_t use_new_feedback : 1;
    uint16_t referee_power_limit_w;
    uint16_t referee_energy_buffer_j;
    uint8_t active_charge_limit_ratio;
    int16_t resv2;
} supercap_tx_frame_t;

#pragma pack(pop)

#ifdef __cplusplus
#define JF_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define JF_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

JF_STATIC_ASSERT(sizeof(supercap_rx_frame_t) == 8u, "supercap_rx_frame_t 必须为 8 字节");
JF_STATIC_ASSERT(sizeof(supercap_tx_frame_t) == 8u, "supercap_tx_frame_t 必须为 8 字节");

typedef struct
{
    bool output_enabled;
    bool new_format;
    supercap_limit_factor_t limit_factor;
    supercap_err_level_t err_level;
    float chassis_power_w;
    uint16_t chassis_power_limit_w;
    float energy_ratio; /* cap_energy_raw / 250.0，满电约 1.0 */
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} supercap_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint16_t tx_id;
    uint16_t rx_id;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} supercap_cfg_t;

typedef struct
{
    supercap_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    supercap_state_t state;
    bool initialized;
} supercap_t;

bsp_status_t supercap_init(supercap_t *dev, const supercap_cfg_t *cfg);
bool supercap_parse_frame(supercap_state_t *out, const uint8_t data[8], uint32_t now_ms);
void supercap_get_state(const supercap_t *dev, supercap_state_t *out);
bsp_status_t supercap_send_ctrl(supercap_t *dev, const supercap_tx_frame_t *ctrl);

/* XRobot 超电 CAN 协议变体状态解析（同 ID 0x051：u8 limit + u16 offset_chassis + u16 offset_ref + u16 out_max_w + u8 cap_pct；偏移功率编码为 (raw - 16384) / 64）。 */
typedef struct
{
    uint8_t power_limit_w;
    float chassis_power_w;
    float referee_power_w;
    float output_max_w;
    float cap_ratio; /* [0.0 .. 1.0] */
} supercap_xrobot_state_t;

bool supercap_parse_xrobot_frame(const uint8_t data[8], supercap_xrobot_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
