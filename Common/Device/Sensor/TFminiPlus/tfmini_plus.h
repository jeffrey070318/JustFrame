/**
 * @file tfmini_plus.h
 * @brief 北醒 TFmini Plus I2C 单点激光测距驱动（9 字节标准 mm 帧，基于 bsp_i2c，仅任务上下文调用）。
 */

#ifndef TFMINI_PLUS_H
#define TFMINI_PLUS_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* TFmini Plus 默认 7 位 I2C 地址、超时（ms）与标准 9 字节 mm 帧常量 */
#define TFMINI_PLUS_DEFAULT_ADDR       0x10u
#define TFMINI_PLUS_DEFAULT_TIMEOUT_MS 20u
#define TFMINI_PLUS_FRAME_LEN          9u
#define TFMINI_PLUS_FRAME_HEADER       0x59u
#define TFMINI_PLUS_MIN_STRENGTH       100u
#define TFMINI_PLUS_OVEREXPOSURE       65535u

typedef struct
{
    uint16_t dist_mm;      /* 测距结果，单位 mm，仅 valid 为 true 时可信 */
    uint16_t strength;     /* 信号强度原始值，低于 100 或等于 65535 不可信 */
    float temp_c;          /* 芯片内部温度，单位摄氏度 */
    uint32_t rx_count;
    uint32_t last_rx_ms;   /* 最近一次帧校验通过时刻，单位 ms */
    bool valid;            /* 帧校验通过且信号强度与距离均有效 */
    bool online;           /* 启用 daemon 时由心跳决定，否则等同于 valid */
} tfmini_plus_state_t;

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit;      /* 0 表示默认 0x10，有效范围 0x08..0x77 */
    uint32_t timeout_ms;        /* 0 表示默认 TFMINI_PLUS_DEFAULT_TIMEOUT_MS */
    uint32_t daemon_timeout_ms; /* 0 表示不启用 daemon 监控 */
    daemon_group_t daemon_group;
} tfmini_plus_cfg_t;

typedef struct
{
    tfmini_plus_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    daemon_dev_t *daemon;
    tfmini_plus_state_t state;
    uint8_t rx_buf[TFMINI_PLUS_FRAME_LEN];
    bool initialized;
} tfmini_plus_t;

/* 打开阻塞式 I2C 并按需注册 daemon 心跳实例。 */
bsp_status_t tfmini_plus_init(tfmini_plus_t *dev, const tfmini_plus_cfg_t *cfg);

/* 纯协议解码：校验 0x59 0x59 帧头与前 8 字节累加和低 8 位，合法时写入输出并返回 true。 */
bool tfmini_plus_parse_frame(const uint8_t raw[TFMINI_PLUS_FRAME_LEN], uint16_t *dist_mm,
                             uint16_t *strength, float *temp_c);

/* 阻塞读取一帧测距数据并更新状态；禁止在中断或高频平衡环调用，共享总线须外部互斥。 */
bsp_status_t tfmini_plus_poll(tfmini_plus_t *dev);

/* 读取最新状态快照（含 daemon 在线判定）。 */
void tfmini_plus_get_state(const tfmini_plus_t *dev, tfmini_plus_state_t *out);

/* 返回最近有效测距值（单位 mm）；未初始化或无效时返回 -1.0f。 */
float tfmini_plus_get_distance_mm(const tfmini_plus_t *dev);


#ifdef __cplusplus
}
#endif

#endif
