/**
 * @file bsp_encoder.h
 * @brief 平台无关硬件定时器正交编码器接口，自动处理 16 位计数器回绕并输出差分增量与累计脉冲。
 */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct bsp_encoder_dev bsp_encoder_dev_t;

/* timer_id 为物理定时器序号（如 2 表示 TIM2）；invert 为 true 时对计数方向取反。 */
typedef struct
{
    uint8_t timer_id;
    bool invert;
} bsp_encoder_cfg_t;

/* 打开并启动硬件正交编码器模式；对应定时器不可用时返回 NULL。 */
bsp_encoder_dev_t *bsp_encoder_open(const bsp_encoder_cfg_t *cfg);

/* 读取距上次调用以来的有符号脉冲增量（自动处理 16 位溢出）并累加至内部总量。 */
bsp_status_t bsp_encoder_read_delta(bsp_encoder_dev_t *dev, int32_t *delta_out);

/* 读取当前累计总脉冲数（会先采样一次最新增量）。 */
bsp_status_t bsp_encoder_read_total(bsp_encoder_dev_t *dev, int64_t *total_out);

/* 清零累计脉冲数并同步当前硬件计数基准。 */
bsp_status_t bsp_encoder_reset(bsp_encoder_dev_t *dev);


#ifdef __cplusplus
}
#endif

#endif
