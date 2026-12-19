/**
 * @file dm_imu.c
 * @brief 达妙 DM-IMU-L1 CAN 主动模式帧解码、配对一致性检查与状态快照实现。
 */

#include "dm_imu.h"
#include "bsp_dwt.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DM_IMU_LOCK()   taskENTER_CRITICAL()
#define DM_IMU_UNLOCK() taskEXIT_CRITICAL()
#else
#define DM_IMU_LOCK()   ((void)0)
#define DM_IMU_UNLOCK() ((void)0)
#endif

static uint16_t dm_imu_le16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[1] << 8) | p[0]);
}

static uint32_t dm_imu_u32_diff(uint32_t a, uint32_t b)
{
    const uint32_t d1 = (uint32_t)(a - b);
    const uint32_t d2 = (uint32_t)(b - a);
    return (d1 <= d2) ? d1 : d2;
}

static uint32_t dm_imu_u32_earlier(uint32_t a, uint32_t b)
{
    return ((uint32_t)(b - a) <= 0x7FFFFFFFu) ? a : b;
}

static void dm_imu_update_pair(dm_imu_t *dev)
{
    if (!dev->state.gyro_valid || !dev->state.euler_valid)
    {
        dev->state.valid = false;
        return;
    }

    const uint32_t skew = dm_imu_u32_diff(dev->state.gyro_rx_ms, dev->state.euler_rx_ms);
    if (dev->cfg.max_skew_ms > 0u && skew > dev->cfg.max_skew_ms)
    {
        dev->state.valid = false;
        return;
    }

    dev->state.last_rx_ms = dm_imu_u32_earlier(dev->state.gyro_rx_ms, dev->state.euler_rx_ms);
    dev->state.valid = true;
}

/* CAN 接收中断上下文执行，禁止阻塞；仅在配对有效时喂狗，防止单路欧拉角刷新过期角速度。 */
static void dm_imu_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    dm_imu_t *dev = (dm_imu_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len != 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (dm_imu_parse_frame(dev, frame->data, now_ms) != DM_IMU_FRAME_NONE &&
        dev->state.valid && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

float dm_imu_uint16_to_float(uint16_t raw, float min_val, float max_val)
{
    return (float)raw * (max_val - min_val) / 65535.0f + min_val;
}

uint16_t dm_imu_float_to_uint16(float value, float min_val, float max_val)
{
    if (!isfinite(value) || !isfinite(min_val) || !isfinite(max_val) ||
        max_val <= min_val || value <= min_val)
        return 0u;
    if (value >= max_val)
        return 65535u;
    return (uint16_t)((value - min_val) * 65535.0f / (max_val - min_val));
}

bsp_status_t dm_imu_init(dm_imu_t *dev, const dm_imu_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX ||
        cfg->tx_id > 0x7FFu || cfg->rx_id > 0x7FFu)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {
            .timeout_ms = cfg->daemon_timeout_ms,
            .init_grace_ms = 0u,
            .group = cfg->daemon_group,
            .repeat_offline_cb = false,
            .offline_cb = NULL,
            .ctx = NULL,
        };
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_can_dev_cfg_t can_cfg = {
        .bus = dev->cfg.bus,
        .tx_id = dev->cfg.tx_id,
        .rx_id = dev->cfg.rx_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = dm_imu_can_rx_cb,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&can_cfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

dm_imu_frame_t dm_imu_parse_frame(dm_imu_t *dev, const uint8_t data[8], uint32_t now_ms)
{
    if (dev == NULL || data == NULL)
        return DM_IMU_FRAME_NONE;

    if (data[0] == DM_IMU_TYPE_GYRO)
    {
        /* 帧内顺序为 {gx, gy, gz}，量程 ±34.88 rad/s。 */
        dev->state.gyro_rad_s[0] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 2u), -DM_IMU_GYRO_MAX_RAD_S, DM_IMU_GYRO_MAX_RAD_S);
        dev->state.gyro_rad_s[1] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 4u), -DM_IMU_GYRO_MAX_RAD_S, DM_IMU_GYRO_MAX_RAD_S);
        dev->state.gyro_rad_s[2] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 6u), -DM_IMU_GYRO_MAX_RAD_S, DM_IMU_GYRO_MAX_RAD_S);
        dev->state.gyro_rx_ms = now_ms;
        dev->state.gyro_rx_count++;
        dev->state.rx_count++;
        dev->state.gyro_valid = true;
        dm_imu_update_pair(dev);
        return DM_IMU_FRAME_GYRO;
    }

    if (data[0] == DM_IMU_TYPE_EULER)
    {
        /* 帧内顺序为 {pitch, yaw, roll}（单位 deg），转 rad 后按统一 {roll, pitch, yaw} 存放。 */
        dev->state.euler_rad[1] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 2u), -DM_IMU_PITCH_MAX_DEG, DM_IMU_PITCH_MAX_DEG) * MATH_DEG_TO_RAD;
        dev->state.euler_rad[2] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 4u), -DM_IMU_YAW_MAX_DEG, DM_IMU_YAW_MAX_DEG) * MATH_DEG_TO_RAD;
        dev->state.euler_rad[0] = dm_imu_uint16_to_float(
            dm_imu_le16(data + 6u), -DM_IMU_ROLL_MAX_DEG, DM_IMU_ROLL_MAX_DEG) * MATH_DEG_TO_RAD;
        dev->state.euler_rx_ms = now_ms;
        dev->state.euler_rx_count++;
        dev->state.rx_count++;
        dev->state.euler_valid = true;
        dm_imu_update_pair(dev);
        return DM_IMU_FRAME_EULER;
    }

    return DM_IMU_FRAME_NONE;
}

void dm_imu_get_state(const dm_imu_t *dev, dm_imu_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    DM_IMU_LOCK();
    *out = dev->state;
    DM_IMU_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
