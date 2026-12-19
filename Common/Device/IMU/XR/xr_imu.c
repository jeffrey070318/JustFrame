/**
 * @file xr_imu.c
 * @brief XRobot IMU 经典 CAN 21 bit 位流解包、配对一致性检查与状态快照实现。
 */

#include "xr_imu.h"
#include "bitstream.h"
#include "bsp_dwt.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define XR_IMU_LOCK()   taskENTER_CRITICAL()
#define XR_IMU_UNLOCK() taskEXIT_CRITICAL()
#else
#define XR_IMU_LOCK()   ((void)0)
#define XR_IMU_UNLOCK() ((void)0)
#endif

#define XR_IMU_ENC21_MAX ((1u << 21) - 1u)

/* 三路 21 bit 连续排布于 64 bit 小端整数（bit 0..20、21..41、42..62），按位拆包屏蔽编译器位域布局差异。 */
static void xr_imu_unpack3(const uint8_t data[8], uint32_t field[3])
{
    const uint64_t packed = bitstream_bytes_to_u64(data);
    field[0] = (uint32_t)(packed & XR_IMU_ENC21_MAX);
    field[1] = (uint32_t)((packed >> 21) & XR_IMU_ENC21_MAX);
    field[2] = (uint32_t)((packed >> 42) & XR_IMU_ENC21_MAX);
}

static float xr_imu_decode21(uint32_t encoded, float min_val, float max_val)
{
    const float norm = (float)(encoded & XR_IMU_ENC21_MAX) / (float)XR_IMU_ENC21_MAX;
    return min_val + norm * (max_val - min_val);
}

static uint32_t xr_imu_u32_diff(uint32_t a, uint32_t b)
{
    const uint32_t d1 = (uint32_t)(a - b);
    const uint32_t d2 = (uint32_t)(b - a);
    return (d1 <= d2) ? d1 : d2;
}

static uint32_t xr_imu_u32_earlier(uint32_t a, uint32_t b)
{
    return ((uint32_t)(b - a) <= 0x7FFFFFFFu) ? a : b;
}

static void xr_imu_update_pair(xr_imu_t *dev)
{
    if (!dev->state.gyro_valid || !dev->state.euler_valid)
    {
        dev->state.valid = false;
        return;
    }

    const uint32_t skew = xr_imu_u32_diff(dev->state.gyro_rx_ms, dev->state.euler_rx_ms);
    if (dev->cfg.max_skew_ms > 0u && skew > dev->cfg.max_skew_ms)
    {
        dev->state.valid = false;
        return;
    }

    dev->state.last_rx_ms = xr_imu_u32_earlier(dev->state.gyro_rx_ms, dev->state.euler_rx_ms);
    dev->state.valid = true;
}

/* CAN 接收中断上下文执行，禁止阻塞；仅在配对有效时喂狗，防止单路欧拉角刷新过期角速度。 */
static void xr_imu_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    xr_imu_t *dev = (xr_imu_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len != 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (xr_imu_parse_frame(dev, frame->id, frame->data, now_ms) != XR_IMU_FRAME_NONE &&
        dev->state.valid && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

void xr_imu_encode_frame3(const float value[3], float min_val, float max_val, uint8_t out_data[8])
{
    if (value == NULL || out_data == NULL || !isfinite(min_val) || !isfinite(max_val) ||
        max_val <= min_val)
        return;

    const float inv_span = 1.0f / (max_val - min_val);
    uint64_t packed = 0u;
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        float norm = isfinite(value[i]) ? ((value[i] - min_val) * inv_span) : 0.0f;
        if (norm < 0.0f)
            norm = 0.0f;
        if (norm > 1.0f)
            norm = 1.0f;
        const uint64_t encoded =
            (uint64_t)(norm * (float)XR_IMU_ENC21_MAX + 0.5f) & (uint64_t)XR_IMU_ENC21_MAX;
        packed |= encoded << (21u * i);
    }
    bitstream_u64_to_bytes(packed, out_data);
}

bsp_status_t xr_imu_init(xr_imu_t *dev, const xr_imu_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX ||
        cfg->gyro_id > 0x7FFu || cfg->euler_id > 0x7FFu)
        return BSP_ERR_INVALID_ARG;

    const uint16_t gyro_id = (cfg->gyro_id != 0u) ? cfg->gyro_id : XR_IMU_DEFAULT_GYRO_ID;
    const uint16_t euler_id = (cfg->euler_id != 0u) ? cfg->euler_id : XR_IMU_DEFAULT_EULER_ID;
    if (gyro_id == euler_id)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->cfg.gyro_id = gyro_id;
    dev->cfg.euler_id = euler_id;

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

    const bsp_can_dev_cfg_t gyro_cfg = {
        .bus = dev->cfg.bus,
        .tx_id = 0u,
        .rx_id = dev->cfg.gyro_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = xr_imu_can_rx_cb,
        .ctx = dev,
    };
    dev->gyro_can = bsp_can_register(&gyro_cfg);
    if (dev->gyro_can == NULL)
        return BSP_ERR_IO;

    const bsp_can_dev_cfg_t euler_cfg = {
        .bus = dev->cfg.bus,
        .tx_id = 0u,
        .rx_id = dev->cfg.euler_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = xr_imu_can_rx_cb,
        .ctx = dev,
    };
    dev->euler_can = bsp_can_register(&euler_cfg);
    if (dev->euler_can == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

xr_imu_frame_t xr_imu_parse_frame(xr_imu_t *dev, uint32_t can_id, const uint8_t data[8],
                                  uint32_t now_ms)
{
    if (dev == NULL || data == NULL)
        return XR_IMU_FRAME_NONE;

    const uint16_t gyro_id = (dev->cfg.gyro_id != 0u) ? dev->cfg.gyro_id : XR_IMU_DEFAULT_GYRO_ID;
    const uint16_t euler_id =
        (dev->cfg.euler_id != 0u) ? dev->cfg.euler_id : XR_IMU_DEFAULT_EULER_ID;

    uint32_t field[3];
    if (can_id == gyro_id)
    {
        /* 帧内顺序为 {gx, gy, gz}，量程 ±2000 deg/s，换算为 rad/s。 */
        const float max_rad_s = XR_IMU_GYRO_MAX_DEG_S * MATH_DEG_TO_RAD;
        xr_imu_unpack3(data, field);
        dev->state.gyro_rad_s[0] = xr_imu_decode21(field[0], -max_rad_s, max_rad_s);
        dev->state.gyro_rad_s[1] = xr_imu_decode21(field[1], -max_rad_s, max_rad_s);
        dev->state.gyro_rad_s[2] = xr_imu_decode21(field[2], -max_rad_s, max_rad_s);
        dev->state.gyro_rx_ms = now_ms;
        dev->state.gyro_rx_count++;
        dev->state.rx_count++;
        dev->state.gyro_valid = true;
        xr_imu_update_pair(dev);
        return XR_IMU_FRAME_GYRO;
    }

    if (can_id == euler_id)
    {
        /* 帧内顺序为 {pitch, roll, yaw}，量程 ±pi rad，按统一 {roll, pitch, yaw} 存放。 */
        xr_imu_unpack3(data, field);
        dev->state.euler_rad[1] = xr_imu_decode21(field[0], -MATH_PI, MATH_PI);
        dev->state.euler_rad[0] = xr_imu_decode21(field[1], -MATH_PI, MATH_PI);
        dev->state.euler_rad[2] = xr_imu_decode21(field[2], -MATH_PI, MATH_PI);
        dev->state.euler_rx_ms = now_ms;
        dev->state.euler_rx_count++;
        dev->state.rx_count++;
        dev->state.euler_valid = true;
        xr_imu_update_pair(dev);
        return XR_IMU_FRAME_EULER;
    }

    return XR_IMU_FRAME_NONE;
}

void xr_imu_get_state(const xr_imu_t *dev, xr_imu_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    XR_IMU_LOCK();
    *out = dev->state;
    XR_IMU_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
