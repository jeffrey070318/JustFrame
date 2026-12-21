/**
 * @file hipnuc.c
 * @brief 超核 HI91 惯导流式同步、CRC16 校验与 SI 物理量解码实现。
 */

#include "hipnuc.h"
#include "bsp_dwt.h"
#include <math.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define HIPNUC_LOCK()   taskENTER_CRITICAL()
#define HIPNUC_UNLOCK() taskEXIT_CRITICAL()
#else
#define HIPNUC_LOCK()   ((void)0)
#define HIPNUC_UNLOCK() ((void)0)
#endif

#define HIPNUC_GRAVITY    9.80665f
#define HIPNUC_DEG_TO_RAD 0.01745329251994329577f

static float read_f32_le(const uint8_t *p)
{
    float v = 0.0f;
    memcpy(&v, p, sizeof(v));
    return v;
}

static uint32_t read_u32_le(const uint8_t *p)
{
    uint32_t v = 0u;
    memcpy(&v, p, sizeof(v));
    return v;
}

static uint16_t crc16_update(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0u; bit < 8u; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) != 0u ? 0x1021u : 0u));
    }
    return crc;
}

uint16_t hipnuc_crc16(const uint8_t *hdr4, const uint8_t *payload, uint16_t payload_len)
{
    uint16_t crc = 0x0000u;
    if (hdr4 != NULL)
        crc = crc16_update(crc, hdr4, 4u);
    if (payload != NULL && payload_len > 0u)
        crc = crc16_update(crc, payload, payload_len);
    return crc;
}

static bool hipnuc_parse_hi91(hipnuc_state_t *out, const uint8_t *payload,
                              uint16_t payload_len, uint32_t now_ms)
{
    if (payload_len < HIPNUC_HI91_LEN || payload[0] != HIPNUC_TAG_HI91)
        return false;

    const float ax = read_f32_le(payload + 12u) * HIPNUC_GRAVITY;
    const float ay = read_f32_le(payload + 16u) * HIPNUC_GRAVITY;
    const float az = read_f32_le(payload + 20u) * HIPNUC_GRAVITY;
    const float gx = read_f32_le(payload + 24u) * HIPNUC_DEG_TO_RAD;
    const float gy = read_f32_le(payload + 28u) * HIPNUC_DEG_TO_RAD;
    const float gz = read_f32_le(payload + 32u) * HIPNUC_DEG_TO_RAD;
    const float roll = read_f32_le(payload + 48u) * HIPNUC_DEG_TO_RAD;
    const float pitch = read_f32_le(payload + 52u) * HIPNUC_DEG_TO_RAD;
    const float yaw = read_f32_le(payload + 56u) * HIPNUC_DEG_TO_RAD;

    if (!isfinite(ax + ay + az + gx + gy + gz + roll + pitch + yaw))
        return false;

    out->temp_c = (float)(int8_t)payload[3];
    out->imu_time_ms = read_u32_le(payload + 8u);
    out->accel_m_s2[0] = ax;
    out->accel_m_s2[1] = ay;
    out->accel_m_s2[2] = az;
    out->gyro_rad_s[0] = gx;
    out->gyro_rad_s[1] = gy;
    out->gyro_rad_s[2] = gz;
    out->euler_rad[0] = roll;
    out->euler_rad[1] = pitch;
    out->euler_rad[2] = yaw;
    out->quat[0] = read_f32_le(payload + 60u);
    out->quat[1] = read_f32_le(payload + 64u);
    out->quat[2] = read_f32_le(payload + 68u);
    out->quat[3] = read_f32_le(payload + 72u);
    out->rx_count++;
    out->last_rx_ms = now_ms;
    out->valid = true;
    return true;
}

uint16_t hipnuc_feed_bytes(hipnuc_t *dev, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t valid_frames = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len >= HIPNUC_MAX_FRAME_LEN)
            dev->rx_len = 0u;
        dev->rx_buf[dev->rx_len++] = data[i];

        while (dev->rx_len > 0u &&
               (dev->rx_buf[0] != HIPNUC_SYNC_0 ||
                (dev->rx_len >= 2u && dev->rx_buf[1] != HIPNUC_SYNC_1)))
        {
            dev->rx_len--;
            if (dev->rx_len > 0u)
                memmove(dev->rx_buf, dev->rx_buf + 1u, dev->rx_len);
        }

        if (dev->rx_len < HIPNUC_HEADER_LEN)
            continue;

        const uint16_t payload_len = (uint16_t)dev->rx_buf[2] | ((uint16_t)dev->rx_buf[3] << 8);
        const uint32_t total_len = (uint32_t)HIPNUC_HEADER_LEN + payload_len;
        if (total_len > HIPNUC_MAX_FRAME_LEN)
        {
            dev->rx_len--;
            memmove(dev->rx_buf, dev->rx_buf + 1u, dev->rx_len);
            continue;
        }
        if (dev->rx_len < total_len)
            continue;

        const uint16_t rx_crc = (uint16_t)dev->rx_buf[4] | ((uint16_t)dev->rx_buf[5] << 8);
        const uint16_t calc_crc = hipnuc_crc16(dev->rx_buf, dev->rx_buf + HIPNUC_HEADER_LEN,
                                               payload_len);
        if (rx_crc == calc_crc)
        {
            if (hipnuc_parse_hi91(&dev->state, dev->rx_buf + HIPNUC_HEADER_LEN, payload_len, now_ms))
                valid_frames++;
            dev->rx_len = (uint16_t)(dev->rx_len - total_len);
            if (dev->rx_len > 0u)
                memmove(dev->rx_buf, dev->rx_buf + total_len, dev->rx_len);
        }
        else
        {
            dev->rx_len--;
            memmove(dev->rx_buf, dev->rx_buf + 1u, dev->rx_len);
        }
    }
    return valid_frames;
}

static void hipnuc_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    hipnuc_t *dev = (hipnuc_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (hipnuc_feed_bytes(dev, data, len, now_ms) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t hipnuc_init(hipnuc_t *dev, const hipnuc_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.baudrate == 0u)
        dev->cfg.baudrate = 921600u;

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

    const bsp_uart_cfg_t ucfg = {
        .port = dev->cfg.port,
        .baudrate = dev->cfg.baudrate,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 256u,
        .rx_cb = hipnuc_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void hipnuc_get_state(const hipnuc_t *dev, hipnuc_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    HIPNUC_LOCK();
    *out = dev->state;
    HIPNUC_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}

static int16_t hipnuc_le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool hipnuc_can_parse_frame(hipnuc_state_t *state, uint32_t can_id, uint8_t node_id,
                            const uint8_t data[8], uint32_t now_ms)
{
    if (state == NULL || data == NULL || can_id < node_id)
        return false;

    const uint32_t base = can_id - node_id;
    const float deg2rad = 0.01745329251994329577f;

    if (base == 0x180u)
    {
        for (uint8_t i = 0u; i < 3u; ++i)
            state->accel_m_s2[i] = (float)hipnuc_le16(&data[i * 2u]) * 0.001f * 9.80665f;
    }
    else if (base == 0x280u)
    {
        for (uint8_t i = 0u; i < 3u; ++i)
            state->gyro_rad_s[i] = (float)hipnuc_le16(&data[i * 2u]) * 0.1f * deg2rad;
    }
    else if (base == 0x380u)
    {
        for (uint8_t i = 0u; i < 3u; ++i)
            state->euler_rad[i] = (float)hipnuc_le16(&data[i * 2u]) * 0.01f * deg2rad;
    }
    else if (base == 0x480u)
    {
        for (uint8_t i = 0u; i < 4u; ++i)
            state->quat[i] = (float)hipnuc_le16(&data[i * 2u]) * 0.0001f;
    }
    else
    {
        return false;
    }

    state->rx_count += 1u;
    state->last_rx_ms = now_ms;
    state->valid = true;
    return true;
}
