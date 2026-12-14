/**
 * @file lpms.c
 * @brief LPMS LPBUS 帧流式同步、16 位累加和校验与 float32 传感数据解包实现。
 */

#include "lpms.h"
#include "bsp_dwt.h"
#include <math.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define LPMS_LOCK()   taskENTER_CRITICAL()
#define LPMS_UNLOCK() taskEXIT_CRITICAL()
#else
#define LPMS_LOCK()   ((void)0)
#define LPMS_UNLOCK() ((void)0)
#endif

#define LPMS_GRAVITY    9.80665f
#define LPMS_DEG_TO_RAD 0.01745329251994329577f

static uint16_t lpms_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static float lpms_f32_le(const uint8_t *p)
{
    float v = 0.0f;
    memcpy(&v, p, sizeof(v));
    return v;
}

static uint16_t lpms_checksum(const uint8_t *frame, uint16_t payload_len)
{
    uint16_t sum = 0u;
    for (uint16_t i = 1u; i < (uint16_t)(payload_len + LPMS_HEADER_LEN); ++i)
        sum = (uint16_t)(sum + frame[i]);
    return sum;
}

uint16_t lpms_build_packet(uint16_t device_id, uint16_t cmd, const uint8_t *payload,
                           uint16_t payload_len, uint8_t *out, size_t out_cap)
{
    const size_t total = (size_t)payload_len + LPMS_OVERHEAD_LEN;
    if (out == NULL || total > LPMS_MAX_FRAME_LEN || out_cap < total ||
        (payload_len > 0u && payload == NULL))
        return 0u;

    out[0] = LPMS_SYNC_BYTE;
    out[1] = (uint8_t)(device_id & 0xFFu);
    out[2] = (uint8_t)(device_id >> 8);
    out[3] = (uint8_t)(cmd & 0xFFu);
    out[4] = (uint8_t)(cmd >> 8);
    out[5] = (uint8_t)(payload_len & 0xFFu);
    out[6] = (uint8_t)(payload_len >> 8);
    if (payload_len > 0u)
        memcpy(out + 7u, payload, payload_len);

    const uint16_t sum = lpms_checksum(out, payload_len);
    out[7u + payload_len] = (uint8_t)(sum & 0xFFu);
    out[8u + payload_len] = (uint8_t)(sum >> 8);
    out[9u + payload_len] = LPMS_TAIL_0;
    out[10u + payload_len] = LPMS_TAIL_1;
    return (uint16_t)total;
}

/* 解析标准 40 字节 float32 载荷：[timestamp(4), acc(12), gyro(12), euler(12)]。 */
static bool lpms_parse_data(lpms_t *dev, const uint8_t *payload, uint16_t len, uint32_t now_ms)
{
    if (len < 40u)
        return false;

    uint32_t ts = 0u;
    memcpy(&ts, payload, 4u);

    const float scale_ang = dev->cfg.angles_in_rad ? 1.0f : LPMS_DEG_TO_RAD;
    const float ax = lpms_f32_le(payload + 4u) * LPMS_GRAVITY;
    const float ay = lpms_f32_le(payload + 8u) * LPMS_GRAVITY;
    const float az = lpms_f32_le(payload + 12u) * LPMS_GRAVITY;
    const float gx = lpms_f32_le(payload + 16u) * scale_ang;
    const float gy = lpms_f32_le(payload + 20u) * scale_ang;
    const float gz = lpms_f32_le(payload + 24u) * scale_ang;
    const float roll = lpms_f32_le(payload + 28u) * scale_ang;
    const float pitch = lpms_f32_le(payload + 32u) * scale_ang;
    const float yaw = lpms_f32_le(payload + 36u) * scale_ang;

    if (!isfinite(ax + ay + az + gx + gy + gz + roll + pitch + yaw))
        return false;

    dev->state.imu_time_ms = ts;
    dev->state.accel_m_s2[0] = ax;
    dev->state.accel_m_s2[1] = ay;
    dev->state.accel_m_s2[2] = az;
    dev->state.gyro_rad_s[0] = gx;
    dev->state.gyro_rad_s[1] = gy;
    dev->state.gyro_rad_s[2] = gz;
    dev->state.euler_rad[0] = roll;
    dev->state.euler_rad[1] = pitch;
    dev->state.euler_rad[2] = yaw;
    dev->state.rx_count++;
    dev->state.last_rx_ms = now_ms;
    dev->state.valid = true;
    return true;
}

uint16_t lpms_feed_bytes(lpms_t *dev, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t valid_frames = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len == 0u && data[i] != LPMS_SYNC_BYTE)
            continue;
        if (dev->rx_len >= LPMS_MAX_FRAME_LEN)
            dev->rx_len = 0u;
        dev->rx_buf[dev->rx_len++] = data[i];

        while (dev->rx_len >= LPMS_HEADER_LEN)
        {
            const uint16_t payload_len = lpms_u16_le(dev->rx_buf + 5u);
            const uint32_t total = (uint32_t)payload_len + LPMS_OVERHEAD_LEN;
            uint16_t consumed = 1u;

            if (dev->rx_buf[0] == LPMS_SYNC_BYTE && total <= LPMS_MAX_FRAME_LEN)
            {
                if (dev->rx_len < total)
                    break;

                const uint16_t rx_sum = lpms_u16_le(dev->rx_buf + 7u + payload_len);
                const uint16_t calc_sum = lpms_checksum(dev->rx_buf, payload_len);
                if (rx_sum == calc_sum &&
                    dev->rx_buf[9u + payload_len] == LPMS_TAIL_0 &&
                    dev->rx_buf[10u + payload_len] == LPMS_TAIL_1)
                {
                    const uint16_t id = lpms_u16_le(dev->rx_buf + 1u);
                    const uint16_t cmd = lpms_u16_le(dev->rx_buf + 3u);
                    if ((dev->cfg.device_id == 0u || dev->cfg.device_id == id) &&
                        cmd == LPMS_CMD_GET_DATA &&
                        lpms_parse_data(dev, dev->rx_buf + 7u, payload_len, now_ms))
                    {
                        valid_frames++;
                    }
                    consumed = (uint16_t)total;
                }
            }

            dev->rx_len = (uint16_t)(dev->rx_len - consumed);
            if (dev->rx_len > 0u)
                memmove(dev->rx_buf, dev->rx_buf + consumed, dev->rx_len);

            while (dev->rx_len > 0u && dev->rx_buf[0] != LPMS_SYNC_BYTE)
            {
                dev->rx_len--;
                if (dev->rx_len > 0u)
                    memmove(dev->rx_buf, dev->rx_buf + 1u, dev->rx_len);
            }
        }
    }
    return valid_frames;
}

static void lpms_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    lpms_t *dev = (lpms_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (lpms_feed_bytes(dev, data, len, now_ms) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t lpms_init(lpms_t *dev, const lpms_cfg_t *cfg)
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
        .rx_cb = lpms_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void lpms_get_state(const lpms_t *dev, lpms_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    LPMS_LOCK();
    *out = dev->state;
    LPMS_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}
