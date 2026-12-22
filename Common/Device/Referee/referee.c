/**
 * @file referee.c
 * @brief 裁判系统 0xA5 帧流式同步、CRC8/CRC16 校验与定长结构体解包实现。
 */

#include "referee.h"
#include "bsp_dwt.h"
#include "dji_crc.h"
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define REFEREE_LOCK()   taskENTER_CRITICAL()
#define REFEREE_UNLOCK() taskEXIT_CRITICAL()
#else
#define REFEREE_LOCK()   ((void)0)
#define REFEREE_UNLOCK() ((void)0)
#endif

_Static_assert(sizeof(referee_game_status_t) == 11u, "0x0001 结构体长度不符");
_Static_assert(sizeof(referee_robot_status_t) == 13u, "0x0201 结构体长度不符");
_Static_assert(sizeof(referee_power_heat_t) == 16u, "0x0202 结构体长度不符");
_Static_assert(sizeof(referee_robot_pos_t) == 16u, "0x0203 结构体长度不符");
_Static_assert(sizeof(referee_hurt_t) == 1u, "0x0206 结构体长度不符");
_Static_assert(sizeof(referee_shoot_t) == 7u, "0x0207 结构体长度不符");
_Static_assert(sizeof(referee_projectile_t) == 8u, "0x0208 结构体长度不符");
_Static_assert(sizeof(referee_buff_t) == 8u, "0x0204 结构体长度不符");
_Static_assert(sizeof(referee_rfid_t) == 5u, "0x0209 结构体长度不符");
_Static_assert(sizeof(referee_custom_ctrl_t) == 30u, "0x0302 结构体长度不符");
_Static_assert(sizeof(referee_vtm_remote_t) == 12u, "0x0304 结构体长度不符");

static void referee_dispatch_frame(referee_t *dev, const uint8_t *frame,
                                   uint16_t payload_len, uint32_t now_ms)
{
    const uint16_t cmd_id = (uint16_t)frame[5] | ((uint16_t)frame[6] << 8);
    const uint8_t *payload = frame + REFEREE_DATA_OFFSET;

    void *dst = NULL;
    uint16_t dst_size = 0u;
    uint16_t min_len = 0u;
    bool handled = false;

    switch (cmd_id)
    {
    case REFEREE_CMD_GAME_STATUS:
        dst = &dev->state.game_status;
        dst_size = (uint16_t)sizeof(dev->state.game_status);
        min_len = dst_size;
        break;
    case REFEREE_CMD_ROBOT_STATUS:
        dst = &dev->state.robot_status;
        dst_size = (uint16_t)sizeof(dev->state.robot_status);
        min_len = dst_size;
        break;
    case REFEREE_CMD_POWER_HEAT:
        /* 兼容 RM2025/2026（14B，无第 2 路 17mm 热量）与 RM2024（16B）。 */
        if (payload_len == 14u)
        {
            memset(&dev->state.power_heat, 0, sizeof(dev->state.power_heat));
            memcpy(&dev->state.power_heat, payload, 12u);
            memcpy(&dev->state.power_heat.shooter_42mm_heat, payload + 12u, 2u);
            dev->state.power_heat_seq++;
            handled = true;
        }
        else if (payload_len >= 16u)
        {
            memcpy(&dev->state.power_heat, payload, sizeof(dev->state.power_heat));
            dev->state.power_heat_seq++;
            handled = true;
        }
        break;
    case REFEREE_CMD_ROBOT_POS:
        /* RM2025/2026 为 12B（x/y/angle），RM2024 为 16B。 */
        dst = &dev->state.robot_pos;
        dst_size = (uint16_t)sizeof(dev->state.robot_pos);
        min_len = 12u;
        break;
    case REFEREE_CMD_ROBOT_HURT:
        dst = &dev->state.hurt;
        dst_size = (uint16_t)sizeof(dev->state.hurt);
        min_len = dst_size;
        break;
    case REFEREE_CMD_SHOOT_DATA:
        dst = &dev->state.shoot;
        dst_size = (uint16_t)sizeof(dev->state.shoot);
        min_len = dst_size;
        break;
    case REFEREE_CMD_PROJECTILE:
        /* RM2024 为 6B，RM2025/2026 新增储备发弹量为 8B。 */
        dst = &dev->state.projectile;
        dst_size = (uint16_t)sizeof(dev->state.projectile);
        min_len = 6u;
        break;
    case REFEREE_CMD_ROBOT_BUFF:
        /* RM2025/2026 为 8B（cooling_buff 为 u16），RM2024 为 6B（cooling_buff 为 u8）。 */
        if (payload_len == 6u)
        {
            memset(&dev->state.buff, 0, sizeof(dev->state.buff));
            dev->state.buff.recovery_buff = payload[0];
            dev->state.buff.cooling_buff = payload[1];
            dev->state.buff.defence_buff = payload[2];
            dev->state.buff.vulnerability_buff = payload[3];
            memcpy(&dev->state.buff.attack_buff, payload + 4u, 2u);
            handled = true;
        }
        else if (payload_len >= 8u)
        {
            memcpy(&dev->state.buff, payload, sizeof(dev->state.buff));
            handled = true;
        }
        break;
    case REFEREE_CMD_RFID_STATUS:
        /* RM2024 为 4B，RM2025/2026 扩展高字节为 5B。 */
        dst = &dev->state.rfid;
        dst_size = (uint16_t)sizeof(dev->state.rfid);
        min_len = 4u;
        break;
    case REFEREE_CMD_CUSTOM_CTRL:
        dst = &dev->state.custom_ctrl;
        dst_size = (uint16_t)sizeof(dev->state.custom_ctrl);
        min_len = dst_size;
        break;
    case REFEREE_CMD_VTM_REMOTE:
        dst = &dev->state.vtm_remote;
        dst_size = (uint16_t)sizeof(dev->state.vtm_remote);
        min_len = dst_size;
        break;
    default:
        break;
    }

    if (!handled && dst != NULL && payload_len >= min_len)
    {
        const uint16_t copy_len = (payload_len < dst_size) ? payload_len : dst_size;
        if (copy_len < dst_size)
            memset(dst, 0, dst_size);
        memcpy(dst, payload, copy_len);
        if (cmd_id == REFEREE_CMD_ROBOT_STATUS)
            dev->state.robot_status_seq++;
        else if (cmd_id == REFEREE_CMD_CUSTOM_CTRL)
            dev->state.custom_ctrl_seq++;
        else if (cmd_id == REFEREE_CMD_VTM_REMOTE)
            dev->state.vtm_remote_seq++;
    }

    dev->state.rx_frame_count++;
    dev->state.last_rx_ms = now_ms;

    if (dev->cfg.frame_cb != NULL)
        dev->cfg.frame_cb(cmd_id, payload, payload_len, dev->cfg.ctx);
}

uint16_t referee_feed_bytes(referee_t *dev, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (dev == NULL || data == NULL || len == 0u)
        return 0u;

    uint16_t valid_frames = 0u;

    for (size_t i = 0u; i < len; ++i)
    {
        if (dev->rx_len == 0u && data[i] != REFEREE_SOF)
            continue;
        if (dev->rx_len >= REFEREE_MAX_FRAME_LEN)
            dev->rx_len = 0u;

        dev->rx_buf[dev->rx_len++] = data[i];

        while (dev->rx_len >= REFEREE_HEADER_LEN)
        {
            uint8_t *frame = dev->rx_buf;
            const uint16_t payload_len = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
            const uint32_t total_len = (uint32_t)payload_len + REFEREE_DATA_OFFSET + REFEREE_TAIL_LEN;
            uint16_t consumed = 1u;

            if (frame[0] == REFEREE_SOF &&
                dji_crc8_verify(frame, REFEREE_HEADER_LEN) &&
                total_len <= REFEREE_MAX_FRAME_LEN)
            {
                if (dev->rx_len < total_len)
                    break;
                if (dji_crc16_verify(frame, total_len))
                {
                    referee_dispatch_frame(dev, frame, payload_len, now_ms);
                    valid_frames++;
                    consumed = (uint16_t)total_len;
                }
            }

            dev->rx_len = (uint16_t)(dev->rx_len - consumed);
            if (dev->rx_len > 0u)
                memmove(frame, frame + consumed, dev->rx_len);

            while (dev->rx_len > 0u && frame[0] != REFEREE_SOF)
            {
                dev->rx_len--;
                if (dev->rx_len > 0u)
                    memmove(frame, frame + 1u, dev->rx_len);
            }
        }
    }

    return valid_frames;
}

static void referee_uart_rx_cb(const uint8_t *data, uint16_t len, void *ctx)
{
    referee_t *dev = (referee_t *)ctx;
    if (dev == NULL || data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (referee_feed_bytes(dev, data, len, now_ms) > 0u && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

bsp_status_t referee_init(referee_t *dev, const referee_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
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

    const bsp_uart_cfg_t ucfg = {
        .port = cfg->port,
        .baudrate = 115200u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_NONE,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 256u,
        .rx_cb = referee_uart_rx_cb,
        .ctx = dev,
    };
    dev->uart = bsp_uart_open(&ucfg);
    if (dev->uart == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void referee_get_state(const referee_t *dev, referee_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    REFEREE_LOCK();
    *out = dev->state;
    REFEREE_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (out->rx_frame_count > 0u);
}

bsp_status_t referee_send_raw(referee_t *dev, const uint8_t *data, uint16_t len,
                              bsp_uart_tx_mode_t mode)
{
    if (dev == NULL || !dev->initialized || dev->uart == NULL)
        return BSP_ERR_INVALID_ARG;

    return bsp_uart_send(dev->uart, data, len, mode);
}

uint16_t referee_pack_interactive(uint8_t seq, uint16_t sub_cmd_id,
                                  uint16_t sender_id, uint16_t receiver_id,
                                  const uint8_t *payload, uint16_t payload_len,
                                  uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || (payload_len > 0u && payload == NULL) || payload_len > 112u)
        return 0u;

    const uint16_t data_len = (uint16_t)(6u + payload_len);
    const uint16_t total_len = (uint16_t)(REFEREE_DATA_OFFSET + data_len + REFEREE_TAIL_LEN);
    if (out_cap < total_len)
        return 0u;

    out_buf[0] = REFEREE_SOF;
    out_buf[1] = (uint8_t)(data_len & 0xFFu);
    out_buf[2] = (uint8_t)(data_len >> 8);
    out_buf[3] = seq;
    dji_crc8_append(out_buf, REFEREE_HEADER_LEN);

    out_buf[5] = (uint8_t)(REFEREE_CMD_INTERACTIVE & 0xFFu);
    out_buf[6] = (uint8_t)(REFEREE_CMD_INTERACTIVE >> 8);
    out_buf[7] = (uint8_t)(sub_cmd_id & 0xFFu);
    out_buf[8] = (uint8_t)(sub_cmd_id >> 8);
    out_buf[9] = (uint8_t)(sender_id & 0xFFu);
    out_buf[10] = (uint8_t)(sender_id >> 8);
    out_buf[11] = (uint8_t)(receiver_id & 0xFFu);
    out_buf[12] = (uint8_t)(receiver_id >> 8);

    if (payload_len > 0u)
        memcpy(out_buf + 13u, payload, payload_len);

    dji_crc16_append(out_buf, total_len);
    return total_len;
}

uint16_t referee_pack_sentry_decision(uint8_t seq, uint16_t sender_id, uint32_t decision_bits,
                                      uint8_t *out_buf, size_t out_cap)
{
    uint8_t payload[4];
    payload[0] = (uint8_t)(decision_bits & 0xFFu);
    payload[1] = (uint8_t)((decision_bits >> 8) & 0xFFu);
    payload[2] = (uint8_t)((decision_bits >> 16) & 0xFFu);
    payload[3] = (uint8_t)((decision_bits >> 24) & 0xFFu);
    return referee_pack_interactive(seq, 0x0120u, sender_id, 0x8080u,
                                    payload, sizeof(payload), out_buf, out_cap);
}
