/**
 * @file camera_sync.c
 * @brief IMU-相机硬件触发与微秒时间戳同步状态机实现（取模零漂移、回退重基准与幂等 ACK）。
 */

#include "camera_sync.h"
#include "crc.h"
#include <stddef.h>
#include <string.h>

static void set_trig_pin(const camera_sync_t *cs, bool active)
{
    if (cs->cfg.trig_pin == BSP_GPIO_PIN_NONE)
        return;
    const bool level = active ? cs->cfg.active_high : !cs->cfg.active_high;
    (void)bsp_gpio_write(cs->cfg.trig_pin, level);
}

bool camera_sync_init(camera_sync_t *cs, const camera_sync_cfg_t *cfg)
{
    if (cs == NULL || cfg == NULL || cfg->period_us == 0u ||
        cfg->pulse_width_us == 0u || cfg->pulse_width_us >= cfg->period_us)
        return false;

    memset(cs, 0, sizeof(*cs));
    cs->cfg = *cfg;
    set_trig_pin(cs, false);
    cs->initialized = true;
    return true;
}

void camera_sync_start(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out)
{
    if (cs == NULL || !cs->initialized)
        return;
    cs->running = true;
    cs->pulse_active = false;
    cs->last_now_us = now_us;
    cs->next_trig_us = now_us;
    cs->frame_seq = 0u;
    set_trig_pin(cs, false);

    if (evt_out != NULL)
    {
        evt_out->type = CAM_SYNC_EVT_STARTED;
        evt_out->reserved = 0u;
        evt_out->seq = 0u;
        evt_out->timestamp_us = now_us;
    }
}

void camera_sync_stop(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out)
{
    if (cs == NULL || !cs->initialized)
        return;
    cs->running = false;
    cs->pulse_active = false;
    cs->last_now_us = now_us;
    set_trig_pin(cs, false);

    if (evt_out != NULL)
    {
        evt_out->type = CAM_SYNC_EVT_STOPPED;
        evt_out->reserved = 0u;
        evt_out->seq = cs->frame_seq;
        evt_out->timestamp_us = now_us;
    }
}

bool camera_sync_handle_cmd(camera_sync_t *cs, camera_sync_cmd_type_t cmd, uint8_t cmd_seq,
                            uint32_t period_us, uint64_t now_us, camera_sync_event_t *ack_out)
{
    if (cs == NULL || !cs->initialized)
        return false;

    if (cs->has_last_ack && cs->last_cmd == (uint8_t)cmd && cs->last_cmd_seq == cmd_seq)
    {
        if (ack_out != NULL)
            *ack_out = cs->last_ack;
        return true;
    }

    camera_sync_event_t ack = {0};
    if (cmd == CAM_SYNC_CMD_START)
    {
        if (period_us > 0u)
        {
            if (period_us <= cs->cfg.pulse_width_us)
                return false;
            cs->cfg.period_us = period_us;
        }
        camera_sync_start(cs, now_us, &ack);
    }
    else
    {
        camera_sync_stop(cs, now_us, &ack);
    }

    cs->has_last_ack = true;
    cs->last_cmd = (uint8_t)cmd;
    cs->last_cmd_seq = cmd_seq;
    cs->last_ack = ack;
    if (ack_out != NULL)
        *ack_out = ack;
    return true;
}

bool camera_sync_step(camera_sync_t *cs, uint64_t now_us, camera_sync_event_t *evt_out)
{
    if (cs == NULL || !cs->initialized || !cs->running)
        return false;

    /* 时钟回退时重设相位基准，防止无符号下溢卡死触发。 */
    if (now_us < cs->last_now_us)
    {
        set_trig_pin(cs, false);
        cs->pulse_active = false;
        cs->next_trig_us = now_us;
    }
    cs->last_now_us = now_us;

    if (cs->pulse_active && now_us >= cs->pulse_end_us)
    {
        set_trig_pin(cs, false);
        cs->pulse_active = false;
    }

    if (now_us < cs->next_trig_us)
        return false;

    set_trig_pin(cs, true);
    cs->pulse_active = true;
    cs->pulse_end_us = now_us + cs->cfg.pulse_width_us;

    /* 按采样超前余数推进下一次理论边沿，长期运行零累积相位漂移。 */
    const uint64_t overshoot = now_us - cs->next_trig_us;
    const uint64_t period = (uint64_t)cs->cfg.period_us;
    const uint64_t steps = (overshoot / period) + 1u;
    cs->next_trig_us += steps * period;
    cs->frame_seq += 1u;

    if (evt_out != NULL)
    {
        evt_out->type = CAM_SYNC_EVT_TRIGGER;
        evt_out->reserved = 0u;
        evt_out->seq = cs->frame_seq;
        evt_out->timestamp_us = now_us;
    }
    return true;
}

bool camera_sync_parse_cmd_ex(const uint8_t raw[CAMERA_SYNC_CMD_LEN],
                              camera_sync_cmd_type_t *cmd_out, uint32_t *period_us_out,
                              uint8_t *cmd_seq_out)
{
    if (raw == NULL || raw[0] != 0xCAu)
        return false;
    if (checksum_xor8(raw, 7u) != raw[7])
        return false;

    if (cmd_out != NULL)
        *cmd_out = (raw[1] != 0u) ? CAM_SYNC_CMD_START : CAM_SYNC_CMD_STOP;
    if (period_us_out != NULL)
    {
        *period_us_out = (uint32_t)raw[2] | ((uint32_t)raw[3] << 8) |
                         ((uint32_t)raw[4] << 16) | ((uint32_t)raw[5] << 24);
    }
    if (cmd_seq_out != NULL)
        *cmd_seq_out = raw[6];
    return true;
}

bool camera_sync_parse_cmd(const uint8_t raw[CAMERA_SYNC_CMD_LEN],
                           camera_sync_cmd_type_t *cmd_out, uint32_t *period_us_out)
{
    return camera_sync_parse_cmd_ex(raw, cmd_out, period_us_out, NULL);
}

void camera_sync_pack_event(const camera_sync_event_t *evt, uint8_t out[CAMERA_SYNC_EVENT_LEN])
{
    if (evt == NULL || out == NULL)
        return;
    out[0] = 0xCBu;
    out[1] = evt->type;
    out[2] = (uint8_t)(evt->seq & 0xFFu);
    out[3] = (uint8_t)(evt->seq >> 8);
    /* 低 56 位微秒时间戳可连续计时超过 2284 年，留第 12 字节作 XOR 校验。 */
    for (uint8_t i = 0u; i < 7u; ++i)
        out[4u + i] = (uint8_t)((evt->timestamp_us >> (i * 8u)) & 0xFFu);
    out[11] = checksum_xor8(out, 11u);
}
