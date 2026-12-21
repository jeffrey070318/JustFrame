/**
 * @file servo.c
 * @brief PWM 与 0x55 0x55 串口总线舵机驱动实现。
 */

#include "servo.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

static uint8_t bus_checksum(const uint8_t *buf, size_t len)
{
    uint32_t sum = 0u;
    for (size_t i = 2u; i < len; ++i)
        sum += buf[i];
    return (uint8_t)(~(sum & 0xFFu));
}

uint16_t servo_bus_pack_move(uint8_t id, uint16_t pos_0_1000, uint16_t time_ms,
                             uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || out_cap < 10u)
        return 0u;
    if (pos_0_1000 > 1000u)
        pos_0_1000 = 1000u;

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 7u; /* 长度 = 参数(4) + 3 */
    out_buf[4] = 1u; /* SERVO_MOVE_TIME_WRITE */
    out_buf[5] = (uint8_t)(pos_0_1000 & 0xFFu);
    out_buf[6] = (uint8_t)(pos_0_1000 >> 8);
    out_buf[7] = (uint8_t)(time_ms & 0xFFu);
    out_buf[8] = (uint8_t)(time_ms >> 8);
    out_buf[9] = bus_checksum(out_buf, 9u);
    return 10u;
}

uint16_t servo_bus_pack_unload(uint8_t id, uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || out_cap < 7u)
        return 0u;

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 4u;
    out_buf[4] = 31u; /* SERVO_LOAD_OR_UNLOAD_WRITE */
    out_buf[5] = 0u;
    out_buf[6] = bus_checksum(out_buf, 6u);
    return 7u;
}

uint16_t servo_bus_pack_read_pos(uint8_t id, uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || out_cap < 6u)
        return 0u;

    out_buf[0] = 0x55u;
    out_buf[1] = 0x55u;
    out_buf[2] = id;
    out_buf[3] = 3u;
    out_buf[4] = 28u; /* SERVO_POS_READ */
    out_buf[5] = bus_checksum(out_buf, 5u);
    return 6u;
}

bool servo_bus_parse_pos_resp(const uint8_t *frame, size_t len, uint8_t expected_id, uint16_t *pos_out)
{
    if (frame == NULL || pos_out == NULL || len < 8u)
        return false;
    if (frame[0] != 0x55u || frame[1] != 0x55u || frame[2] != expected_id ||
        frame[3] != 5u || frame[4] != 28u)
        return false;
    if (bus_checksum(frame, 7u) != frame[7])
        return false;

    *pos_out = (uint16_t)frame[5] | ((uint16_t)frame[6] << 8);
    return true;
}

bsp_status_t servo_init(servo_t *dev, const servo_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.period_s <= 0.0f)
        dev->cfg.period_s = 0.020f;
    if (dev->cfg.min_pulse_s <= 0.0f)
        dev->cfg.min_pulse_s = (cfg->mode == SERVO_MODE_PWM_360) ? 0.0010f : 0.0005f;
    if (dev->cfg.max_pulse_s <= dev->cfg.min_pulse_s)
        dev->cfg.max_pulse_s = (cfg->mode == SERVO_MODE_PWM_360) ? 0.0020f : 0.0025f;
    if (dev->cfg.max_angle_deg <= 0.0f)
        dev->cfg.max_angle_deg = (cfg->mode == SERVO_MODE_UART_BUS) ? 240.0f : 180.0f;

    if (cfg->mode == SERVO_MODE_UART_BUS)
    {
        if (cfg->uart == NULL)
            return BSP_ERR_INVALID_ARG;
        dev->initialized = true;
        return BSP_OK;
    }

    bsp_pwm_cfg_t pcfg = cfg->pwm;
    pcfg.period_s = dev->cfg.period_s;
    pcfg.duty_ratio = 0.0f;
    dev->pwm = bsp_pwm_open(&pcfg);
    if (dev->pwm == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t servo_set_angle(servo_t *dev, float angle_deg, uint16_t time_ms)
{
    if (dev == NULL || !dev->initialized || !isfinite(angle_deg))
        return BSP_ERR_INVALID_ARG;

    const float clamped = math_clamp(angle_deg, 0.0f, dev->cfg.max_angle_deg);
    dev->target_deg = clamped;

    if (dev->cfg.mode == SERVO_MODE_UART_BUS)
    {
        const uint16_t pos = (uint16_t)lrintf((clamped / dev->cfg.max_angle_deg) * 1000.0f);
        uint8_t buf[10];
        const uint16_t len = servo_bus_pack_move(dev->cfg.bus_id, pos, time_ms, buf, sizeof(buf));
        return bsp_uart_send(dev->cfg.uart, buf, len, BSP_UART_TX_BLOCKING);
    }

    if (dev->cfg.mode != SERVO_MODE_PWM_POS)
        return BSP_ERR_UNSUPPORTED;

    const float ratio = clamped / dev->cfg.max_angle_deg;
    const float pulse_s = math_lerp(dev->cfg.min_pulse_s, dev->cfg.max_pulse_s, ratio);
    return bsp_pwm_set_duty(dev->pwm, pulse_s / dev->cfg.period_s);
}

bsp_status_t servo_set_speed(servo_t *dev, float speed_norm)
{
    if (dev == NULL || !dev->initialized || !isfinite(speed_norm))
        return BSP_ERR_INVALID_ARG;
    if (dev->cfg.mode != SERVO_MODE_PWM_360)
        return BSP_ERR_UNSUPPORTED;

    const float s = math_clamp(speed_norm, -1.0f, 1.0f);
    dev->target_speed = s;
    const float pulse_s = math_lerp(dev->cfg.min_pulse_s, dev->cfg.max_pulse_s, 0.5f * (s + 1.0f));
    return bsp_pwm_set_duty(dev->pwm, pulse_s / dev->cfg.period_s);
}

bsp_status_t servo_release(servo_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    if (dev->cfg.mode == SERVO_MODE_UART_BUS)
    {
        uint8_t buf[7];
        const uint16_t len = servo_bus_pack_unload(dev->cfg.bus_id, buf, sizeof(buf));
        return bsp_uart_send(dev->cfg.uart, buf, len, BSP_UART_TX_BLOCKING);
    }

    return bsp_pwm_set_duty(dev->pwm, 0.0f);
}
