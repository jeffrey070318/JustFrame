/**
 * @file dji_motor.c
 * @brief 大疆 DJI 系列 CAN 电机纯驱动实现（反馈解算、多圈累计、单位换算与多总线合帧发送）。
 */

#include "dji_motor.h"
#include "bsp_dwt.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DJI_LOCK()   taskENTER_CRITICAL()
#define DJI_UNLOCK() taskEXIT_CRITICAL()
#else
#define DJI_LOCK()   ((void)0)
#define DJI_UNLOCK() ((void)0)
#endif

#define DJI_ECD_COUNTS      8192u
#define DJI_ECD_HALF_COUNTS 4096
#define DJI_TWO_PI          6.28318530717958647692f
#define DJI_RPM_TO_RAD_S    0.10471975511965977462f

#define DJI_M3508_RAW_MAX   16384.0f
#define DJI_M3508_AMP_MAX   20.0f
#define DJI_M2006_RAW_MAX   10000.0f
#define DJI_M2006_AMP_MAX   10.0f
#define DJI_GM6020_VOLT_MAX 25000.0f
#define DJI_GM6020_CURR_MAX 16384.0f
#define DJI_GM6020_AMP_MAX  3.0f

#define DJI_GROUPS_PER_BUS  5u

static const uint16_t s_group_tx_ids[DJI_GROUPS_PER_BUS] = {
    0x200u, 0x1FFu, 0x2FFu, 0x1FEu, 0x2FEu
};

static dji_motor_t *s_registry[DJI_MOTOR_MAX_COUNT];
static uint8_t s_registry_count;

static bool dji_resolve_ids(dji_motor_type_t type, uint8_t motor_id,
                            uint16_t *rx_id, uint16_t *tx_group_id, uint8_t *tx_slot)
{
    if (motor_id < 1u)
        return false;

    const uint8_t idx = (uint8_t)(motor_id - 1u);
    *tx_slot = (uint8_t)(idx % 4u);

    switch (type)
    {
    case DJI_MOTOR_M3508:
    case DJI_MOTOR_M2006:
        if (motor_id > 8u)
            return false;
        *rx_id = (uint16_t)(0x201u + idx);
        *tx_group_id = (idx < 4u) ? 0x200u : 0x1FFu;
        return true;

    case DJI_MOTOR_GM6020_VOLT:
        if (motor_id > 7u)
            return false;
        *rx_id = (uint16_t)(0x205u + idx);
        *tx_group_id = (idx < 4u) ? 0x1FFu : 0x2FFu;
        return true;

    case DJI_MOTOR_GM6020_CURR:
        if (motor_id > 7u)
            return false;
        *rx_id = (uint16_t)(0x205u + idx);
        *tx_group_id = (idx < 4u) ? 0x1FEu : 0x2FEu;
        return true;

    default:
        return false;
    }
}

static float dji_raw_to_amp(dji_motor_type_t type, int16_t raw_current)
{
    switch (type)
    {
    case DJI_MOTOR_M3508:
        return (float)raw_current * (DJI_M3508_AMP_MAX / DJI_M3508_RAW_MAX);
    case DJI_MOTOR_M2006:
        return (float)raw_current * (DJI_M2006_AMP_MAX / DJI_M2006_RAW_MAX);
    case DJI_MOTOR_GM6020_VOLT:
    case DJI_MOTOR_GM6020_CURR:
        return (float)raw_current * (DJI_GM6020_AMP_MAX / DJI_GM6020_CURR_MAX);
    default:
        return 0.0f;
    }
}

static int16_t dji_clamp_raw(dji_motor_type_t type, float value)
{
    float limit = 0.0f;
    switch (type)
    {
    case DJI_MOTOR_M3508:       limit = DJI_M3508_RAW_MAX;   break;
    case DJI_MOTOR_M2006:       limit = DJI_M2006_RAW_MAX;   break;
    case DJI_MOTOR_GM6020_VOLT: limit = DJI_GM6020_VOLT_MAX; break;
    case DJI_MOTOR_GM6020_CURR: limit = DJI_GM6020_CURR_MAX; break;
    default:                    return 0;
    }

    if (!isfinite(value))
        return 0;
    if (value > limit)
        value = limit;
    if (value < -limit)
        value = -limit;
    return (int16_t)lroundf(value);
}

static int dji_group_index(uint16_t tx_id)
{
    for (int i = 0; i < (int)DJI_GROUPS_PER_BUS; ++i)
    {
        if (s_group_tx_ids[i] == tx_id)
            return i;
    }
    return -1;
}

static int32_t dji_initial_rounds(uint16_t ecd, uint16_t zero_ecd, bool zero_calibrated)
{
    if (!zero_calibrated)
        return 0;

    const int32_t diff = (int32_t)ecd - (int32_t)zero_ecd;
    if (diff > DJI_ECD_HALF_COUNTS)
        return -1;
    if (diff < -DJI_ECD_HALF_COUNTS)
        return 1;
    return 0;
}

static void dji_update_angles(dji_motor_t *dev, uint16_t ecd, int32_t rounds)
{
    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const float inv_gear = 1.0f / ((dev->cfg.gear_ratio > 0.0f) ? dev->cfg.gear_ratio : 1.0f);
    const uint16_t rel_ecd =
        (uint16_t)((ecd + DJI_ECD_COUNTS - dev->cfg.zero_ecd) % DJI_ECD_COUNTS);
    const float rel_rad = ((float)rel_ecd * DJI_TWO_PI) / (float)DJI_ECD_COUNTS;
    const float rotor_total_rad =
        ((float)rounds * DJI_TWO_PI) +
        (((float)((int32_t)ecd - (int32_t)dev->cfg.zero_ecd) * DJI_TWO_PI) /
         (float)DJI_ECD_COUNTS);

    dev->state.total_rounds = rounds;
    dev->state.angle_rad = dev->cfg.reverse
                               ? ((rel_ecd == 0u) ? 0.0f : (DJI_TWO_PI - rel_rad))
                               : rel_rad;
    dev->state.total_angle_rad = sign * rotor_total_rad * inv_gear;
}

static void dji_can_rx_callback(const bsp_can_frame_t *frame, void *ctx)
{
    dji_motor_t *dev = (dji_motor_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;

    const uint32_t now_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    if (dji_motor_parse_frame(dev, frame->data, now_ms) && dev->daemon != NULL)
        daemon_feed(dev->daemon);
}

void dji_motor_reset_registry(void)
{
    DJI_LOCK();
    memset(s_registry, 0, sizeof(s_registry));
    s_registry_count = 0u;
    DJI_UNLOCK();
}

bsp_status_t dji_motor_init(dji_motor_t *dev, const dji_motor_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->bus >= BSP_CAN_BUS_MAX ||
        cfg->zero_ecd >= DJI_ECD_COUNTS)
        return BSP_ERR_INVALID_ARG;

    uint16_t rx_id = 0u;
    uint16_t tx_group_id = 0u;
    uint8_t tx_slot = 0u;
    if (!dji_resolve_ids(cfg->type, cfg->motor_id, &rx_id, &tx_group_id, &tx_slot))
        return BSP_ERR_INVALID_ARG;

    DJI_LOCK();
    if (s_registry_count >= DJI_MOTOR_MAX_COUNT)
    {
        DJI_UNLOCK();
        return BSP_ERR_NO_MEM;
    }
    for (uint8_t i = 0u; i < s_registry_count; ++i)
    {
        const dji_motor_t *other = s_registry[i];
        if (other->cfg.bus == cfg->bus &&
            (other->rx_id == rx_id ||
             (other->tx_group_id == tx_group_id && other->tx_slot == tx_slot)))
        {
            DJI_UNLOCK();
            return BSP_ERR_INVALID_ARG;
        }
    }
    DJI_UNLOCK();

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (!isfinite(dev->cfg.gear_ratio) || dev->cfg.gear_ratio <= 0.0f)
        dev->cfg.gear_ratio = 1.0f;
    dev->zero_calibrated = (cfg->zero_ecd != 0u);
    dev->rx_id = rx_id;
    dev->tx_group_id = tx_group_id;
    dev->tx_slot = tx_slot;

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
        .bus = cfg->bus,
        .tx_id = tx_group_id,
        .rx_id = rx_id,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = dji_can_rx_callback,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&can_cfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    DJI_LOCK();
    dev->initialized = true;
    s_registry[s_registry_count++] = dev;
    DJI_UNLOCK();
    return BSP_OK;
}

bool dji_motor_parse_frame(dji_motor_t *dev, const uint8_t data[8], uint32_t now_ms)
{
    if (dev == NULL || data == NULL)
        return false;

    const uint16_t ecd = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    if (ecd >= DJI_ECD_COUNTS)
        return false;

    const int16_t raw_rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    const int16_t raw_curr = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    const uint8_t temp_c = data[6];

    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const float inv_gear = 1.0f / ((dev->cfg.gear_ratio > 0.0f) ? dev->cfg.gear_ratio : 1.0f);

    int32_t rounds = dev->state.total_rounds;
    if (dev->state.valid)
    {
        const int32_t delta = (int32_t)ecd - (int32_t)dev->state.raw_ecd;
        if (delta > DJI_ECD_HALF_COUNTS)
            rounds--;
        else if (delta < -DJI_ECD_HALF_COUNTS)
            rounds++;
    }
    else
    {
        rounds = dji_initial_rounds(ecd, dev->cfg.zero_ecd, dev->zero_calibrated);
    }

    dev->state.raw_ecd = ecd;
    dev->state.raw_rpm = raw_rpm;
    dev->state.raw_current = raw_curr;
    dji_update_angles(dev, ecd, rounds);
    dev->state.vel_rad_s = sign * (float)raw_rpm * DJI_RPM_TO_RAD_S * inv_gear;
    dev->state.current_a = sign * dji_raw_to_amp(dev->cfg.type, raw_curr);
    dev->state.temp_c = temp_c;
    dev->state.rx_count++;
    dev->state.last_rx_ms = now_ms;
    dev->state.valid = true;
    return true;
}

void dji_motor_get_state(const dji_motor_t *dev, dji_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    DJI_LOCK();
    *out = dev->state;
    DJI_UNLOCK();

    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}

bsp_status_t dji_motor_set_zero_ecd(dji_motor_t *dev, uint16_t zero_ecd)
{
    if (dev == NULL || !dev->initialized || zero_ecd >= DJI_ECD_COUNTS)
        return BSP_ERR_INVALID_ARG;

    DJI_LOCK();
    dev->cfg.zero_ecd = zero_ecd;
    dev->zero_calibrated = true;
    if (dev->state.valid)
    {
        const int32_t rounds = dji_initial_rounds(dev->state.raw_ecd, zero_ecd, true);
        dji_update_angles(dev, dev->state.raw_ecd, rounds);
    }
    DJI_UNLOCK();
    return BSP_OK;
}

void dji_motor_set_enable(dji_motor_t *dev, bool enable)
{
    if (dev == NULL)
        return;

    DJI_LOCK();
    dev->enabled = enable;
    if (!enable)
        dev->cmd_raw = 0;
    DJI_UNLOCK();
}

bsp_status_t dji_motor_set_raw(dji_motor_t *dev, int16_t raw_cmd)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    const float signed_cmd = dev->cfg.reverse ? -(float)raw_cmd : (float)raw_cmd;
    const int16_t clamped = dji_clamp_raw(dev->cfg.type, signed_cmd);

    DJI_LOCK();
    dev->cmd_raw = dev->enabled ? clamped : 0;
    DJI_UNLOCK();
    return BSP_OK;
}

bsp_status_t dji_motor_set_current_a(dji_motor_t *dev, float current_a)
{
    if (dev == NULL || !dev->initialized || !isfinite(current_a))
        return BSP_ERR_INVALID_ARG;

    float scale = 0.0f;
    switch (dev->cfg.type)
    {
    case DJI_MOTOR_M3508:       scale = DJI_M3508_RAW_MAX / DJI_M3508_AMP_MAX;   break;
    case DJI_MOTOR_M2006:       scale = DJI_M2006_RAW_MAX / DJI_M2006_AMP_MAX;   break;
    case DJI_MOTOR_GM6020_CURR: scale = DJI_GM6020_CURR_MAX / DJI_GM6020_AMP_MAX; break;
    case DJI_MOTOR_GM6020_VOLT: return BSP_ERR_UNSUPPORTED;
    default:                    return BSP_ERR_INVALID_ARG;
    }

    const float signed_raw = (dev->cfg.reverse ? -current_a : current_a) * scale;
    const int16_t clamped = dji_clamp_raw(dev->cfg.type, signed_raw);

    DJI_LOCK();
    dev->cmd_raw = dev->enabled ? clamped : 0;
    DJI_UNLOCK();
    return BSP_OK;
}

bsp_status_t dji_motor_send_group(bsp_can_bus_t bus, uint16_t tx_id, const int16_t cmd[4])
{
    if (bus >= BSP_CAN_BUS_MAX || cmd == NULL)
        return BSP_ERR_INVALID_ARG;

    uint8_t frame[8];
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        frame[2u * i] = (uint8_t)((uint16_t)cmd[i] >> 8);
        frame[2u * i + 1u] = (uint8_t)((uint16_t)cmd[i] & 0xFFu);
    }
    return bsp_can_send_raw(bus, tx_id, frame, 8u);
}

bsp_status_t dji_motor_flush_all(void)
{
    int16_t buf[BSP_CAN_BUS_MAX][DJI_GROUPS_PER_BUS][4];
    bool active[BSP_CAN_BUS_MAX][DJI_GROUPS_PER_BUS];
    memset(buf, 0, sizeof(buf));
    memset(active, 0, sizeof(active));

    DJI_LOCK();
    for (uint8_t i = 0u; i < s_registry_count; ++i)
    {
        const dji_motor_t *dev = s_registry[i];
        const int g = dji_group_index(dev->tx_group_id);
        if (g < 0 || dev->cfg.bus >= BSP_CAN_BUS_MAX || dev->tx_slot >= 4u)
            continue;

        active[dev->cfg.bus][g] = true;
        const bool online = (dev->daemon == NULL) || daemon_is_online(dev->daemon);
        buf[dev->cfg.bus][g][dev->tx_slot] = (dev->enabled && online) ? dev->cmd_raw : 0;
    }
    DJI_UNLOCK();

    bsp_status_t result = BSP_OK;
    for (uint8_t bus = 0u; bus < (uint8_t)BSP_CAN_BUS_MAX; ++bus)
    {
        for (uint8_t g = 0u; g < DJI_GROUPS_PER_BUS; ++g)
        {
            if (!active[bus][g])
                continue;
            const bsp_status_t st =
                dji_motor_send_group((bsp_can_bus_t)bus, s_group_tx_ids[g], buf[bus][g]);
            if (st != BSP_OK && result == BSP_OK)
                result = st;
        }
    }
    return result;
}
