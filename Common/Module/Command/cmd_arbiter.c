/**
 * @file cmd_arbiter.c
 * @brief 多源遥控与 AI 冗余仲裁及静态事件绑定实现。
 */

#include "cmd_arbiter.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool rc_is_active(const cmd_rc_input_t *in, float th)
{
    if (in == NULL || !in->online)
        return false;
    if (in->active || in->fire || in->boost)
        return true;
    return fabsf(in->vx) > th || fabsf(in->vy) > th || fabsf(in->wz) > th ||
           fabsf(in->yaw) > th || fabsf(in->pitch) > th;
}

bool cmd_arbiter_init(cmd_arbiter_t *arb, const cmd_arbiter_cfg_t *cfg)
{
    if (arb == NULL)
        return false;
    memset(arb, 0, sizeof(*arb));
    if (cfg != NULL)
        arb->cfg = *cfg;
    if (arb->cfg.active_threshold <= 0.0f)
        arb->cfg.active_threshold = 0.05f;
    arb->mode = CMD_MODE_MANUAL;
    arb->active_rc = CMD_RC_SRC_NONE;
    arb->initialized = true;
    return true;
}

void cmd_arbiter_set_mode(cmd_arbiter_t *arb, cmd_ctrl_mode_t mode)
{
    if (arb == NULL || !arb->initialized)
        return;
    arb->mode = mode;
}

void cmd_arbiter_update(cmd_arbiter_t *arb, const cmd_rc_input_t *dbus_in,
                        const cmd_rc_input_t *vt13_in, const cmd_ai_input_t *ai_in,
                        cmd_output_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (arb == NULL || !arb->initialized)
        return;

    const bool dbus_ok = (dbus_in != NULL && dbus_in->online);
    const bool vt13_ok = (vt13_in != NULL && vt13_in->online);
    const bool dbus_act = rc_is_active(dbus_in, arb->cfg.active_threshold);
    const bool vt13_act = rc_is_active(vt13_in, arb->cfg.active_threshold);

    /* 断链切备源；双源同时在线时允许另一路因操作手有效输入主动抢占。 */
    if (!dbus_ok && !vt13_ok)
    {
        arb->active_rc = CMD_RC_SRC_NONE;
    }
    else if (dbus_ok && !vt13_ok)
    {
        arb->active_rc = CMD_RC_SRC_DBUS;
    }
    else if (!dbus_ok && vt13_ok)
    {
        arb->active_rc = CMD_RC_SRC_VT13;
    }
    else
    {
        if (arb->active_rc == CMD_RC_SRC_NONE)
            arb->active_rc = vt13_act ? CMD_RC_SRC_VT13 : CMD_RC_SRC_DBUS;
        else if (arb->active_rc == CMD_RC_SRC_DBUS && vt13_act && !dbus_act)
            arb->active_rc = CMD_RC_SRC_VT13;
        else if (arb->active_rc == CMD_RC_SRC_VT13 && dbus_act && !vt13_act)
            arb->active_rc = CMD_RC_SRC_DBUS;
    }

    const cmd_rc_input_t *rc = NULL;
    if (arb->active_rc == CMD_RC_SRC_DBUS)
        rc = dbus_in;
    else if (arb->active_rc == CMD_RC_SRC_VT13)
        rc = vt13_in;

    const bool ai_chassis = (arb->mode == CMD_MODE_AUTO && ai_in != NULL && ai_in->chassis_online);
    const bool ai_gimbal = (arb->mode == CMD_MODE_AUTO && ai_in != NULL && ai_in->gimbal_online);
    const bool ctrl_online = (rc != NULL) || ai_chassis || ai_gimbal;

    out->active_rc = arb->active_rc;
    out->ctrl_online = ctrl_online;

    if (rc != NULL)
    {
        out->vx = rc->vx;
        out->vy = rc->vy;
        out->wz = rc->wz;
        out->yaw = rc->yaw;
        out->pitch = rc->pitch;
        out->fire = rc->fire;
        out->boost = rc->boost;
    }

    if (ai_chassis)
    {
        out->vx = ai_in->vx;
        out->vy = ai_in->vy;
        out->wz = ai_in->wz;
        out->ai_chassis_used = true;
    }

    if (ai_gimbal)
    {
        out->yaw = ai_in->yaw;
        out->pitch = ai_in->pitch;
        out->yaw_dot = ai_in->yaw_dot;
        out->pitch_dot = ai_in->pitch_dot;
        out->ai_gimbal_used = true;
        /* 自动模式下发弹采用安全与门：须操作手授权且视觉请求开火同时满足（无遥控时仅允许纯哨兵 AI）。 */
        out->fire = (rc != NULL) ? (ai_in->fire && rc->fire) : ai_in->fire;
    }

    if (arb->cfg.emit_events && ctrl_online != arb->last_online)
    {
        const event_id_t evt =
            ctrl_online ? arb->cfg.event_start_ctrl : arb->cfg.event_lost_ctrl;
        (void)event_bus_publish(evt, out);
    }
    arb->last_online = ctrl_online;
}

static void event_binder_forward_cb(event_id_t event, const void *payload, void *ctx)
{
    (void)event;
    const event_binding_t *binding = (const event_binding_t *)ctx;
    if (binding == NULL)
        return;
    (void)event_bus_publish(binding->dst_event, payload);
}

uint8_t event_binder_apply(const event_binding_t *table, uint8_t count)
{
    if (table == NULL || count == 0u)
        return 0u;

    uint8_t applied = 0u;
    for (uint8_t i = 0u; i < count; ++i)
    {
        if (table[i].src_event == table[i].dst_event)
            continue;
        if (event_bus_subscribe(table[i].src_event, event_binder_forward_cb, (void *)&table[i]))
            applied++;
    }
    return applied;
}
