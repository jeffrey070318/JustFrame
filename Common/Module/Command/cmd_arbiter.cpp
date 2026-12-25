/**
 * @file cmd_arbiter.cpp
 * @brief 多源遥控与 AI 冗余仲裁实现。
 */

#include "cmd_arbiter.hpp"
#include <cmath>

namespace jf {

bool CmdArbiter::IsRcActive(const CmdRcInput *in, float th) noexcept {
    if (in == nullptr || !in->online) {
        return false;
    }
    if (in->active || in->fire || in->boost) {
        return true;
    }
    return std::fabs(in->vx) > th || std::fabs(in->vy) > th || std::fabs(in->wz) > th ||
           std::fabs(in->yaw) > th || std::fabs(in->pitch) > th;
}

bool CmdArbiter::Init(const CmdArbiterConfig &cfg) noexcept {
    cfg_ = cfg;
    if (cfg_.active_threshold <= 0.0f) {
        cfg_.active_threshold = 0.05f;
    }
    mode_ = CmdCtrlMode::Manual;
    active_rc_ = CmdRcSource::None;
    last_online_ = false;
    initialized_ = true;
    return true;
}

void CmdArbiter::SetMode(CmdCtrlMode mode) noexcept {
    if (!initialized_) {
        return;
    }
    mode_ = mode;
}

void CmdArbiter::Update(const CmdRcInput *dbus_in, const CmdRcInput *vt13_in,
                        const CmdAiInput *ai_in, CmdOutput &out) noexcept {
    out = CmdOutput{};
    if (!initialized_) {
        return;
    }

    const bool dbus_ok = (dbus_in != nullptr && dbus_in->online);
    const bool vt13_ok = (vt13_in != nullptr && vt13_in->online);
    const bool dbus_act = IsRcActive(dbus_in, cfg_.active_threshold);
    const bool vt13_act = IsRcActive(vt13_in, cfg_.active_threshold);

    /* 断链切备源；双源同时在线时允许另一路因操作手有效输入主动抢占。 */
    if (!dbus_ok && !vt13_ok) {
        active_rc_ = CmdRcSource::None;
    } else if (dbus_ok && !vt13_ok) {
        active_rc_ = CmdRcSource::Dbus;
    } else if (!dbus_ok && vt13_ok) {
        active_rc_ = CmdRcSource::Vt13;
    } else {
        if (active_rc_ == CmdRcSource::None) {
            active_rc_ = vt13_act ? CmdRcSource::Vt13 : CmdRcSource::Dbus;
        } else if (active_rc_ == CmdRcSource::Dbus && vt13_act && !dbus_act) {
            active_rc_ = CmdRcSource::Vt13;
        } else if (active_rc_ == CmdRcSource::Vt13 && dbus_act && !vt13_act) {
            active_rc_ = CmdRcSource::Dbus;
        }
    }

    const CmdRcInput *rc = nullptr;
    if (active_rc_ == CmdRcSource::Dbus) {
        rc = dbus_in;
    } else if (active_rc_ == CmdRcSource::Vt13) {
        rc = vt13_in;
    }

    const bool ai_chassis = (mode_ == CmdCtrlMode::Auto && ai_in != nullptr && ai_in->chassis_online);
    const bool ai_gimbal = (mode_ == CmdCtrlMode::Auto && ai_in != nullptr && ai_in->gimbal_online);
    const bool ctrl_online = (rc != nullptr) || ai_chassis || ai_gimbal;

    out.active_rc = active_rc_;
    out.ctrl_online = ctrl_online;

    if (rc != nullptr) {
        out.vx = rc->vx;
        out.vy = rc->vy;
        out.wz = rc->wz;
        out.yaw = rc->yaw;
        out.pitch = rc->pitch;
        out.fire = rc->fire;
        out.boost = rc->boost;
    }

    if (ai_chassis) {
        out.vx = ai_in->vx;
        out.vy = ai_in->vy;
        out.wz = ai_in->wz;
        out.ai_chassis_used = true;
    }

    if (ai_gimbal) {
        out.yaw = ai_in->yaw;
        out.pitch = ai_in->pitch;
        out.yaw_dot = ai_in->yaw_dot;
        out.pitch_dot = ai_in->pitch_dot;
        out.ai_gimbal_used = true;
        /* 自动模式下发弹采用安全与门：须操作手授权且视觉请求开火同时满足（无遥控时仅允许纯哨兵 AI）。 */
        out.fire = (rc != nullptr) ? (ai_in->fire && rc->fire) : ai_in->fire;
    }

    if (cfg_.emit_events && ctrl_online != last_online_) {
        const EventId evt = ctrl_online ? cfg_.event_start_ctrl : cfg_.event_lost_ctrl;
        (void)EventBus::Publish(evt, out);
    }
    last_online_ = ctrl_online;
}

} // namespace jf
