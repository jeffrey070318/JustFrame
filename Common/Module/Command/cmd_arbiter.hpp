/**
 * @file cmd_arbiter.hpp
 * @brief 多源遥控（DBUS / VT13）+ 视觉/AI 冗余仲裁模块（配合 EventBus 上下线事件通知）。
 */

#pragma once

#include <cstdint>
#include "event_bus.hpp"

namespace jf {

enum class CmdRcSource : uint8_t {
    None = 0u,
    Dbus = 1u,
    Vt13 = 2u
};

enum class CmdCtrlMode : uint8_t {
    Manual = 0u, /* 纯操作手控制 */
    Auto = 1u    /* AI/视觉协同控制（按子系统在线独立接管，开火需双授权） */
};

struct CmdRcInput {
    float vx{0.0f};      /* 归一化平移 X [-1, 1] */
    float vy{0.0f};      /* 归一化平移 Y [-1, 1] */
    float wz{0.0f};      /* 归一化旋转 Z [-1, 1] */
    float yaw{0.0f};     /* 云台偏航指令 */
    float pitch{0.0f};   /* 云台俯仰指令 */
    bool fire{false};    /* 发射授权/指令 */
    bool boost{false};   /* 加速/超电爆发 */
    bool online{false};  /* 本输入源在线标志 */
    bool active{false};  /* 额外有效输入活动标志（例如键鼠按下/拨轮动作） */
};

struct CmdAiInput {
    float vx{0.0f};
    float vy{0.0f};
    float wz{0.0f};
    float yaw{0.0f};
    float pitch{0.0f};
    float yaw_dot{0.0f};
    float pitch_dot{0.0f};
    bool fire{false};
    bool chassis_online{false};
    bool gimbal_online{false};
};

struct CmdOutput {
    float vx{0.0f};
    float vy{0.0f};
    float wz{0.0f};
    float yaw{0.0f};
    float pitch{0.0f};
    float yaw_dot{0.0f};
    float pitch_dot{0.0f};
    bool fire{false};
    bool boost{false};
    bool ctrl_online{false};     /* 整机存在有效控制源 */
    bool ai_chassis_used{false}; /* 本拍底盘实际由 AI 接管 */
    bool ai_gimbal_used{false};  /* 本拍云台实际由 AI 接管 */
    CmdRcSource active_rc{CmdRcSource::None};
};

struct CmdArbiterConfig {
    float active_threshold{0.05f}; /* 遥控活动抢占阈值（<= 0 时默认 0.05） */
    bool emit_events{false};       /* 为 true 时在上线/丢控边沿向 EventBus 发布事件 */
    EventId event_start_ctrl{0u};
    EventId event_lost_ctrl{0u};
};

class CmdArbiter {
public:
    CmdArbiter() noexcept = default;

    bool Init(const CmdArbiterConfig &cfg = CmdArbiterConfig{}) noexcept;
    void SetMode(CmdCtrlMode mode) noexcept;

    /* 执行一拍多源冗余仲裁：支持 DBUS/VT13 活动抢占与断链无缝切备源，AI 模式按子系统独立降级。 */
    void Update(const CmdRcInput *dbus_in, const CmdRcInput *vt13_in,
                const CmdAiInput *ai_in, CmdOutput &out) noexcept;

    CmdCtrlMode Mode() const noexcept { return mode_; }
    CmdRcSource ActiveRc() const noexcept { return active_rc_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    static bool IsRcActive(const CmdRcInput *in, float th) noexcept;

    CmdArbiterConfig cfg_{};
    CmdCtrlMode mode_{CmdCtrlMode::Manual};
    CmdRcSource active_rc_{CmdRcSource::None};
    bool last_online_{false};
    bool initialized_{false};
};

} // namespace jf
