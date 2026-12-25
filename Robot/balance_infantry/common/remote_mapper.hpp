/**
 * @file remote_mapper.hpp
 * @brief 遥控器统一适配层（支持 DT7 DBUS、富斯 i6x SBUS 双页映射、VT13 图传链路）。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "dbus.hpp"
#include "math_utils.hpp"
#include "robot_topics.hpp"
#include "sbus.hpp"
#include "vt13.hpp"

namespace bi {

enum class RemoteKind : uint8_t {
    Dt7 = 1u,
    I6x = 2u,
    Vt13 = 3u,
};

struct RemoteMapperConfig {
    RemoteKind kind{RemoteKind::I6x};
    bsp_uart_port_t port{BSP_UART_5};
    uint32_t timeout_ms{150u};
    jf::DaemonGroup daemon_group{1u};
    bool chassis_only{false};
};

class RemoteMapper {
public:
    bsp_status_t Init(const RemoteMapperConfig &cfg) noexcept {
        cfg_ = cfg;
        last_action_edge_ = false;
        last_single_edge_ = false;
        action_seq_ = 0u;
        single_seq_ = 0u;

        if (cfg.kind == RemoteKind::Dt7) {
            jf::DbusConfig d{};
            d.port = cfg.port;
            d.daemon_timeout_ms = cfg.timeout_ms;
            d.daemon_group = cfg.daemon_group;
            return dbus_.Init(d);
        }
        if (cfg.kind == RemoteKind::I6x) {
            jf::SbusConfig s{};
            s.port = cfg.port;
            s.daemon_timeout_ms = cfg.timeout_ms;
            s.daemon_group = cfg.daemon_group;
            s.recover_good_frames = 10u;
            return sbus_.Init(s);
        }
        jf::Vt13Config v{};
        v.port = cfg.port;
        v.daemon_timeout_ms = cfg.timeout_ms;
        v.daemon_group = cfg.daemon_group;
        v.crc_mode = jf::Vt13CrcMode::CcittFalse;
        return vt13_.Init(v);
    }

    RemoteInput Poll(uint32_t now_ms) noexcept {
        RemoteInput out{};
        out.timestamp_ms = now_ms;

        if (cfg_.kind == RemoteKind::Dt7) {
            const jf::DbusState st = dbus_.State();
            out.online = st.online;
            if (!st.online)
                return out;
            const bool armed = (st.s2 != static_cast<uint8_t>(jf::DbusSwitch::Down));
            out.enable_chassis = armed;
            out.enable_gimbal = armed && !cfg_.chassis_only;
            out.chassis_forward = ApplyDeadband(static_cast<float>(st.ch[3]) / 660.0f, 0.04f);
            out.chassis_turn = ApplyDeadband(-static_cast<float>(st.ch[2]) / 660.0f, 0.04f);
            out.chassis_height = ApplyDeadband(static_cast<float>(st.wheel) / 660.0f, 0.05f);
            out.gimbal_yaw_delta = ApplyDeadband(-static_cast<float>(st.ch[0]) / 660.0f, 0.03f);
            out.gimbal_pitch_delta = ApplyDeadband(static_cast<float>(st.ch[1]) / 660.0f, 0.03f);
            out.work_mode = (st.s2 == static_cast<uint8_t>(jf::DbusSwitch::Up))
                                ? WorkMode::Gyro
                                : WorkMode::Follow;
            out.friction_on = (st.s1 == static_cast<uint8_t>(jf::DbusSwitch::Up));
            out.fire_burst = out.friction_on && (st.wheel > 300);
            return out;
        }

        if (cfg_.kind == RemoteKind::I6x) {
            const jf::SbusState st = sbus_.State();
            out.online = st.online;
            if (!st.online)
                return out;
            auto norm_stick = [](uint16_t raw) noexcept -> float {
                const float x = jf::Clamp((static_cast<float>(raw) - 992.0f) / 784.0f, -1.0f, 1.0f);
                const float ax = ApplyDeadband(x, 0.04f);
                /* i6x 三次曲线柔顺度 expo=0.45。 */
                return 0.55f * ax + 0.45f * ax * ax * ax;
            };
            auto tri_sw = [](uint16_t raw) noexcept -> uint8_t {
                if (raw < 600u)
                    return 0u; /* UP */
                if (raw > 1400u)
                    return 2u; /* DOWN */
                return 1u;     /* MID */
            };
            const uint8_t sw_a = tri_sw(st.ch[6]);
            const uint8_t sw_b = tri_sw(st.ch[7]);
            const uint8_t sw_c = tri_sw(st.ch[8]);
            const uint8_t sw_d = tri_sw(st.ch[9]);

            const bool estop = (sw_c == 0u);
            out.enable_chassis = !estop;
            out.enable_gimbal = !estop && !cfg_.chassis_only;
            if (cfg_.chassis_only || sw_d == 2u) {
                /* 底盘页（SwD=DOWN）或单板模式。 */
                out.chassis_forward = norm_stick(st.ch[1]);
                out.chassis_turn = -norm_stick(st.ch[0]);
                out.chassis_height = norm_stick(st.ch[2]);
                out.work_mode = (sw_a == 2u) ? WorkMode::Gyro : WorkMode::Follow;
                const bool jump_req = (sw_b == 2u);
                if (jump_req && !last_action_edge_) {
                    action_seq_ += 1u;
                    out.action = ActionCmd::Jump;
                }
                last_action_edge_ = jump_req;
            } else {
                /* 云台页（SwD=UP）。 */
                out.gimbal_yaw_delta = -norm_stick(st.ch[0]);
                out.gimbal_pitch_delta = norm_stick(st.ch[1]);
                out.friction_on = (sw_a == 2u);
                const bool fire_down = (sw_b == 2u);
                if (fire_down && !last_single_edge_) {
                    single_seq_ += 1u;
                    out.fire_single = true;
                }
                last_single_edge_ = fire_down;
                out.fire_burst = fire_down && (sw_c == 2u);
            }
            out.action_seq = action_seq_;
            out.fire_single_seq = single_seq_;
            return out;
        }

        /* VT13 图传链路（C=安全锁停, N=常规, S=高速/键鼠）。 */
        const jf::Vt13State st = vt13_.State();
        out.online = st.online;
        if (!st.online)
            return out;
        const bool armed = (st.mode_sw != static_cast<uint8_t>(jf::Vt13ModeSwitch::C));
        out.enable_chassis = armed;
        out.enable_gimbal = armed && !cfg_.chassis_only;
        out.chassis_forward = ApplyDeadband(static_cast<float>(st.ch[2]) / 660.0f, 0.04f);
        out.chassis_turn = ApplyDeadband(-static_cast<float>(st.ch[3]) / 660.0f, 0.04f);
        out.chassis_height = ApplyDeadband(static_cast<float>(st.wheel) / 660.0f, 0.05f);
        out.gimbal_yaw_delta = ApplyDeadband(-static_cast<float>(st.ch[0]) / 660.0f, 0.03f);
        out.gimbal_pitch_delta = ApplyDeadband(static_cast<float>(st.ch[1]) / 660.0f, 0.03f);
        out.work_mode = (st.mode_sw == static_cast<uint8_t>(jf::Vt13ModeSwitch::S))
                            ? WorkMode::Gyro
                            : WorkMode::Follow;
        out.friction_on = armed && (st.fn_1 != 0u || st.trigger != 0u);
        out.fire_burst = armed && (st.trigger != 0u);
        out.auto_aim = armed && (st.mouse_r != 0u);
        out.stop_seq = static_cast<uint8_t>(st.stop_seq & 0xFFu);
        out.rearm_seq = static_cast<uint8_t>(st.rearm_seq & 0xFFu);
        out.action_seq = action_seq_;
        out.fire_single_seq = single_seq_;
        return out;
    }

private:
    static float ApplyDeadband(float v, float db) noexcept {
        return (std::fabs(v) < db) ? 0.0f : v;
    }

    RemoteMapperConfig cfg_{};
    jf::Dbus dbus_{};
    jf::Sbus sbus_{};
    jf::Vt13 vt13_{};
    bool last_action_edge_{false};
    bool last_single_edge_{false};
    uint8_t action_seq_{0u};
    uint32_t single_seq_{0u};
};

} // namespace bi
