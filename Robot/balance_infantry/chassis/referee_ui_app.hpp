/**
 * @file referee_ui_app.hpp
 * @brief 轮腿平衡步兵裁判系统自定义 UI 页面（静态准星/装甲框 + 6 行状态文字，基于 jf::RefereeUi）。
 */

#pragma once

#include <cstdio>
#include <cstdint>
#include "referee.hpp"
#include "referee_ui.hpp"
#include "robot_topics.hpp"

namespace bi {

class RefereeUiApp {
public:
    void Init(jf::Referee &ref) noexcept {
        ref_ = &ref;
        (void)ui_.InitWithReferee(ref, BSP_UART_TX_DMA);
        RegisterLayout();
        last_robot_id_ = 0u;
        last_redraw_ = false;
    }

    void Update(const ChassisCommand &cmd, const ChassisFeedback &fb, uint32_t now_ms) noexcept {
        if (ref_ == nullptr)
            return;
        const jf::RefereeState rst = ref_->State();
        const uint16_t rid = rst.robot_status.robot_id;
        if (!rst.online || rid == 0u) {
            last_robot_id_ = 0u;
            return;
        }
        if (rid != last_robot_id_) {
            ui_.SetRobotId(rid);
            ui_.RequestDelete(jf::RefereeUiDelType::All, 0u);
            ui_.ForceRedrawAll();
            last_robot_id_ = rid;
        }

        if (cmd.ui_redraw && !last_redraw_) {
            ui_.RequestDelete(jf::RefereeUiDelType::All, 0u);
            ui_.ForceRedrawAll();
        }
        last_redraw_ = cmd.ui_redraw;

        char buf[31]{};
        std::snprintf(buf, sizeof(buf), "chassis: %-7s", fb.enabled ? "on" : "off");
        (void)ui_.SetChar("st0", 8u, jf::RefereeUiColor::Team, 15u, 2u, 150u, 750u, buf);

        std::snprintf(buf, sizeof(buf), "autofire: %-7s", StatusStr(cmd.ui_autofire));
        (void)ui_.SetChar("st1", 8u, jf::RefereeUiColor::Yellow, 15u, 2u, 150u, 700u, buf);

        std::snprintf(buf, sizeof(buf), "track: %-7s", StatusStr(cmd.ui_tracking));
        (void)ui_.SetChar("st2", 8u, jf::RefereeUiColor::Orange, 15u, 2u, 150u, 650u, buf);

        std::snprintf(buf, sizeof(buf), "friction: %-7s", StatusStr(cmd.ui_friction));
        (void)ui_.SetChar("st3", 8u, jf::RefereeUiColor::Pink, 15u, 2u, 150u, 600u, buf);

        std::snprintf(buf, sizeof(buf), "fire: %-7s", StatusStr(cmd.ui_firing));
        (void)ui_.SetChar("st4", 8u, jf::RefereeUiColor::Pink, 15u, 2u, 150u, 550u, buf);

        std::snprintf(buf, sizeof(buf), "buffer:%3u heat:%3u",
                      static_cast<unsigned>(rst.power_heat.buffer_energy_j),
                      static_cast<unsigned>(rst.power_heat.shooter_17mm_1_heat));
        (void)ui_.SetChar("st5", 8u, jf::RefereeUiColor::Green, 15u, 2u, 620u, 230u, buf);

        (void)ui_.Poll(now_ms);
    }

private:
    static const char *StatusStr(uint8_t raw) noexcept {
        if (raw == 1u)
            return "off";
        if (raw == 2u)
            return "on";
        return "unknown";
    }

    void RegisterLayout() noexcept {
        /* 静态准星与装甲框（图层 7）。 */
        (void)ui_.SetLine("sl0", 7u, jf::RefereeUiColor::White, 3u, 710u, 540u, 1210u, 540u);
        (void)ui_.SetLine("sl1", 7u, jf::RefereeUiColor::White, 3u, 960u, 340u, 960u, 740u);
        (void)ui_.SetLine("sl2", 7u, jf::RefereeUiColor::Yellow, 2u, 810u, 440u, 1110u, 440u);
        (void)ui_.SetLine("sl3", 7u, jf::RefereeUiColor::Yellow, 2u, 810u, 480u, 1110u, 480u);
        (void)ui_.SetLine("sl4", 7u, jf::RefereeUiColor::Yellow, 2u, 810u, 565u, 1110u, 565u);
        (void)ui_.SetRect("rr0", 7u, jf::RefereeUiColor::Orange, 2u, 740u, 276u, 1140u, 542u);
    }

    jf::Referee *ref_{nullptr};
    jf::RefereeUi ui_{};
    uint16_t last_robot_id_{0u};
    bool last_redraw_{false};
};

} // namespace bi
