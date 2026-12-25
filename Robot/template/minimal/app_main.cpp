/**
 * @file app_main.cpp
 * @brief 最小兵种节点入口模板，演示标准板卡 BSP 与 Common/System C++17 底座初始化顺序。
 */

#include <cstdint>

extern "C" {
#include "board_cfg.h"
#include "bsp_dwt.h"
}

#include "daemon.hpp"
#include "event_bus.hpp"
#include "topic_bus.hpp"

namespace {

uint32_t AppClockMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

} // namespace

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(AppClockMs);
}
