/**
 * @file app_main.c
 * @brief 最小兵种节点入口模板，演示标准板卡 BSP 与 Common/System 底座初始化顺序。
 */

#include "board_pins.h"
#include "bsp_dwt.h"
#include "daemon.h"
#include "event_bus.h"
#include "topic_bus.h"

static uint32_t app_clock_ms(void)
{
    return (uint32_t)(bsp_dwt_now_us() / 1000u);
}

void jf_app_init(void)
{
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    topic_bus_init();
    event_bus_init();
    daemon_init(app_clock_ms);
}
