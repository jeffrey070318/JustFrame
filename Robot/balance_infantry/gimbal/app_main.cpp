/**
 * @file app_main.cpp
 * @brief 轮腿平衡步兵云台板应用入口（DM_MC02_H723，FreeRTOS 500 Hz 闭环 + 滑环通信 + USB 视觉）。
 */

#include <cstdint>

extern "C" {
#include "FreeRTOS.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "task.h"
}

#include "daemon.hpp"
#include "dji_motor.hpp"
#include "event_bus.hpp"
#include "gimbal_node.hpp"
#include "topic_bus.hpp"

#ifndef BI_ENABLE_VISION_USB
#define BI_ENABLE_VISION_USB 1
#endif

namespace {

bi::GimbalNode g_gimbal;

uint32_t NowMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

void InsTaskEntry(void const *) {
    for (;;) {
        g_gimbal.StepIns(NowMs());
        osDelay(1);
    }
}

void GimbalTaskEntry(void const *) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_us = bsp_dwt_now_us();
    for (;;) {
        const uint64_t now_us = bsp_dwt_now_us();
        const float dt_s = static_cast<float>(now_us - last_us) * 1e-6f;
        last_us = now_us;
        jf::Daemon::Poll();
        g_gimbal.StepControl(static_cast<uint32_t>(now_us / 1000u), dt_s);
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<TickType_t>(now - wake) >= pdMS_TO_TICKS(2u))
            wake = now;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2u));
    }
}

void BoardCommTaskEntry(void const *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        g_gimbal.StepBoardComm(NowMs());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2u));
    }
}

void AuxTaskEntry(void const *) {
    for (;;) {
        const uint32_t now_ms = NowMs();
        g_gimbal.StepVision(now_ms);
        g_gimbal.StepFault(now_ms);
        osDelay(5);
    }
}

} // namespace

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(NowMs);
    jf::DjiMotor::ResetRegistry();

    g_gimbal.Init(bi::RemoteKind::I6x, BI_ENABLE_VISION_USB != 0);

    osThreadDef(INS_TASK, InsTaskEntry, osPriorityRealtime, 0, 512);
    (void)osThreadCreate(osThread(INS_TASK), nullptr);

    osThreadDef(GIMBAL_TASK, GimbalTaskEntry, osPriorityHigh, 0, 768);
    (void)osThreadCreate(osThread(GIMBAL_TASK), nullptr);

    osThreadDef(BOARD_COMM, BoardCommTaskEntry, osPriorityAboveNormal, 0, 512);
    (void)osThreadCreate(osThread(BOARD_COMM), nullptr);

    osThreadDef(AUX_TASK, AuxTaskEntry, osPriorityNormal, 0, 512);
    (void)osThreadCreate(osThread(AUX_TASK), nullptr);
}
