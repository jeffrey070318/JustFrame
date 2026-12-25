/**
 * @file app_main.cpp
 * @brief 轮腿平衡步兵双板底盘节点应用入口（DM_MC02_H723，FreeRTOS 1 kHz 闭环 + 500 Hz 滑环通信）。
 */

#include <cstdint>

extern "C" {
#include "FreeRTOS.h"
#include "board_cfg.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "task.h"
}

#include "chassis_controller.hpp"
#include "daemon.hpp"
#include "dji_motor.hpp"
#include "event_bus.hpp"
#include "topic_bus.hpp"

namespace {

bi::ChassisController g_chassis;

uint32_t NowMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

void InsTaskEntry(void const *) {
    for (;;) {
        g_chassis.StepIns(NowMs());
        osDelay(1);
    }
}

void ChassisTaskEntry(void const *) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_us = bsp_dwt_now_us();
    for (;;) {
        const uint64_t now_us = bsp_dwt_now_us();
        const float dt_s = static_cast<float>(now_us - last_us) * 1e-6f;
        last_us = now_us;
        jf::Daemon::Poll();
        g_chassis.StepControl(static_cast<uint32_t>(now_us / 1000u), dt_s);
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<TickType_t>(now - wake) >= pdMS_TO_TICKS(1u))
            wake = now;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1u));
    }
}

void BoardCommTaskEntry(void const *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        g_chassis.StepBoardComm(NowMs());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2u));
    }
}

void AuxTaskEntry(void const *) {
    for (;;) {
        g_chassis.StepAux(NowMs());
        osDelay(10);
    }
}

} // namespace

volatile bi::EmberProbeChassisView g_emberprobe_chassis{};

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(NowMs);
    jf::DjiMotor::ResetRegistry();

    g_chassis.Init(false);

    osThreadDef(INS_TASK, InsTaskEntry, osPriorityRealtime, 0, 512);
    (void)osThreadCreate(osThread(INS_TASK), nullptr);

    osThreadDef(CHASSIS_TASK, ChassisTaskEntry, osPriorityHigh, 0, 1024);
    (void)osThreadCreate(osThread(CHASSIS_TASK), nullptr);

    osThreadDef(BOARD_COMM, BoardCommTaskEntry, osPriorityAboveNormal, 0, 512);
    (void)osThreadCreate(osThread(BOARD_COMM), nullptr);

    osThreadDef(AUX_TASK, AuxTaskEntry, osPriorityNormal, 0, 512);
    (void)osThreadCreate(osThread(AUX_TASK), nullptr);
}
