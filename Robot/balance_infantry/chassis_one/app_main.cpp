/**
 * @file app_main.cpp
 * @brief 轮腿平衡步兵单板底盘单调节点入口（本地 UART5 遥控直驱 6DOF 底盘，跳过滑环通信）。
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
#include "remote_mapper.hpp"
#include "topic_bus.hpp"

namespace {

bi::ChassisController g_chassis;
bi::RemoteMapper g_remote;
uint16_t g_cmd_seq = 0u;

uint32_t NowMs() noexcept {
    return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
}

void InsTaskEntry(void const *) {
    for (;;) {
        g_chassis.StepIns(NowMs());
        osDelay(1);
    }
}

void RemoteTaskEntry(void const *) {
    for (;;) {
        const uint32_t now_ms = NowMs();
        const bi::RemoteInput rc = g_remote.Poll(now_ms);
        bi::ChassisCommand cmd{};
        cmd.sequence = ++g_cmd_seq;
        cmd.timestamp_ms = now_ms;
        cmd.remote_timestamp_ms = now_ms;
        cmd.valid = rc.online;
        cmd.remote_fresh = rc.online;
        cmd.enable = rc.enable_chassis;
        cmd.forward = rc.chassis_forward;
        cmd.turn = rc.chassis_turn;
        cmd.height = rc.chassis_height;
        cmd.work_mode = rc.work_mode;
        cmd.action = rc.action;
        cmd.action_seq = rc.action_seq;
        cmd.stop_seq = rc.stop_seq;
        g_chassis.InjectLocalCommand(cmd);
        osDelay(5);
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

} // namespace

extern "C" void jf_app_init(void) {
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
    jf::TopicBus::Init();
    jf::EventBus::Init();
    jf::Daemon::Init(NowMs);
    jf::DjiMotor::ResetRegistry();

    bi::RemoteMapperConfig rcfg{};
    rcfg.kind = bi::RemoteKind::I6x;
    rcfg.port = BSP_UART_5;
    rcfg.chassis_only = true;
    (void)g_remote.Init(rcfg);

    g_chassis.Init(true);

    osThreadDef(INS_TASK, InsTaskEntry, osPriorityRealtime, 0, 512);
    (void)osThreadCreate(osThread(INS_TASK), nullptr);

    osThreadDef(REMOTE_TASK, RemoteTaskEntry, osPriorityNormal, 0, 512);
    (void)osThreadCreate(osThread(REMOTE_TASK), nullptr);

    osThreadDef(CHASSIS_TASK, ChassisTaskEntry, osPriorityHigh, 0, 1024);
    (void)osThreadCreate(osThread(CHASSIS_TASK), nullptr);
}
