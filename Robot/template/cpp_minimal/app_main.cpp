/**
 * @file app_main.cpp
 * @brief C++17 零堆电控示范节点：展示 jf:: 模板底盘/云台/功率/电机多态/Topic/CLI 完整接入范式。
 */

#include <array>
#include <cstdint>

extern "C" {
#include "board_cfg.h"
#include "bsp_dwt.h"
}

#include "jf.hpp"

namespace {

enum TopicId : jf::TopicId {
    kTopicChassisCmd = 1u,
};

struct ChassisCmdMsg {
    float vx;
    float vy;
    float wz;
};

class DemoRobot {
public:
    void Init() noexcept {
        bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
        jf::TopicBus::Init();
        jf::EventBus::Init();
        jf::Daemon::Init([]() -> uint32_t {
            return static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
        });
        jf::DjiMotor::ResetRegistry();

        (void)cmd_pub_.Register(kTopicChassisCmd);
        (void)cmd_sub_.Register(kTopicChassisCmd);

        jf::Chassis<jf::Omni4Kin>::Config ch_cfg{};
        ch_cfg.kin.layout = jf::Omni4Layout::X45;
        ch_cfg.kin.wheel_radius_m = 0.075f;
        ch_cfg.kin.half_wheelbase_m = 0.20f;
        ch_cfg.kin.half_track_m = 0.20f;
        ch_cfg.max_vx_m_s = 3.0f;
        ch_cfg.max_vy_m_s = 3.0f;
        ch_cfg.max_wz_rad_s = 6.0f;
        ch_cfg.follow_pid.kp = 4.0f;
        ch_cfg.follow_pid.max_out = 6.0f;
        (void)chassis_.Init(ch_cfg);

        for (uint8_t i = 0u; i < 4u; ++i) {
            jf::DjiMotorConfig mcfg{};
            mcfg.bus = BSP_CAN_BUS_1;
            mcfg.motor_id = static_cast<uint8_t>(i + 1u);
            mcfg.type = jf::DjiMotorType::M3508;
            mcfg.gear_ratio = 19.2032f;
            mcfg.daemon_timeout_ms = 100u;
            mcfg.daemon_group = 1u;
            (void)wheels_[i].Init(mcfg);
        }
        chassis_.BindWheelMotors({&wheels_[0], &wheels_[1], &wheels_[2], &wheels_[3]});

        (void)arbiter_.Init(jf::CmdArbiterConfig{});
        (void)cli_.Init(nullptr, nullptr, false);
        (void)cli_.RegisterMember<DemoRobot, &DemoRobot::OnStatusCmd>(
            "status", "show robot status", this);
        (void)logger_.Info("robot", "cpp_minimal initialized");
    }

    int OnStatusCmd(jf::Cli &cli, int, char **) noexcept {
        cli.Puts("OK\r\n");
        return 0;
    }

private:
    jf::TopicPub<ChassisCmdMsg> cmd_pub_{};
    jf::TopicSub<ChassisCmdMsg> cmd_sub_{};
    jf::Chassis<jf::Omni4Kin> chassis_{};
    std::array<jf::DjiMotor, 4> wheels_{};
    jf::CmdArbiter arbiter_{};
    jf::Cli cli_{};
    jf::Logger<8> logger_{};
};

DemoRobot g_robot;

} // namespace

extern "C" void jf_app_init(void) { g_robot.Init(); }
