/**
 * @file unitree_motor.hpp
 * @brief 宇树 GO-M8010-6 关节电机 RS485 协议编解码与驱动（17B 下行 / 16B 上行 + CRC16-CCITT）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_rs485.h"
#include "bsp_status.h"

namespace jf {

inline constexpr std::size_t kUnitreeGoTxLen = 17u;
inline constexpr std::size_t kUnitreeGoRxLen = 16u;

enum class UnitreeGoMode : uint8_t {
    Lock = 0u,
    Foc = 1u,
    Calibrate = 2u
};

struct UnitreeGoCmd {
    uint8_t motor_id{0u}; /* 0..14（15 为广播） */
    uint8_t mode{0u};     /* 0=锁定, 1=FOC 闭环, 2=开环校准 */
    float torque_nm{0.0f}; /* 前馈转矩 [N·m]（电机侧） */
    float vel_rad_s{0.0f}; /* 目标角速度 [rad/s] */
    float pos_rad{0.0f};   /* 目标位置 [rad] */
    float kp{0.0f};        /* 位置刚度 [0 .. 25.599] */
    float kd{0.0f};        /* 速度阻尼 [0 .. 25.599] */
};

struct UnitreeGoState {
    uint8_t motor_id{0u};
    uint8_t mode{0u};
    uint8_t error_code{0u};
    int8_t temp_c{0};
    float torque_nm{0.0f};
    float vel_rad_s{0.0f};
    float pos_rad{0.0f};
    uint16_t foot_force{0u};
    bool valid{false};
};

class UnitreeMotor {
public:
    UnitreeMotor() noexcept = default;
    UnitreeMotor(const UnitreeMotor &) = delete;
    UnitreeMotor &operator=(const UnitreeMotor &) = delete;

    /* 纯协议打包与校验解包（支持直接主机单测或配合 bsp_rs485 收发）。 */
    static bool PackCmd(const UnitreeGoCmd &cmd, uint8_t out_frame[kUnitreeGoTxLen]) noexcept;
    static bool ParseResp(const uint8_t frame[kUnitreeGoRxLen], UnitreeGoState &out) noexcept;
    static bsp_status_t Send(bsp_rs485_t *rs485, const UnitreeGoCmd &cmd) noexcept;

    bsp_status_t Init(bsp_rs485_t *rs485, uint8_t motor_id) noexcept;
    bsp_status_t SendCmd(const UnitreeGoCmd &cmd) noexcept;
    bool ParseFrame(const uint8_t frame[kUnitreeGoRxLen]) noexcept;
    UnitreeGoState GetState() const noexcept { return state_; }
    uint8_t MotorId() const noexcept { return motor_id_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    bsp_rs485_t *rs485_{nullptr};
    uint8_t motor_id_{0u};
    UnitreeGoState state_{};
    bool initialized_{false};
};

} // namespace jf
