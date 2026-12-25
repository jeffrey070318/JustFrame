/**
 * @file referee.hpp
 * @brief RoboMaster 裁判系统串口流式解包驱动（115200 bps 8N1，SOF 0xA5 + CRC8 + CRC16）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint8_t kRefereeSof = 0xA5u;
inline constexpr uint16_t kRefereeHeaderLen = 5u;
inline constexpr uint16_t kRefereeCmdIdLen = 2u;
inline constexpr uint16_t kRefereeTailLen = 2u;
inline constexpr uint16_t kRefereeDataOffset = 7u;
inline constexpr uint16_t kRefereeMaxFrameLen = 160u;

enum class RefereeCmdId : uint16_t {
    GameStatus = 0x0001u,
    GameResult = 0x0002u,
    RobotHp = 0x0003u,
    EventData = 0x0101u,
    RefereeWarning = 0x0104u,
    DartInfo = 0x0105u,
    RobotStatus = 0x0201u,
    PowerHeat = 0x0202u,
    RobotPos = 0x0203u,
    RobotBuff = 0x0204u,
    RobotHurt = 0x0206u,
    ShootData = 0x0207u,
    Projectile = 0x0208u,
    RfidStatus = 0x0209u,
    Interactive = 0x0301u,
    CustomCtrl = 0x0302u,
    VtmRemote = 0x0304u,
};

#pragma pack(push, 1)

/* 0x0001 比赛状态数据（11 字节）。 */
struct RefereeGameStatus {
    uint8_t game_type_and_progress{0u};
    uint16_t stage_remain_time_s{0u};
    uint64_t sync_timestamp{0u};
};

/* 0x0003 机器人血量数据（RM2027 24 字节）。 */
struct RefereeRobotHp {
    uint16_t ally_1_hp{0u};
    uint16_t reserved{0u};
    uint16_t ally_3_hp{0u};
    uint16_t ally_4_hp{0u};
    int16_t damage_diff{0};
    uint16_t ally_7_hp{0u};
    uint16_t outpost_r_hp{0u};
    uint16_t ally_base_hp{0u};
    uint16_t outpost_b_hp{0u};
    uint16_t enemy_base_hp{0u};
    uint16_t ally_control_degree{0u};
    uint16_t enemy_control_degree{0u};
};

/* 0x0201 机器人性能体系数据（RM2027 为 17 字节，兼容 RM2024~2026 的 13 字节帧）。 */
struct RefereeRobotStatus {
    uint8_t robot_id{0u};
    uint8_t robot_level{0u};
    uint16_t current_hp{0u};
    uint16_t maximum_hp{0u};
    uint16_t shooter_cooling_value{0u};
    uint16_t shooter_heat_limit{0u};
    uint16_t chassis_power_limit_w{0u};
    float bullet_speed_limit_m_s{0.0f};
    uint8_t power_output_bits{0u}; /* bit0:gimbal, bit1:chassis, bit2:shooter */
};

/* 0x0202 实时底盘缓冲能量和射击热量数据（RM2024 为 16B，RM2025/2026 为 14B）。 */
struct RefereePowerHeat {
    uint16_t chassis_voltage_mv{0u};
    uint16_t chassis_current_ma{0u};
    float chassis_power_w{0.0f};
    uint16_t buffer_energy_j{0u};
    uint16_t shooter_17mm_1_heat{0u};
    uint16_t shooter_17mm_2_heat{0u};
    uint16_t shooter_42mm_heat{0u};
};

/* 0x0203 机器人位置数据（RM2025/2026 为 12B，RM2024 含 4B 保留为 16B）。 */
struct RefereeRobotPos {
    float x_m{0.0f};
    float y_m{0.0f};
    float angle_deg{0.0f};
    float reserved{0.0f};
};

/* 0x0206 伤害状态数据（RM2027 为 7 字节，兼容旧版 1 字节）。 */
struct RefereeHurt {
    uint8_t armor_and_type{0u};
    uint16_t hit_sequence{0u};
    int16_t hit_pos_x{0};
    int16_t hit_pos_y{0};
};

/* 0x0207 实时射击数据（7 字节）。 */
struct RefereeShoot {
    uint8_t bullet_type{0u};
    uint8_t shooter_id{0u};
    uint8_t launching_freq_hz{0u};
    float initial_speed_m_s{0.0f};
};

/* 0x0208 允许发弹量数据（RM2025/2026 为 8B，RM2024 前 6B 兼容）。 */
struct RefereeProjectile {
    uint16_t allowance_17mm{0u};
    uint16_t allowance_42mm{0u};
    uint16_t remaining_gold{0u};
    uint16_t allowance_17mm_store{0u};
};

/* 0x0204 机器人增益与剩余能量数据（RM2025/2026 为 8B，RM2024 6B 兼容）。 */
struct RefereeBuff {
    uint8_t recovery_buff{0u};
    uint16_t cooling_buff{0u};
    uint8_t defence_buff{0u};
    uint8_t vulnerability_buff{0u};
    uint16_t attack_buff{0u};
    uint8_t remaining_energy_bits{0u};
};

/* 0x0209 机器人 RFID 状态（RM2027 为 6B，兼容 RM2025/2026 的 5B 与 RM2024 的 4B）。 */
struct RefereeRfid {
    uint32_t rfid_bits{0u};
    uint16_t rfid_bits_ext{0u};
};

/* 0x0302 自定义控制器交互数据（30 字节）。 */
struct RefereeCustomCtrl {
    uint8_t data[30]{};
};

/* 0x0304 图传链路键鼠控制数据（12 字节）。 */
struct RefereeVtmRemote {
    int16_t mouse_x{0};
    int16_t mouse_y{0};
    int16_t mouse_z{0};
    int8_t left_button{0};
    int8_t right_button{0};
    uint16_t key_bits{0u};
    uint16_t reserved{0u};
};

#pragma pack(pop)

static_assert(sizeof(RefereeGameStatus) == 11u, "0x0001 结构体长度不符");
static_assert(sizeof(RefereeRobotHp) == 24u, "0x0003 结构体长度不符");
static_assert(sizeof(RefereeRobotStatus) == 17u, "0x0201 结构体长度不符");
static_assert(sizeof(RefereePowerHeat) == 16u, "0x0202 结构体长度不符");
static_assert(sizeof(RefereeRobotPos) == 16u, "0x0203 结构体长度不符");
static_assert(sizeof(RefereeHurt) == 7u, "0x0206 结构体长度不符");
static_assert(sizeof(RefereeShoot) == 7u, "0x0207 结构体长度不符");
static_assert(sizeof(RefereeProjectile) == 8u, "0x0208 结构体长度不符");
static_assert(sizeof(RefereeBuff) == 8u, "0x0204 结构体长度不符");
static_assert(sizeof(RefereeRfid) == 6u, "0x0209 结构体长度不符");
static_assert(sizeof(RefereeCustomCtrl) == 30u, "0x0302 结构体长度不符");
static_assert(sizeof(RefereeVtmRemote) == 12u, "0x0304 结构体长度不符");

/* 可选扩展帧回调：所有通过 CRC16 的合法帧均会通知，便于兵种按需处理自定义交互帧。 */
using RefereeFrameCb = void (*)(uint16_t cmd_id, const uint8_t *payload,
                                uint16_t payload_len, void *ctx);

struct RefereeState {
    RefereeGameStatus game_status{};
    RefereeRobotHp robot_hp{};
    RefereeRobotStatus robot_status{};
    RefereePowerHeat power_heat{};
    RefereeRobotPos robot_pos{};
    RefereeHurt hurt{};
    RefereeShoot shoot{};
    RefereeProjectile projectile{};
    RefereeBuff buff{};
    RefereeRfid rfid{};
    RefereeCustomCtrl custom_ctrl{};
    RefereeVtmRemote vtm_remote{};
    uint32_t game_status_seq{0u};
    uint32_t robot_status_seq{0u};
    uint32_t power_heat_seq{0u};
    uint32_t shoot_data_seq{0u};
    uint32_t custom_ctrl_seq{0u};
    uint32_t vtm_remote_seq{0u};
    uint32_t game_status_ms{0u};
    uint32_t robot_status_ms{0u};
    uint32_t power_heat_ms{0u};
    uint32_t shoot_data_ms{0u};
    uint32_t rx_frame_count{0u};
    uint32_t last_rx_ms{0u};
    bool online{false};
};

struct RefereeConfig {
    bsp_uart_port_t port{BSP_UART_1};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
    RefereeFrameCb frame_cb{nullptr};
    void *ctx{nullptr};
};

class Referee {
public:
    /* 打开串口并自动覆写为 115200 bps 8N1，启动 DMA 空闲接收。 */
    bsp_status_t Init(const RefereeConfig &cfg) noexcept;

    /* 流式喂入字节流并解包，返回本次成功校验并解析的合法帧数量。 */
    uint16_t FeedBytes(const uint8_t *data, std::size_t len, uint32_t now_ms) noexcept;

    /* 原子读取最新一致裁判状态快照。 */
    RefereeState State() const noexcept;
    bool IsOnline() const noexcept { return State().online; }

    /* 通过裁判串口发送已组包数据（供自定义 UI 调度器或车间通信使用）。 */
    bsp_status_t SendRaw(const uint8_t *data, uint16_t len,
                         bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept;

    /* 打包 0x0301 机器人交互完整帧（含 SOF/CRC8/6B 交互头/载荷/CRC16），返回总帧长，失败返回 0。 */
    static uint16_t PackInteractive(uint8_t seq, uint16_t sub_cmd_id,
                                    uint16_t sender_id, uint16_t receiver_id,
                                    const uint8_t *payload, uint16_t payload_len,
                                    uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 打包哨兵自主决策 0x0120 交互帧（receiver_id 固定 0x8080）。 */
    static uint16_t PackSentryDecision(uint8_t seq, uint16_t sender_id, uint32_t decision_bits,
                                       uint8_t *out_buf, std::size_t out_cap) noexcept;

private:
    static void UartRxThunk(const uint8_t *data, uint16_t len, void *ctx) noexcept;
    void OnUartRx(const uint8_t *data, uint16_t len) noexcept;
    void DispatchFrame(const uint8_t *frame, uint16_t payload_len, uint32_t now_ms) noexcept;

    RefereeConfig cfg_{};
    bsp_uart_dev_t *uart_{nullptr};
    DaemonDev *daemon_{nullptr};
    RefereeState state_{};
    uint8_t rx_buf_[kRefereeMaxFrameLen]{};
    uint16_t rx_len_{0u};
    bool initialized_{false};
};

} // namespace jf
