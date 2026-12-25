/**
 * @file referee_ui.hpp
 * @brief RoboMaster 裁判系统客户端自定义 UI 绘制与 30 Hz 公平调度引擎（脏标记去重 + {1,2,5,7} 组包）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "bsp_status.h"
#include "referee.hpp"

namespace jf {

inline constexpr uint8_t kRefereeUiMaxGraphics = 32u;
inline constexpr uint8_t kRefereeUiMaxChars = 8u;
inline constexpr std::size_t kRefereeUiMaxTextLen = 30u;

enum class RefereeUiOp : uint8_t {
    Nop = 0u,
    Add = 1u,
    Modify = 2u,
    Delete = 3u,
};

enum class RefereeUiShape : uint8_t {
    Line = 0u,
    Rect = 1u,
    Circle = 2u,
    Ellipse = 3u,
    Arc = 4u,
    Float = 5u,
    Int = 6u,
    Char = 7u,
};

enum class RefereeUiColor : uint8_t {
    Team = 0u,
    Yellow = 1u,
    Green = 2u,
    Orange = 3u,
    Purple = 4u,
    Pink = 5u,
    Cyan = 6u,
    Black = 7u,
    White = 8u,
};

enum class RefereeUiDelType : uint8_t {
    None = 0u,
    Layer = 1u,
    All = 2u,
};

#pragma pack(push, 1)
/* 裁判系统官方 15 字节标准图元结构。 */
struct RefereeUiFigure {
    uint8_t name[3];
    uint32_t op_type : 3;
    uint32_t shape_type : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t detail_a : 9;
    uint32_t detail_b : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t detail_c : 10;
    uint32_t detail_d : 11;
    uint32_t detail_e : 11;
};
#pragma pack(pop)

static_assert(sizeof(RefereeUiFigure) == 15u, "RefereeUiFigure 必须为 15 字节");

/* 底层发包回调：返回 BSP_OK 才提交本次脏标记与序号，确保发送失败自动重传。 */
using RefereeUiTxFn = bsp_status_t (*)(const uint8_t *frame, uint16_t len, void *ctx);

class RefereeUi {
public:
    /* 根据机器人 ID 自动换算对应操作手客户端 ID（如红1=1->0x0101，蓝1=101->0x0165）。 */
    static uint16_t ClientIdFromRobot(uint16_t robot_id) noexcept;

    bool Init(uint16_t sender_id, RefereeUiTxFn tx_fn, void *tx_ctx = nullptr) noexcept;

    /* 一键绑定 Referee 发送通道，Poll 时自动同步裁判系统最新 robot_id。 */
    bool InitWithReferee(Referee &ref, bsp_uart_tx_mode_t tx_mode = BSP_UART_TX_DMA) noexcept;
    void SetRobotId(uint16_t sender_id) noexcept;

    /* 标记全部已注册图元为待重绘（客户端重连或按 R 键刷新时调用）。 */
    void ForceRedrawAll() noexcept;

    /* 请求删除指定图层或清空全部 UI。 */
    void RequestDelete(RefereeUiDelType del_type, uint8_t layer) noexcept;

    /* 提交或更新各类图形（按 3 字节 name 自动去重，内容变化才置脏标）。 */
    bool SetLine(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                 uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept;

    bool SetRect(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                 uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept;

    bool SetCircle(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                   uint16_t cx, uint16_t cy, uint16_t radius) noexcept;

    bool SetEllipse(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                    uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry) noexcept;

    bool SetArc(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry,
                uint16_t start_deg, uint16_t end_deg) noexcept;

    bool SetInt(const char name[3], uint8_t layer, RefereeUiColor color,
                uint16_t font_size, uint16_t width,
                uint16_t x, uint16_t y, int32_t value) noexcept;

    bool SetFloat(const char name[3], uint8_t layer, RefereeUiColor color,
                  uint16_t font_size, uint16_t width,
                  uint16_t x, uint16_t y, float value) noexcept;

    bool SetChar(const char name[3], uint8_t layer, RefereeUiColor color,
                 uint16_t font_size, uint16_t width,
                 uint16_t x, uint16_t y, const char *text) noexcept;

    bool RemoveGraphic(const char name[3]) noexcept;
    bool RemoveChar(const char name[3]) noexcept;

    /* 按 30 Hz 节拍调度发送一帧（返回 true 表示本次成功发出了一帧）。 */
    bool Poll(uint32_t now_ms) noexcept;

    uint16_t SenderId() const noexcept { return sender_id_; }
    uint16_t ClientId() const noexcept { return client_id_; }

private:
    struct GraphicSlot {
        RefereeUiFigure fig{};
        bool used{false};
        bool created{false};
        bool dirty{false};
        bool pending_delete{false};
    };

    struct CharSlot {
        RefereeUiFigure fig{};
        char text[kRefereeUiMaxTextLen]{};
        bool used{false};
        bool created{false};
        bool dirty{false};
        bool pending_delete{false};
    };

    static bsp_status_t BoundTxThunk(const uint8_t *frame, uint16_t len, void *ctx) noexcept;
    GraphicSlot *FindOrAllocGraphic(const char name[3]) noexcept;
    bool CommitGraphic(const char name[3], const RefereeUiFigure &fig) noexcept;

    uint16_t sender_id_{0u};
    uint16_t client_id_{0u};
    RefereeUiTxFn tx_fn_{nullptr};
    void *tx_ctx_{nullptr};
    Referee *bound_referee_{nullptr};
    bsp_uart_tx_mode_t bound_tx_mode_{BSP_UART_TX_DMA};
    GraphicSlot graphics_[kRefereeUiMaxGraphics]{};
    CharSlot chars_[kRefereeUiMaxChars]{};
    bool delete_pending_{false};
    RefereeUiDelType delete_type_{RefereeUiDelType::None};
    uint8_t delete_layer_{0u};
    uint8_t seq_{0u};
    uint8_t pace_phase_{0u}; /* 34/33/33 ms 精确 30 Hz 节拍相位 */
    uint32_t last_tx_ms_{0u};
    uint8_t graphic_cursor_{0u};
    uint8_t char_cursor_{0u};
    bool has_sent_{false};
    bool initialized_{false};
};

} // namespace jf
