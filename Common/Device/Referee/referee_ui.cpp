/**
 * @file referee_ui.cpp
 * @brief RoboMaster 裁判系统自定义 UI 引擎实现（脏标记合并 + 最优 {1,2,5,7} 组包 + 30 Hz 调度）。
 */

#include "referee_ui.hpp"

#include <cmath>
#include <cstring>

namespace jf {

namespace {

inline constexpr uint16_t kUiSubcmdDelete = 0x0100u;
inline constexpr uint16_t kUiSubcmdDraw1 = 0x0101u;
inline constexpr uint16_t kUiSubcmdDraw2 = 0x0102u;
inline constexpr uint16_t kUiSubcmdDraw5 = 0x0103u;
inline constexpr uint16_t kUiSubcmdDraw7 = 0x0104u;
inline constexpr uint16_t kUiSubcmdDrawStr = 0x0110u;

uint32_t ClampU32(uint32_t v, uint32_t max_v) noexcept
{
    return (v > max_v) ? max_v : v;
}

void PackNumBits(RefereeUiFigure &f, int32_t raw_val) noexcept
{
    const auto u = static_cast<uint32_t>(raw_val);
    f.detail_c = u & 0x3FFu;
    f.detail_d = (u >> 10) & 0x7FFu;
    f.detail_e = (u >> 21) & 0x7FFu;
}

/* 选择单帧最优打包图元容量（{1, 2, 5, 7} 对应官方子命令 0x0101..0x0104）。 */
uint8_t ChooseBatchSize(uint8_t dirty_count, uint16_t &sub_cmd_out) noexcept
{
    if (dirty_count >= 6u)
    {
        sub_cmd_out = kUiSubcmdDraw7;
        return 7u;
    }
    if (dirty_count >= 3u)
    {
        sub_cmd_out = kUiSubcmdDraw5;
        return 5u;
    }
    if (dirty_count == 2u)
    {
        sub_cmd_out = kUiSubcmdDraw2;
        return 2u;
    }
    sub_cmd_out = kUiSubcmdDraw1;
    return 1u;
}

} // namespace

uint16_t RefereeUi::ClientIdFromRobot(uint16_t robot_id) noexcept
{
    if (robot_id >= 1u && robot_id <= 11u)
        return static_cast<uint16_t>(0x0100u + robot_id);
    if (robot_id >= 101u && robot_id <= 111u)
        return static_cast<uint16_t>(0x0164u + (robot_id - 100u));
    return 0u;
}

bool RefereeUi::Init(uint16_t sender_id, RefereeUiTxFn tx_fn, void *tx_ctx) noexcept
{
    if (tx_fn == nullptr)
        return false;

    *this = RefereeUi{};
    sender_id_ = sender_id;
    client_id_ = ClientIdFromRobot(sender_id);
    tx_fn_ = tx_fn;
    tx_ctx_ = tx_ctx;
    initialized_ = true;
    return true;
}

bsp_status_t RefereeUi::BoundTxThunk(const uint8_t *frame, uint16_t len, void *ctx) noexcept
{
    auto *ui = static_cast<RefereeUi *>(ctx);
    if (ui == nullptr || ui->bound_referee_ == nullptr)
        return BSP_ERR_INVALID_ARG;
    return ui->bound_referee_->SendRaw(frame, len, ui->bound_tx_mode_);
}

bool RefereeUi::InitWithReferee(Referee &ref, bsp_uart_tx_mode_t tx_mode) noexcept
{
    const RefereeState st = ref.State();
    if (!Init(st.robot_status.robot_id, BoundTxThunk, this))
        return false;
    bound_referee_ = &ref;
    bound_tx_mode_ = tx_mode;
    return true;
}

void RefereeUi::SetRobotId(uint16_t sender_id) noexcept
{
    sender_id_ = sender_id;
    client_id_ = ClientIdFromRobot(sender_id);
}

void RefereeUi::ForceRedrawAll() noexcept
{
    for (uint8_t i = 0u; i < kRefereeUiMaxGraphics; ++i)
    {
        if (graphics_[i].used && !graphics_[i].pending_delete)
        {
            graphics_[i].created = false;
            graphics_[i].dirty = true;
        }
    }
    for (uint8_t i = 0u; i < kRefereeUiMaxChars; ++i)
    {
        if (chars_[i].used && !chars_[i].pending_delete)
        {
            chars_[i].created = false;
            chars_[i].dirty = true;
        }
    }
}

void RefereeUi::RequestDelete(RefereeUiDelType del_type, uint8_t layer) noexcept
{
    delete_pending_ = true;
    delete_type_ = del_type;
    delete_layer_ = static_cast<uint8_t>(ClampU32(layer, 9u));
}

RefereeUi::GraphicSlot *RefereeUi::FindOrAllocGraphic(const char name[3]) noexcept
{
    int8_t free_idx = -1;
    for (uint8_t i = 0u; i < kRefereeUiMaxGraphics; ++i)
    {
        if (graphics_[i].used && std::memcmp(graphics_[i].fig.name, name, 3u) == 0)
            return &graphics_[i];
        if (!graphics_[i].used && free_idx < 0)
            free_idx = static_cast<int8_t>(i);
    }
    if (free_idx < 0)
        return nullptr;

    GraphicSlot &slot = graphics_[static_cast<uint8_t>(free_idx)];
    slot = {};
    std::memcpy(slot.fig.name, name, 3u);
    slot.used = true;
    return &slot;
}

bool RefereeUi::CommitGraphic(const char name[3], const RefereeUiFigure &fig) noexcept
{
    if (!initialized_ || name == nullptr)
        return false;

    GraphicSlot *slot = FindOrAllocGraphic(name);
    if (slot == nullptr)
        return false;

    RefereeUiFigure next = fig;
    std::memcpy(next.name, name, 3u);
    next.op_type = static_cast<uint32_t>(slot->created ? RefereeUiOp::Modify : RefereeUiOp::Add);

    if (!slot->created || slot->pending_delete || std::memcmp(&slot->fig, &next, sizeof(next)) != 0)
    {
        slot->fig = next;
        slot->pending_delete = false;
        slot->dirty = true;
    }
    return true;
}

bool RefereeUi::SetLine(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                        uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Line);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(x0, 2047u);
    f.start_y = ClampU32(y0, 2047u);
    f.detail_d = ClampU32(x1, 2047u);
    f.detail_e = ClampU32(y1, 2047u);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetRect(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                        uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Rect);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(x0, 2047u);
    f.start_y = ClampU32(y0, 2047u);
    f.detail_d = ClampU32(x1, 2047u);
    f.detail_e = ClampU32(y1, 2047u);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetCircle(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                          uint16_t cx, uint16_t cy, uint16_t radius) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Circle);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(cx, 2047u);
    f.start_y = ClampU32(cy, 2047u);
    f.detail_c = ClampU32(radius, 1023u);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetEllipse(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                           uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Ellipse);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(cx, 2047u);
    f.start_y = ClampU32(cy, 2047u);
    f.detail_d = ClampU32(rx, 2047u);
    f.detail_e = ClampU32(ry, 2047u);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetArc(const char name[3], uint8_t layer, RefereeUiColor color, uint16_t width,
                       uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry,
                       uint16_t start_deg, uint16_t end_deg) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Arc);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.width = ClampU32(width, 1023u);
    f.detail_a = ClampU32(start_deg % 360u, 360u);
    f.detail_b = ClampU32(end_deg % 360u, 360u);
    f.start_x = ClampU32(cx, 2047u);
    f.start_y = ClampU32(cy, 2047u);
    f.detail_d = ClampU32(rx, 2047u);
    f.detail_e = ClampU32(ry, 2047u);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetInt(const char name[3], uint8_t layer, RefereeUiColor color,
                       uint16_t font_size, uint16_t width,
                       uint16_t x, uint16_t y, int32_t value) noexcept
{
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Int);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.detail_a = ClampU32(font_size, 511u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(x, 2047u);
    f.start_y = ClampU32(y, 2047u);
    PackNumBits(f, value);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetFloat(const char name[3], uint8_t layer, RefereeUiColor color,
                         uint16_t font_size, uint16_t width,
                         uint16_t x, uint16_t y, float value) noexcept
{
    /* 官方协议规定浮点图形以实际值乘 1000 后的 32 位有符号整数传输。 */
    const auto scaled = std::isfinite(value) ? static_cast<int32_t>(std::lrintf(value * 1000.0f)) : 0;
    RefereeUiFigure f{};
    f.shape_type = static_cast<uint32_t>(RefereeUiShape::Float);
    f.layer = ClampU32(layer, 9u);
    f.color = ClampU32(static_cast<uint32_t>(color), 8u);
    f.detail_a = ClampU32(font_size, 511u);
    f.width = ClampU32(width, 1023u);
    f.start_x = ClampU32(x, 2047u);
    f.start_y = ClampU32(y, 2047u);
    PackNumBits(f, scaled);
    return CommitGraphic(name, f);
}

bool RefereeUi::SetChar(const char name[3], uint8_t layer, RefereeUiColor color,
                        uint16_t font_size, uint16_t width,
                        uint16_t x, uint16_t y, const char *text) noexcept
{
    if (!initialized_ || name == nullptr || text == nullptr)
        return false;

    int8_t free_idx = -1;
    CharSlot *slot = nullptr;
    for (uint8_t i = 0u; i < kRefereeUiMaxChars; ++i)
    {
        if (chars_[i].used && std::memcmp(chars_[i].fig.name, name, 3u) == 0)
        {
            slot = &chars_[i];
            break;
        }
        if (!chars_[i].used && free_idx < 0)
            free_idx = static_cast<int8_t>(i);
    }

    if (slot == nullptr)
    {
        if (free_idx < 0)
            return false;
        slot = &chars_[static_cast<uint8_t>(free_idx)];
        *slot = {};
        slot->used = true;
    }

    char next_text[kRefereeUiMaxTextLen]{};
    const std::size_t tlen = std::strlen(text);
    const std::size_t copy_len = (tlen > kRefereeUiMaxTextLen) ? kRefereeUiMaxTextLen : tlen;
    std::memcpy(next_text, text, copy_len);

    RefereeUiFigure next_fig{};
    std::memcpy(next_fig.name, name, 3u);
    next_fig.op_type = static_cast<uint32_t>(slot->created ? RefereeUiOp::Modify : RefereeUiOp::Add);
    next_fig.shape_type = static_cast<uint32_t>(RefereeUiShape::Char);
    next_fig.layer = ClampU32(layer, 9u);
    next_fig.color = ClampU32(static_cast<uint32_t>(color), 8u);
    next_fig.detail_a = ClampU32(font_size, 511u);
    next_fig.detail_b = static_cast<uint32_t>(copy_len);
    next_fig.width = ClampU32(width, 1023u);
    next_fig.start_x = ClampU32(x, 2047u);
    next_fig.start_y = ClampU32(y, 2047u);

    if (!slot->created || slot->pending_delete ||
        std::memcmp(&slot->fig, &next_fig, sizeof(next_fig)) != 0 ||
        std::memcmp(slot->text, next_text, sizeof(next_text)) != 0)
    {
        slot->fig = next_fig;
        std::memcpy(slot->text, next_text, sizeof(next_text));
        slot->pending_delete = false;
        slot->dirty = true;
    }
    return true;
}

bool RefereeUi::RemoveGraphic(const char name[3]) noexcept
{
    if (name == nullptr)
        return false;
    for (uint8_t i = 0u; i < kRefereeUiMaxGraphics; ++i)
    {
        if (graphics_[i].used && std::memcmp(graphics_[i].fig.name, name, 3u) == 0)
        {
            graphics_[i].fig.op_type = static_cast<uint32_t>(RefereeUiOp::Delete);
            graphics_[i].pending_delete = true;
            graphics_[i].dirty = true;
            return true;
        }
    }
    return false;
}

bool RefereeUi::RemoveChar(const char name[3]) noexcept
{
    if (name == nullptr)
        return false;
    for (uint8_t i = 0u; i < kRefereeUiMaxChars; ++i)
    {
        if (chars_[i].used && std::memcmp(chars_[i].fig.name, name, 3u) == 0)
        {
            chars_[i].fig.op_type = static_cast<uint32_t>(RefereeUiOp::Delete);
            chars_[i].pending_delete = true;
            chars_[i].dirty = true;
            return true;
        }
    }
    return false;
}

bool RefereeUi::Poll(uint32_t now_ms) noexcept
{
    if (!initialized_ || tx_fn_ == nullptr)
        return false;

    if (bound_referee_ != nullptr)
    {
        const RefereeState rst = bound_referee_->State();
        if (rst.robot_status.robot_id != 0u && rst.robot_status.robot_id != sender_id_)
            SetRobotId(rst.robot_status.robot_id);
    }

    if (client_id_ == 0u)
        return false;

    /* 精确 30 Hz 发包节拍（34/33/33 ms 轮换）。 */
    const uint32_t min_interval = (pace_phase_ == 0u) ? 34u : 33u;
    if (has_sent_ && (now_ms - last_tx_ms_) < min_interval)
        return false;

    uint8_t frame[140]{};

    /* 优先处理删除图层/清屏请求。 */
    if (delete_pending_)
    {
        const uint8_t payload[2]{static_cast<uint8_t>(delete_type_), delete_layer_};
        const uint16_t flen = Referee::PackInteractive(seq_, kUiSubcmdDelete,
                                                       sender_id_, client_id_,
                                                       payload, static_cast<uint16_t>(sizeof(payload)),
                                                       frame, sizeof(frame));
        if (flen == 0u || tx_fn_(frame, flen, tx_ctx_) != BSP_OK)
            return false;

        delete_pending_ = false;
        seq_ += 1u;
        last_tx_ms_ = now_ms;
        pace_phase_ = static_cast<uint8_t>((pace_phase_ + 1u) % 3u);
        has_sent_ = true;
        return true;
    }

    /* 统计待发脏图形数量并收集至多 7 个。 */
    uint8_t dirty_indices[7]{};
    uint8_t dirty_total = 0u;
    uint8_t picked = 0u;
    for (uint8_t step = 0u; step < kRefereeUiMaxGraphics; ++step)
    {
        const auto idx = static_cast<uint8_t>((graphic_cursor_ + step) % kRefereeUiMaxGraphics);
        if (graphics_[idx].used && graphics_[idx].dirty)
        {
            dirty_total += 1u;
            if (picked < 7u)
                dirty_indices[picked++] = idx;
        }
    }

    if (dirty_total > 0u)
    {
        uint16_t sub_cmd = kUiSubcmdDraw1;
        const uint8_t batch = ChooseBatchSize(dirty_total, sub_cmd);
        const uint8_t send_cnt = (picked < batch) ? picked : batch;

        RefereeUiFigure figs[7]{};
        for (uint8_t i = 0u; i < send_cnt; ++i)
        {
            GraphicSlot &slot = graphics_[dirty_indices[i]];
            figs[i] = slot.fig;
            const RefereeUiOp op = slot.pending_delete
                                       ? RefereeUiOp::Delete
                                       : (slot.created ? RefereeUiOp::Modify : RefereeUiOp::Add);
            figs[i].op_type = static_cast<uint32_t>(op);
        }

        const uint16_t flen = Referee::PackInteractive(
            seq_, sub_cmd, sender_id_, client_id_,
            reinterpret_cast<const uint8_t *>(figs),
            static_cast<uint16_t>(batch * sizeof(RefereeUiFigure)),
            frame, sizeof(frame));
        if (flen == 0u || tx_fn_(frame, flen, tx_ctx_) != BSP_OK)
            return false;

        for (uint8_t i = 0u; i < send_cnt; ++i)
        {
            GraphicSlot &slot = graphics_[dirty_indices[i]];
            slot.dirty = false;
            if (slot.pending_delete)
            {
                slot.used = false;
                slot.created = false;
                slot.pending_delete = false;
            }
            else
            {
                slot.created = true;
                slot.fig.op_type = static_cast<uint32_t>(RefereeUiOp::Modify);
            }
        }

        graphic_cursor_ = static_cast<uint8_t>((dirty_indices[send_cnt - 1u] + 1u) % kRefereeUiMaxGraphics);
        seq_ += 1u;
        last_tx_ms_ = now_ms;
        pace_phase_ = static_cast<uint8_t>((pace_phase_ + 1u) % 3u);
        has_sent_ = true;
        return true;
    }

    /* 轮询发送待更新字符图元。 */
    for (uint8_t step = 0u; step < kRefereeUiMaxChars; ++step)
    {
        const auto idx = static_cast<uint8_t>((char_cursor_ + step) % kRefereeUiMaxChars);
        CharSlot &slot = chars_[idx];
        if (!slot.used || !slot.dirty)
            continue;

        uint8_t payload[sizeof(RefereeUiFigure) + kRefereeUiMaxTextLen]{};
        RefereeUiFigure fig = slot.fig;
        const RefereeUiOp op = slot.pending_delete
                                   ? RefereeUiOp::Delete
                                   : (slot.created ? RefereeUiOp::Modify : RefereeUiOp::Add);
        fig.op_type = static_cast<uint32_t>(op);
        std::memcpy(payload, &fig, sizeof(fig));
        std::memcpy(payload + sizeof(fig), slot.text, kRefereeUiMaxTextLen);

        const uint16_t flen = Referee::PackInteractive(
            seq_, kUiSubcmdDrawStr, sender_id_, client_id_,
            payload, static_cast<uint16_t>(sizeof(payload)),
            frame, sizeof(frame));
        if (flen == 0u || tx_fn_(frame, flen, tx_ctx_) != BSP_OK)
            return false;

        slot.dirty = false;
        if (slot.pending_delete)
        {
            slot.used = false;
            slot.created = false;
            slot.pending_delete = false;
        }
        else
        {
            slot.created = true;
        }

        char_cursor_ = static_cast<uint8_t>((idx + 1u) % kRefereeUiMaxChars);
        seq_ += 1u;
        last_tx_ms_ = now_ms;
        pace_phase_ = static_cast<uint8_t>((pace_phase_ + 1u) % 3u);
        has_sent_ = true;
        return true;
    }

    return false;
}

} // namespace jf
