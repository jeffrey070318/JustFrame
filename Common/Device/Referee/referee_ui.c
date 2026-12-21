/**
 * @file referee_ui.c
 * @brief RoboMaster 裁判系统自定义 UI 引擎实现（脏标记合并 + 最优 {1,2,5,7} 组包 + 30 Hz 调度）。
 */

#include "referee_ui.h"
#include "referee.h"
#include <math.h>
#include <string.h>

#define UI_SUBCMD_DELETE   0x0100u
#define UI_SUBCMD_DRAW_1   0x0101u
#define UI_SUBCMD_DRAW_2   0x0102u
#define UI_SUBCMD_DRAW_5   0x0103u
#define UI_SUBCMD_DRAW_7   0x0104u
#define UI_SUBCMD_DRAW_STR 0x0110u

static uint32_t clamp_u32(uint32_t v, uint32_t max_v)
{
    return (v > max_v) ? max_v : v;
}

uint16_t referee_ui_client_id_from_robot(uint16_t robot_id)
{
    if (robot_id >= 1u && robot_id <= 11u)
        return (uint16_t)(0x0100u + robot_id);
    if (robot_id >= 101u && robot_id <= 111u)
        return (uint16_t)(0x0164u + (robot_id - 100u));
    return 0u;
}

bool referee_ui_init(referee_ui_t *ui, uint16_t sender_id, referee_ui_tx_fn_t tx_fn, void *tx_ctx)
{
    if (ui == NULL || tx_fn == NULL)
        return false;
    memset(ui, 0, sizeof(*ui));
    ui->sender_id = sender_id;
    ui->client_id = referee_ui_client_id_from_robot(sender_id);
    ui->tx_fn = tx_fn;
    ui->tx_ctx = tx_ctx;
    ui->initialized = true;
    return true;
}

static bsp_status_t referee_ui_bound_tx(const uint8_t *frame, uint16_t len, void *ctx)
{
    referee_ui_t *ui = (referee_ui_t *)ctx;
    if (ui == NULL || ui->bound_referee == NULL)
        return BSP_ERR_INVALID_ARG;
    return referee_send_raw(ui->bound_referee, frame, len, ui->bound_tx_mode);
}

bool referee_ui_init_with_referee(referee_ui_t *ui, referee_t *ref, bsp_uart_tx_mode_t tx_mode)
{
    if (ui == NULL || ref == NULL)
        return false;
    referee_state_t st;
    referee_get_state(ref, &st);
    if (!referee_ui_init(ui, st.robot_status.robot_id, referee_ui_bound_tx, ui))
        return false;
    ui->bound_referee = ref;
    ui->bound_tx_mode = tx_mode;
    return true;
}

void referee_ui_set_robot_id(referee_ui_t *ui, uint16_t sender_id)
{
    if (ui == NULL)
        return;
    ui->sender_id = sender_id;
    ui->client_id = referee_ui_client_id_from_robot(sender_id);
}

void referee_ui_force_redraw_all(referee_ui_t *ui)
{
    if (ui == NULL)
        return;
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_GRAPHICS; ++i)
    {
        if (ui->graphics[i].used && !ui->graphics[i].pending_delete)
        {
            ui->graphics[i].created = false;
            ui->graphics[i].dirty = true;
        }
    }
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_CHARS; ++i)
    {
        if (ui->chars[i].used && !ui->chars[i].pending_delete)
        {
            ui->chars[i].created = false;
            ui->chars[i].dirty = true;
        }
    }
}

void referee_ui_request_delete(referee_ui_t *ui, referee_ui_del_type_t del_type, uint8_t layer)
{
    if (ui == NULL)
        return;
    ui->delete_pending = true;
    ui->delete_type = del_type;
    ui->delete_layer = (uint8_t)clamp_u32(layer, 9u);
}

static referee_ui_graphic_slot_t *find_or_alloc_graphic(referee_ui_t *ui, const char name[3])
{
    int8_t free_idx = -1;
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_GRAPHICS; ++i)
    {
        if (ui->graphics[i].used && memcmp(ui->graphics[i].fig.name, name, 3u) == 0)
            return &ui->graphics[i];
        if (!ui->graphics[i].used && free_idx < 0)
            free_idx = (int8_t)i;
    }
    if (free_idx < 0)
        return NULL;

    referee_ui_graphic_slot_t *slot = &ui->graphics[(uint8_t)free_idx];
    memset(slot, 0, sizeof(*slot));
    memcpy(slot->fig.name, name, 3u);
    slot->used = true;
    return slot;
}

static bool commit_graphic(referee_ui_t *ui, const char name[3], const referee_ui_figure_t *fig)
{
    if (ui == NULL || !ui->initialized || name == NULL || fig == NULL)
        return false;

    referee_ui_graphic_slot_t *slot = find_or_alloc_graphic(ui, name);
    if (slot == NULL)
        return false;

    referee_ui_figure_t next = *fig;
    memcpy(next.name, name, 3u);
    next.op_type = slot->created ? UI_OP_MODIFY : UI_OP_ADD;

    if (!slot->created || slot->pending_delete || memcmp(&slot->fig, &next, sizeof(next)) != 0)
    {
        slot->fig = next;
        slot->pending_delete = false;
        slot->dirty = true;
    }
    return true;
}

bool referee_ui_set_line(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t width,
                         uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_LINE;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(x0, 2047u);
    f.start_y = clamp_u32(y0, 2047u);
    f.detail_d = clamp_u32(x1, 2047u);
    f.detail_e = clamp_u32(y1, 2047u);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_rect(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t width,
                         uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_RECT;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(x0, 2047u);
    f.start_y = clamp_u32(y0, 2047u);
    f.detail_d = clamp_u32(x1, 2047u);
    f.detail_e = clamp_u32(y1, 2047u);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_circle(referee_ui_t *ui, const char name[3], uint8_t layer,
                           referee_ui_color_t color, uint16_t width,
                           uint16_t cx, uint16_t cy, uint16_t radius)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_CIRCLE;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(cx, 2047u);
    f.start_y = clamp_u32(cy, 2047u);
    f.detail_c = clamp_u32(radius, 1023u);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_ellipse(referee_ui_t *ui, const char name[3], uint8_t layer,
                            referee_ui_color_t color, uint16_t width,
                            uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_ELLIPSE;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(cx, 2047u);
    f.start_y = clamp_u32(cy, 2047u);
    f.detail_d = clamp_u32(rx, 2047u);
    f.detail_e = clamp_u32(ry, 2047u);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_arc(referee_ui_t *ui, const char name[3], uint8_t layer,
                        referee_ui_color_t color, uint16_t width,
                        uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry,
                        uint16_t start_deg, uint16_t end_deg)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_ARC;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.width = clamp_u32(width, 1023u);
    f.detail_a = clamp_u32(start_deg % 360u, 360u);
    f.detail_b = clamp_u32(end_deg % 360u, 360u);
    f.start_x = clamp_u32(cx, 2047u);
    f.start_y = clamp_u32(cy, 2047u);
    f.detail_d = clamp_u32(rx, 2047u);
    f.detail_e = clamp_u32(ry, 2047u);
    return commit_graphic(ui, name, &f);
}

static void pack_num_bits(referee_ui_figure_t *f, int32_t raw_val)
{
    const uint32_t u = (uint32_t)raw_val;
    f->detail_c = u & 0x3FFu;
    f->detail_d = (u >> 10) & 0x7FFu;
    f->detail_e = (u >> 21) & 0x7FFu;
}

bool referee_ui_set_int(referee_ui_t *ui, const char name[3], uint8_t layer,
                        referee_ui_color_t color, uint16_t font_size, uint16_t width,
                        uint16_t x, uint16_t y, int32_t value)
{
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_INT;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.detail_a = clamp_u32(font_size, 511u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(x, 2047u);
    f.start_y = clamp_u32(y, 2047u);
    pack_num_bits(&f, value);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_float(referee_ui_t *ui, const char name[3], uint8_t layer,
                          referee_ui_color_t color, uint16_t font_size, uint16_t width,
                          uint16_t x, uint16_t y, float value)
{
    /* 官方协议规定浮点图形以实际值乘 1000 后的 32 位有符号整数传输。 */
    const int32_t scaled = isfinite(value) ? (int32_t)lrintf(value * 1000.0f) : 0;
    referee_ui_figure_t f;
    memset(&f, 0, sizeof(f));
    f.shape_type = UI_SHAPE_FLOAT;
    f.layer = clamp_u32(layer, 9u);
    f.color = clamp_u32((uint32_t)color, 8u);
    f.detail_a = clamp_u32(font_size, 511u);
    f.width = clamp_u32(width, 1023u);
    f.start_x = clamp_u32(x, 2047u);
    f.start_y = clamp_u32(y, 2047u);
    pack_num_bits(&f, scaled);
    return commit_graphic(ui, name, &f);
}

bool referee_ui_set_char(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t font_size, uint16_t width,
                         uint16_t x, uint16_t y, const char *text)
{
    if (ui == NULL || !ui->initialized || name == NULL || text == NULL)
        return false;

    int8_t free_idx = -1;
    referee_ui_char_slot_t *slot = NULL;
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_CHARS; ++i)
    {
        if (ui->chars[i].used && memcmp(ui->chars[i].fig.name, name, 3u) == 0)
        {
            slot = &ui->chars[i];
            break;
        }
        if (!ui->chars[i].used && free_idx < 0)
            free_idx = (int8_t)i;
    }

    if (slot == NULL)
    {
        if (free_idx < 0)
            return false;
        slot = &ui->chars[(uint8_t)free_idx];
        memset(slot, 0, sizeof(*slot));
        slot->used = true;
    }

    char next_text[REFEREE_UI_MAX_TEXT_LEN];
    memset(next_text, 0, sizeof(next_text));
    const size_t tlen = strlen(text);
    const size_t copy_len = (tlen > REFEREE_UI_MAX_TEXT_LEN) ? REFEREE_UI_MAX_TEXT_LEN : tlen;
    memcpy(next_text, text, copy_len);

    referee_ui_figure_t next_fig;
    memset(&next_fig, 0, sizeof(next_fig));
    memcpy(next_fig.name, name, 3u);
    next_fig.op_type = slot->created ? UI_OP_MODIFY : UI_OP_ADD;
    next_fig.shape_type = UI_SHAPE_CHAR;
    next_fig.layer = clamp_u32(layer, 9u);
    next_fig.color = clamp_u32((uint32_t)color, 8u);
    next_fig.detail_a = clamp_u32(font_size, 511u);
    next_fig.detail_b = (uint32_t)copy_len;
    next_fig.width = clamp_u32(width, 1023u);
    next_fig.start_x = clamp_u32(x, 2047u);
    next_fig.start_y = clamp_u32(y, 2047u);

    if (!slot->created || slot->pending_delete ||
        memcmp(&slot->fig, &next_fig, sizeof(next_fig)) != 0 ||
        memcmp(slot->text, next_text, sizeof(next_text)) != 0)
    {
        slot->fig = next_fig;
        memcpy(slot->text, next_text, sizeof(next_text));
        slot->pending_delete = false;
        slot->dirty = true;
    }
    return true;
}

bool referee_ui_remove_graphic(referee_ui_t *ui, const char name[3])
{
    if (ui == NULL || name == NULL)
        return false;
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_GRAPHICS; ++i)
    {
        if (ui->graphics[i].used && memcmp(ui->graphics[i].fig.name, name, 3u) == 0)
        {
            ui->graphics[i].fig.op_type = UI_OP_DELETE;
            ui->graphics[i].pending_delete = true;
            ui->graphics[i].dirty = true;
            return true;
        }
    }
    return false;
}

bool referee_ui_remove_char(referee_ui_t *ui, const char name[3])
{
    if (ui == NULL || name == NULL)
        return false;
    for (uint8_t i = 0u; i < REFEREE_UI_MAX_CHARS; ++i)
    {
        if (ui->chars[i].used && memcmp(ui->chars[i].fig.name, name, 3u) == 0)
        {
            ui->chars[i].fig.op_type = UI_OP_DELETE;
            ui->chars[i].pending_delete = true;
            ui->chars[i].dirty = true;
            return true;
        }
    }
    return false;
}

/* 选择单帧最优打包图元容量（{1, 2, 5, 7} 对应官方子命令 0x0101..0x0104）。 */
static uint8_t choose_batch_size(uint8_t dirty_count, uint16_t *sub_cmd_out)
{
    if (dirty_count >= 6u)
    {
        *sub_cmd_out = UI_SUBCMD_DRAW_7;
        return 7u;
    }
    if (dirty_count >= 3u)
    {
        *sub_cmd_out = UI_SUBCMD_DRAW_5;
        return 5u;
    }
    if (dirty_count == 2u)
    {
        *sub_cmd_out = UI_SUBCMD_DRAW_2;
        return 2u;
    }
    *sub_cmd_out = UI_SUBCMD_DRAW_1;
    return 1u;
}

bool referee_ui_poll(referee_ui_t *ui, uint32_t now_ms)
{
    if (ui == NULL || !ui->initialized || ui->tx_fn == NULL)
        return false;

    if (ui->bound_referee != NULL)
    {
        referee_state_t rst;
        referee_get_state(ui->bound_referee, &rst);
        if (rst.robot_status.robot_id != 0u && rst.robot_status.robot_id != ui->sender_id)
            referee_ui_set_robot_id(ui, rst.robot_status.robot_id);
    }

    if (ui->client_id == 0u)
        return false;

    /* 精确 30 Hz 发包节拍（34/33/33 ms 轮换）。 */
    const uint32_t min_interval = (ui->pace_phase == 0u) ? 34u : 33u;
    if (ui->has_sent && (now_ms - ui->last_tx_ms) < min_interval)
        return false;

    uint8_t frame[140];

    /* 优先处理删除图层/清屏请求。 */
    if (ui->delete_pending)
    {
        uint8_t payload[2] = {(uint8_t)ui->delete_type, ui->delete_layer};
        const uint16_t flen = referee_pack_interactive(ui->seq, UI_SUBCMD_DELETE,
                                                       ui->sender_id, ui->client_id,
                                                       payload, sizeof(payload),
                                                       frame, sizeof(frame));
        if (flen == 0u || ui->tx_fn(frame, flen, ui->tx_ctx) != BSP_OK)
            return false;

        ui->delete_pending = false;
        ui->seq += 1u;
        ui->last_tx_ms = now_ms;
        ui->pace_phase = (uint8_t)((ui->pace_phase + 1u) % 3u);
        ui->has_sent = true;
        return true;
    }

    /* 统计待发脏图形数量并收集至多 7 个。 */
    uint8_t dirty_indices[7];
    uint8_t dirty_total = 0u;
    uint8_t picked = 0u;
    for (uint8_t step = 0u; step < REFEREE_UI_MAX_GRAPHICS; ++step)
    {
        const uint8_t idx = (uint8_t)((ui->graphic_cursor + step) % REFEREE_UI_MAX_GRAPHICS);
        if (ui->graphics[idx].used && ui->graphics[idx].dirty)
        {
            dirty_total += 1u;
            if (picked < 7u)
                dirty_indices[picked++] = idx;
        }
    }

    if (dirty_total > 0u)
    {
        uint16_t sub_cmd = UI_SUBCMD_DRAW_1;
        const uint8_t batch = choose_batch_size(dirty_total, &sub_cmd);
        const uint8_t send_cnt = (picked < batch) ? picked : batch;

        referee_ui_figure_t figs[7];
        memset(figs, 0, sizeof(figs));
        for (uint8_t i = 0u; i < send_cnt; ++i)
        {
            referee_ui_graphic_slot_t *slot = &ui->graphics[dirty_indices[i]];
            figs[i] = slot->fig;
            figs[i].op_type = slot->pending_delete ? UI_OP_DELETE
                                                   : (slot->created ? UI_OP_MODIFY : UI_OP_ADD);
        }

        const uint16_t flen = referee_pack_interactive(ui->seq, sub_cmd,
                                                       ui->sender_id, ui->client_id,
                                                       (const uint8_t *)figs,
                                                       (uint16_t)(batch * sizeof(referee_ui_figure_t)),
                                                       frame, sizeof(frame));
        if (flen == 0u || ui->tx_fn(frame, flen, ui->tx_ctx) != BSP_OK)
            return false;

        for (uint8_t i = 0u; i < send_cnt; ++i)
        {
            referee_ui_graphic_slot_t *slot = &ui->graphics[dirty_indices[i]];
            slot->dirty = false;
            if (slot->pending_delete)
            {
                slot->used = false;
                slot->created = false;
                slot->pending_delete = false;
            }
            else
            {
                slot->created = true;
                slot->fig.op_type = UI_OP_MODIFY;
            }
        }

        ui->graphic_cursor = (uint8_t)((dirty_indices[send_cnt - 1u] + 1u) % REFEREE_UI_MAX_GRAPHICS);
        ui->seq += 1u;
        ui->last_tx_ms = now_ms;
        ui->pace_phase = (uint8_t)((ui->pace_phase + 1u) % 3u);
        ui->has_sent = true;
        return true;
    }

    /* 轮询发送待更新字符图元。 */
    for (uint8_t step = 0u; step < REFEREE_UI_MAX_CHARS; ++step)
    {
        const uint8_t idx = (uint8_t)((ui->char_cursor + step) % REFEREE_UI_MAX_CHARS);
        referee_ui_char_slot_t *slot = &ui->chars[idx];
        if (!slot->used || !slot->dirty)
            continue;

        uint8_t payload[sizeof(referee_ui_figure_t) + REFEREE_UI_MAX_TEXT_LEN];
        referee_ui_figure_t fig = slot->fig;
        fig.op_type = slot->pending_delete ? UI_OP_DELETE
                                           : (slot->created ? UI_OP_MODIFY : UI_OP_ADD);
        memcpy(payload, &fig, sizeof(fig));
        memcpy(payload + sizeof(fig), slot->text, REFEREE_UI_MAX_TEXT_LEN);

        const uint16_t flen = referee_pack_interactive(ui->seq, UI_SUBCMD_DRAW_STR,
                                                       ui->sender_id, ui->client_id,
                                                       payload, sizeof(payload),
                                                       frame, sizeof(frame));
        if (flen == 0u || ui->tx_fn(frame, flen, ui->tx_ctx) != BSP_OK)
            return false;

        slot->dirty = false;
        if (slot->pending_delete)
        {
            slot->used = false;
            slot->created = false;
            slot->pending_delete = false;
        }
        else
        {
            slot->created = true;
        }

        ui->char_cursor = (uint8_t)((idx + 1u) % REFEREE_UI_MAX_CHARS);
        ui->seq += 1u;
        ui->last_tx_ms = now_ms;
        ui->pace_phase = (uint8_t)((ui->pace_phase + 1u) % 3u);
        ui->has_sent = true;
        return true;
    }

    return false;
}
