/**
 * @file referee_ui.h
 * @brief RoboMaster 裁判系统客户端自定义 UI 纯 C 绘制与 30 Hz 公平调度引擎（脏标记去重 + {1,2,5,7} 组包）。
 */

#ifndef REFEREE_UI_H
#define REFEREE_UI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "referee.h"

#ifdef __cplusplus
extern "C" {
#endif

#define REFEREE_UI_MAX_GRAPHICS 32u
#define REFEREE_UI_MAX_CHARS    8u
#define REFEREE_UI_MAX_TEXT_LEN 30u

typedef enum
{
    UI_OP_NOP = 0u,
    UI_OP_ADD = 1u,
    UI_OP_MODIFY = 2u,
    UI_OP_DELETE = 3u
} referee_ui_op_t;

typedef enum
{
    UI_SHAPE_LINE = 0u,
    UI_SHAPE_RECT = 1u,
    UI_SHAPE_CIRCLE = 2u,
    UI_SHAPE_ELLIPSE = 3u,
    UI_SHAPE_ARC = 4u,
    UI_SHAPE_FLOAT = 5u,
    UI_SHAPE_INT = 6u,
    UI_SHAPE_CHAR = 7u
} referee_ui_shape_t;

typedef enum
{
    UI_COLOR_TEAM = 0u,
    UI_COLOR_YELLOW = 1u,
    UI_COLOR_GREEN = 2u,
    UI_COLOR_ORANGE = 3u,
    UI_COLOR_PURPLE = 4u,
    UI_COLOR_PINK = 5u,
    UI_COLOR_CYAN = 6u,
    UI_COLOR_BLACK = 7u,
    UI_COLOR_WHITE = 8u
} referee_ui_color_t;

typedef enum
{
    UI_DEL_NONE = 0u,
    UI_DEL_LAYER = 1u,
    UI_DEL_ALL = 2u
} referee_ui_del_type_t;

#pragma pack(push, 1)
/* 裁判系统官方 15 字节标准图元结构。 */
typedef struct
{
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
} referee_ui_figure_t;
#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(referee_ui_figure_t) == 15u, "referee_ui_figure_t 必须为 15 字节");
#else
_Static_assert(sizeof(referee_ui_figure_t) == 15u, "referee_ui_figure_t 必须为 15 字节");
#endif

/* 底层发包回调：返回 BSP_OK 才提交本次脏标记与序号，确保发送失败自动重传。 */
typedef bsp_status_t (*referee_ui_tx_fn_t)(const uint8_t *frame, uint16_t len, void *ctx);

typedef struct
{
    referee_ui_figure_t fig;
    bool used;
    bool created;
    bool dirty;
    bool pending_delete;
} referee_ui_graphic_slot_t;

typedef struct
{
    referee_ui_figure_t fig;
    char text[REFEREE_UI_MAX_TEXT_LEN];
    bool used;
    bool created;
    bool dirty;
    bool pending_delete;
} referee_ui_char_slot_t;

typedef struct
{
    uint16_t sender_id;
    uint16_t client_id;
    referee_ui_tx_fn_t tx_fn;
    void *tx_ctx;
    referee_t *bound_referee;
    bsp_uart_tx_mode_t bound_tx_mode;
    referee_ui_graphic_slot_t graphics[REFEREE_UI_MAX_GRAPHICS];
    referee_ui_char_slot_t chars[REFEREE_UI_MAX_CHARS];
    bool delete_pending;
    referee_ui_del_type_t delete_type;
    uint8_t delete_layer;
    uint8_t seq;
    uint8_t pace_phase; /* 34/33/33 ms 精确 30 Hz 节拍相位 */
    uint32_t last_tx_ms;
    uint8_t graphic_cursor;
    uint8_t char_cursor;
    bool has_sent;
    bool initialized;
} referee_ui_t;

/* 根据机器人 ID 自动换算对应操作手客户端 ID（如红1=1->0x0101，蓝1=101->0x0165）。 */
uint16_t referee_ui_client_id_from_robot(uint16_t robot_id);

bool referee_ui_init(referee_ui_t *ui, uint16_t sender_id, referee_ui_tx_fn_t tx_fn, void *tx_ctx);

/* 一键绑定 referee_t 发送通道，poll 时自动同步裁判系统最新 robot_id。 */
bool referee_ui_init_with_referee(referee_ui_t *ui, referee_t *ref, bsp_uart_tx_mode_t tx_mode);
void referee_ui_set_robot_id(referee_ui_t *ui, uint16_t sender_id);

/* 标记全部已注册图元为待重绘（客户端重连或按 R 键刷新时调用）。 */
void referee_ui_force_redraw_all(referee_ui_t *ui);

/* 请求删除指定图层或清空全部 UI。 */
void referee_ui_request_delete(referee_ui_t *ui, referee_ui_del_type_t del_type, uint8_t layer);

/* 提交或更新各类图形（按 3 字节 name 自动去重，内容变化才置脏标）。 */
bool referee_ui_set_line(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t width,
                         uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

bool referee_ui_set_rect(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t width,
                         uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

bool referee_ui_set_circle(referee_ui_t *ui, const char name[3], uint8_t layer,
                           referee_ui_color_t color, uint16_t width,
                           uint16_t cx, uint16_t cy, uint16_t radius);

bool referee_ui_set_ellipse(referee_ui_t *ui, const char name[3], uint8_t layer,
                            referee_ui_color_t color, uint16_t width,
                            uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry);

bool referee_ui_set_arc(referee_ui_t *ui, const char name[3], uint8_t layer,
                        referee_ui_color_t color, uint16_t width,
                        uint16_t cx, uint16_t cy, uint16_t rx, uint16_t ry,
                        uint16_t start_deg, uint16_t end_deg);

bool referee_ui_set_int(referee_ui_t *ui, const char name[3], uint8_t layer,
                        referee_ui_color_t color, uint16_t font_size, uint16_t width,
                        uint16_t x, uint16_t y, int32_t value);

bool referee_ui_set_float(referee_ui_t *ui, const char name[3], uint8_t layer,
                          referee_ui_color_t color, uint16_t font_size, uint16_t width,
                          uint16_t x, uint16_t y, float value);

bool referee_ui_set_char(referee_ui_t *ui, const char name[3], uint8_t layer,
                         referee_ui_color_t color, uint16_t font_size, uint16_t width,
                         uint16_t x, uint16_t y, const char *text);

bool referee_ui_remove_graphic(referee_ui_t *ui, const char name[3]);
bool referee_ui_remove_char(referee_ui_t *ui, const char name[3]);

/* 按 30 Hz 节拍调度发送一帧（返回 true 表示本次成功发出了一帧）。 */
bool referee_ui_poll(referee_ui_t *ui, uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
