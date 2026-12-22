/**
 * @file fsm.h
 * @brief 带状态驻留计时的通用表驱动有限状态机（零动态分配，纯 C 零 HAL 依赖）。
 */

#ifndef JF_FSM_H
#define JF_FSM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*fsm_action_fn_t)(void *ctx);
typedef void (*fsm_update_fn_t)(uint32_t elapsed_ms, void *ctx);

typedef struct
{
    fsm_action_fn_t on_enter;
    fsm_update_fn_t on_update;
    fsm_action_fn_t on_exit;
} fsm_state_desc_t;

typedef struct
{
    const fsm_state_desc_t *states;
    uint8_t state_count;
    uint8_t current_state;
    uint8_t prev_state;
    uint32_t enter_ms;
    void *ctx;
    bool initialized;
} fsm_t;

bool fsm_init(fsm_t *fsm, const fsm_state_desc_t *states, uint8_t state_count,
              uint8_t initial_state, uint32_t now_ms, void *ctx);

/* 切换至目标状态，按序触发旧状态 on_exit 与新状态 on_enter；同状态不重复触发。 */
bool fsm_transition(fsm_t *fsm, uint8_t next_state, uint32_t now_ms);

/* 周期推进当前状态并传入驻留时长 elapsed_ms。 */
void fsm_update(fsm_t *fsm, uint32_t now_ms);

uint8_t fsm_state(const fsm_t *fsm);
uint32_t fsm_elapsed_ms(const fsm_t *fsm, uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
