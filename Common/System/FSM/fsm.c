/**
 * @file fsm.c
 * @brief 通用表驱动有限状态机实现。
 */

#include "fsm.h"
#include <stddef.h>
#include <string.h>

bool fsm_init(fsm_t *fsm, const fsm_state_desc_t *states, uint8_t state_count,
              uint8_t initial_state, uint32_t now_ms, void *ctx)
{
    if (fsm == NULL || states == NULL || state_count == 0u || initial_state >= state_count)
        return false;

    memset(fsm, 0, sizeof(*fsm));
    fsm->states = states;
    fsm->state_count = state_count;
    fsm->current_state = initial_state;
    fsm->prev_state = initial_state;
    fsm->enter_ms = now_ms;
    fsm->ctx = ctx;
    fsm->initialized = true;

    if (fsm->states[initial_state].on_enter != NULL)
        fsm->states[initial_state].on_enter(fsm->ctx);
    return true;
}

bool fsm_transition(fsm_t *fsm, uint8_t next_state, uint32_t now_ms)
{
    if (fsm == NULL || !fsm->initialized || next_state >= fsm->state_count)
        return false;
    if (next_state == fsm->current_state)
        return true;

    if (fsm->states[fsm->current_state].on_exit != NULL)
        fsm->states[fsm->current_state].on_exit(fsm->ctx);

    fsm->prev_state = fsm->current_state;
    fsm->current_state = next_state;
    fsm->enter_ms = now_ms;

    if (fsm->states[next_state].on_enter != NULL)
        fsm->states[next_state].on_enter(fsm->ctx);
    return true;
}

void fsm_update(fsm_t *fsm, uint32_t now_ms)
{
    if (fsm == NULL || !fsm->initialized)
        return;

    const fsm_update_fn_t fn = fsm->states[fsm->current_state].on_update;
    if (fn != NULL)
        fn(now_ms - fsm->enter_ms, fsm->ctx);
}

uint8_t fsm_state(const fsm_t *fsm)
{
    return (fsm != NULL && fsm->initialized) ? fsm->current_state : 0u;
}

uint32_t fsm_elapsed_ms(const fsm_t *fsm, uint32_t now_ms)
{
    return (fsm != NULL && fsm->initialized) ? (now_ms - fsm->enter_ms) : 0u;
}
