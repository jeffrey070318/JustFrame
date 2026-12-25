/**
 * @file fsm.cpp
 * @brief 通用表驱动有限状态机实现。
 */

#include "fsm.hpp"

namespace jf {

bool Fsm::Init(const FsmStateDesc *states, uint8_t state_count, uint8_t initial_state,
               uint32_t now_ms, void *ctx) noexcept {
    if (states == nullptr || state_count == 0u || initial_state >= state_count) {
        return false;
    }

    states_ = states;
    state_count_ = state_count;
    current_state_ = initial_state;
    prev_state_ = initial_state;
    enter_ms_ = now_ms;
    ctx_ = ctx;
    initialized_ = true;

    if (states_[initial_state].on_enter != nullptr) {
        states_[initial_state].on_enter(ctx_);
    }
    return true;
}

bool Fsm::Transition(uint8_t next_state, uint32_t now_ms) noexcept {
    if (!initialized_ || next_state >= state_count_) {
        return false;
    }
    if (next_state == current_state_) {
        return true;
    }

    if (states_[current_state_].on_exit != nullptr) {
        states_[current_state_].on_exit(ctx_);
    }

    prev_state_ = current_state_;
    current_state_ = next_state;
    enter_ms_ = now_ms;

    if (states_[next_state].on_enter != nullptr) {
        states_[next_state].on_enter(ctx_);
    }
    return true;
}

void Fsm::Update(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }
    const FsmUpdateFn fn = states_[current_state_].on_update;
    if (fn != nullptr) {
        fn(now_ms - enter_ms_, ctx_);
    }
}

} // namespace jf
