/**
 * @file fsm.hpp
 * @brief 带状态驻留计时的通用表驱动有限状态机（零动态分配，零 HAL 依赖）。
 */

#pragma once

#include <cstdint>

namespace jf {

using FsmActionFn = void (*)(void *ctx);
using FsmUpdateFn = void (*)(uint32_t elapsed_ms, void *ctx);

struct FsmStateDesc {
    FsmActionFn on_enter{nullptr};
    FsmUpdateFn on_update{nullptr};
    FsmActionFn on_exit{nullptr};
};

class Fsm {
public:
    Fsm() noexcept = default;

    bool Init(const FsmStateDesc *states, uint8_t state_count, uint8_t initial_state,
              uint32_t now_ms, void *ctx = nullptr) noexcept;

    /* 切换至目标状态，按序触发旧状态 on_exit 与新状态 on_enter；同状态不重复触发。 */
    bool Transition(uint8_t next_state, uint32_t now_ms) noexcept;

    /* 周期推进当前状态并传入驻留时长 elapsed_ms。 */
    void Update(uint32_t now_ms) noexcept;

    uint8_t State() const noexcept { return initialized_ ? current_state_ : 0u; }
    uint8_t PrevState() const noexcept { return initialized_ ? prev_state_ : 0u; }
    uint32_t ElapsedMs(uint32_t now_ms) const noexcept {
        return initialized_ ? (now_ms - enter_ms_) : 0u;
    }
    bool Initialized() const noexcept { return initialized_; }

private:
    const FsmStateDesc *states_{nullptr};
    uint8_t state_count_{0u};
    uint8_t current_state_{0u};
    uint8_t prev_state_{0u};
    uint32_t enter_ms_{0u};
    void *ctx_{nullptr};
    bool initialized_{false};
};

} // namespace jf
