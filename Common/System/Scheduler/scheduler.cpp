/**
 * @file scheduler.cpp
 * @brief 裸机协作式微秒周期调度器实现。
 */

#include "scheduler.hpp"

namespace jf {

bool Scheduler::Init(SchedulerClockUsFn clock_us_fn) noexcept {
    if (clock_us_fn == nullptr) {
        return false;
    }
    for (auto &t : tasks_) {
        t = SchedulerTask{};
    }
    clock_us_fn_ = clock_us_fn;
    task_count_ = 0u;
    initialized_ = true;
    return true;
}

int8_t Scheduler::AddTask(const char *name, uint32_t period_us, SchedulerTaskFn fn,
                          void *ctx) noexcept {
    if (!initialized_ || fn == nullptr || period_us == 0u ||
        task_count_ >= JF_SCHEDULER_MAX_TASKS) {
        return -1;
    }
    const uint8_t idx = task_count_;
    SchedulerTask &t = tasks_[idx];
    t = SchedulerTask{};
    t.name = (name != nullptr) ? name : "";
    t.fn = fn;
    t.ctx = ctx;
    t.period_us = period_us;
    t.next_due_us = clock_us_fn_();
    t.enabled = true;
    task_count_ += 1u;
    return static_cast<int8_t>(idx);
}

bool Scheduler::SetEnabled(uint8_t task_idx, bool enabled) noexcept {
    if (!initialized_ || task_idx >= task_count_) {
        return false;
    }
    SchedulerTask &t = tasks_[task_idx];
    if (enabled && !t.enabled) {
        t.next_due_us = clock_us_fn_();
        t.started = false;
    }
    t.enabled = enabled;
    return true;
}

uint8_t Scheduler::Poll() noexcept {
    if (!initialized_) {
        return 0u;
    }

    uint8_t executed = 0u;
    for (uint8_t i = 0u; i < task_count_; ++i) {
        SchedulerTask &t = tasks_[i];
        if (!t.enabled) {
            continue;
        }
        const uint64_t now_us = clock_us_fn_();
        if (now_us < t.next_due_us) {
            continue;
        }

        const float dt_s = t.started ? static_cast<float>(now_us - t.last_run_us) * 1e-6f
                                     : static_cast<float>(t.period_us) * 1e-6f;
        t.last_run_us = now_us;
        t.started = true;

        t.fn(dt_s, t.ctx);

        const uint64_t end_us = clock_us_fn_();
        const uint32_t exec_us = (end_us >= now_us) ? static_cast<uint32_t>(end_us - now_us) : 0u;
        t.last_exec_us = exec_us;
        if (exec_us > t.max_exec_us) {
            t.max_exec_us = exec_us;
        }
        t.run_count += 1u;

        if (exec_us > t.period_us) {
            t.overrun_count += 1u;
        }

        /* 推进下一次触发时刻；严重落后时以当前时刻重同步防止连续追赶连拍。 */
        const uint64_t next = t.next_due_us + t.period_us;
        if (end_us >= next + t.period_us) {
            t.overrun_count += 1u;
            t.next_due_us = end_us + t.period_us;
        } else {
            t.next_due_us = next;
        }
        executed += 1u;
    }
    return executed;
}

const SchedulerTask *Scheduler::TaskInfo(uint8_t task_idx) const noexcept {
    if (!initialized_ || task_idx >= task_count_) {
        return nullptr;
    }
    return &tasks_[task_idx];
}

} // namespace jf
