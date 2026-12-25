/**
 * @file scheduler.hpp
 * @brief 裸机协作式微秒周期调度器：实测 dt_s 注入、执行耗时峰值统计与超期防连拍重同步。
 */

#pragma once

#include <cstdint>

namespace jf {

#ifndef JF_SCHEDULER_MAX_TASKS
#define JF_SCHEDULER_MAX_TASKS 16u
#endif

using SchedulerClockUsFn = uint64_t (*)();
using SchedulerTaskFn = void (*)(float dt_s, void *ctx);

struct SchedulerTask {
    const char *name{""};
    SchedulerTaskFn fn{nullptr};
    void *ctx{nullptr};
    uint32_t period_us{0u};
    uint64_t next_due_us{0u};
    uint64_t last_run_us{0u};
    uint32_t last_exec_us{0u};
    uint32_t max_exec_us{0u};
    uint32_t run_count{0u};
    uint32_t overrun_count{0u};
    bool enabled{false};
    bool started{false};
};

class Scheduler {
public:
    Scheduler() noexcept = default;

    bool Init(SchedulerClockUsFn clock_us_fn) noexcept;

    /* 注册周期任务，返回任务槽位索引，失败返回 -1。 */
    int8_t AddTask(const char *name, uint32_t period_us, SchedulerTaskFn fn,
                   void *ctx = nullptr) noexcept;

    template <typename Obj, void (Obj::*Method)(float)>
    int8_t AddMemberTask(const char *name, uint32_t period_us, Obj *obj) noexcept {
        if (obj == nullptr) {
            return -1;
        }
        return AddTask(
            name, period_us,
            [](float dt_s, void *ctx) { (static_cast<Obj *>(ctx)->*Method)(dt_s); }, obj);
    }

    bool SetEnabled(uint8_t task_idx, bool enabled) noexcept;

    /* 轮询执行所有到期任务，返回本次实际执行的任务数。 */
    uint8_t Poll() noexcept;

    const SchedulerTask *TaskInfo(uint8_t task_idx) const noexcept;
    uint8_t TaskCount() const noexcept { return task_count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    SchedulerClockUsFn clock_us_fn_{nullptr};
    SchedulerTask tasks_[JF_SCHEDULER_MAX_TASKS]{};
    uint8_t task_count_{0u};
    bool initialized_{false};
};

} // namespace jf
