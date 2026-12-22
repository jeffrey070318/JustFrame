/**
 * @file logger.hpp
 * @brief 零堆、免 _printf_float 的分级结构化日志（借鉴 LibXR Logger：支持编译期/运行期裁剪与多路输出路由）。
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include "ring_queue.hpp"

namespace jf {

enum class LogLevel : uint8_t {
    Off = 0u,
    Error = 1u,
    Warn = 2u,
    Info = 3u,
    Debug = 4u
};

#ifndef JF_LOG_COMPILE_LEVEL
#define JF_LOG_COMPILE_LEVEL 4u
#endif

struct LogRecord {
    LogLevel level{LogLevel::Info};
    uint32_t timestamp_ms{0u};
    char tag[12]{};
    char msg[64]{};
};

using LogSinkFn = void (*)(const LogRecord &rec, void *ctx);

/* 静态零堆日志中心：写端仅格式化固定结构体入环队或直推自定义 Sink，支持在低优先级任务 Drain 输出。 */
template <std::size_t QueueDepth = 16u>
class Logger {
public:
    Logger() noexcept = default;

    void SetLevel(LogLevel lvl) noexcept { level_.store(lvl, std::memory_order_release); }
    LogLevel Level() const noexcept { return level_.load(std::memory_order_acquire); }

    void SetClock(uint32_t (*clock_ms_fn)()) noexcept { clock_ms_fn_ = clock_ms_fn; }
    void SetSink(LogSinkFn sink, void *ctx = nullptr, bool immediate = false) noexcept {
        sink_ = sink;
        sink_ctx_ = ctx;
        immediate_ = immediate;
    }

    bool Write(LogLevel lvl, const char *tag, const char *msg) noexcept {
        if (lvl == LogLevel::Off || static_cast<uint8_t>(lvl) > static_cast<uint8_t>(Level())) {
            return false;
        }
        LogRecord rec{};
        rec.level = lvl;
        rec.timestamp_ms = (clock_ms_fn_ != nullptr) ? clock_ms_fn_() : 0u;
        if (tag != nullptr) {
            CopyStr(rec.tag, sizeof(rec.tag), tag);
        }
        if (msg != nullptr) {
            CopyStr(rec.msg, sizeof(rec.msg), msg);
        }

        if (immediate_ && sink_ != nullptr) {
            sink_(rec, sink_ctx_);
            return true;
        }
        if (!queue_.Push(rec)) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        return true;
    }

    bool Error(const char *tag, const char *msg) noexcept {
#if JF_LOG_COMPILE_LEVEL >= 1u
        return Write(LogLevel::Error, tag, msg);
#else
        (void)tag; (void)msg; return false;
#endif
    }

    bool Warn(const char *tag, const char *msg) noexcept {
#if JF_LOG_COMPILE_LEVEL >= 2u
        return Write(LogLevel::Warn, tag, msg);
#else
        (void)tag; (void)msg; return false;
#endif
    }

    bool Info(const char *tag, const char *msg) noexcept {
#if JF_LOG_COMPILE_LEVEL >= 3u
        return Write(LogLevel::Info, tag, msg);
#else
        (void)tag; (void)msg; return false;
#endif
    }

    bool Debug(const char *tag, const char *msg) noexcept {
#if JF_LOG_COMPILE_LEVEL >= 4u
        return Write(LogLevel::Debug, tag, msg);
#else
        (void)tag; (void)msg; return false;
#endif
    }

    /* 在低优先级任务或调度器中批量消费日志队列并调用 Sink 输出，返回消费条数。 */
    std::size_t Drain(std::size_t max_items = QueueDepth) noexcept {
        if (sink_ == nullptr) {
            return 0u;
        }
        std::size_t n = 0u;
        LogRecord rec{};
        while (n < max_items && queue_.Pop(rec)) {
            sink_(rec, sink_ctx_);
            ++n;
        }
        return n;
    }

    bool Pop(LogRecord &out) noexcept { return queue_.Pop(out); }
    std::size_t Pending() const noexcept { return queue_.Count(); }
    uint32_t Dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    static void CopyStr(char *dst, std::size_t cap, const char *src) noexcept {
        if (cap == 0u) {
            return;
        }
        std::size_t i = 0u;
        while (i + 1u < cap && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
        dst[i] = '\0';
    }

    std::atomic<LogLevel> level_{LogLevel::Info};
    uint32_t (*clock_ms_fn_)(){nullptr};
    LogSinkFn sink_{nullptr};
    void *sink_ctx_{nullptr};
    bool immediate_{false};
    RingQueue<LogRecord, QueueDepth> queue_{};
    std::atomic<uint32_t> dropped_{0u};
};

} // namespace jf
