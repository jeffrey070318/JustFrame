/**
 * @file param_kv.hpp
 * @brief C++17 类型安全非易失参数键封装（借鉴 LibXR Database::Key<T>，底层保留 ParamKV 的 CRC32 与回读确认）。
 */

#pragma once

#include <cstdint>
#include <type_traits>
#include "param_store.h"

namespace jf {

class ParamStoreKV {
public:
    ParamStoreKV() noexcept = default;

    bsp_status_t Init(const param_kv_cfg_t &cfg) noexcept { return param_kv_init(&kv_, &cfg); }
    bsp_status_t EraseAll() noexcept { return param_kv_erase_all(&kv_); }

    template <typename T>
    bsp_status_t Get(uint16_t key_id, T &out) const noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamKV 值须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= PARAM_KV_MAX_VALUE_BYTES,
                      "ParamKV 值超过 PARAM_KV_MAX_VALUE_BYTES 上限");
        return param_kv_get(&kv_, key_id, &out, sizeof(T));
    }

    template <typename T>
    bsp_status_t Set(uint16_t key_id, const T &val) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamKV 值须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= PARAM_KV_MAX_VALUE_BYTES,
                      "ParamKV 值超过 PARAM_KV_MAX_VALUE_BYTES 上限");
        return param_kv_set(&kv_, key_id, &val, sizeof(T));
    }

    bsp_status_t Delete(uint16_t key_id) noexcept { return param_kv_delete(&kv_, key_id); }

    const param_kv_t &Raw() const noexcept { return kv_; }
    param_kv_t &Raw() noexcept { return kv_; }

private:
    param_kv_t kv_{};
};

/* 单键绑定对象：LoadOrDefault 缺失时自动回退默认值；Save 值未变时底层自动跳过擦写。 */
template <typename T>
class ParamKey {
    static_assert(std::is_trivially_copyable_v<T>, "ParamKey 值须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= PARAM_KV_MAX_VALUE_BYTES,
                  "ParamKey 值超过 PARAM_KV_MAX_VALUE_BYTES 上限");

public:
    ParamKey(ParamStoreKV &store, uint16_t key_id, const T &default_val = T{}) noexcept
        : store_(&store), key_id_(key_id), data_(default_val) {}

    bool Load() noexcept {
        if (store_ == nullptr) {
            return false;
        }
        return store_->Get(key_id_, data_) == BSP_OK;
    }

    /* 尝试加载，失败时保留构造期默认值并可选回写落盘。 */
    bool LoadOrDefault(bool write_back_if_missing = false) noexcept {
        if (Load()) {
            return true;
        }
        if (write_back_if_missing) {
            (void)Save();
        }
        return false;
    }

    bsp_status_t Save() noexcept {
        if (store_ == nullptr) {
            return BSP_ERR_INVALID_ARG;
        }
        return store_->Set(key_id_, data_);
    }

    bsp_status_t Save(const T &val) noexcept {
        data_ = val;
        return Save();
    }

    const T &Value() const noexcept { return data_; }
    T &Value() noexcept { return data_; }

private:
    ParamStoreKV *store_{nullptr};
    uint16_t key_id_{0u};
    T data_{};
};

} // namespace jf
