/**
 * @file param_store.hpp
 * @brief 双扇区掉电保护参数存储：支持单结构 Ping-Pong 与多 Key 追加日志磨损均衡（全 CRC32 + 回读确认）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "bsp_flash.h"
#include "bsp_status.h"

namespace jf {

inline constexpr size_t kParamStoreMaxPayloadBytes = 512u;
inline constexpr size_t kParamKvMaxValueBytes = 128u;
inline constexpr uint8_t kParamKvMaxKeys = 24u;

/* 可注入存储后端（为 nullptr 时默认调用 Common/BSP 的 bsp_flash 接口）。 */
struct ParamStoreBackend {
    bsp_status_t (*get_info)(bsp_flash_info_t *info, void *ctx){nullptr};
    bsp_status_t (*erase_sector)(uint8_t sector_idx, void *ctx){nullptr};
    bsp_status_t (*write)(uint32_t offset, const uint8_t *data, size_t len, void *ctx){nullptr};
    bsp_status_t (*read)(uint32_t offset, uint8_t *out, size_t len, void *ctx){nullptr};
    void *ctx{nullptr};
};

struct ParamStoreConfig {
    uint16_t schema_version{0u};                  /* 结构版本号，变更后旧数据自动拒收 */
    uint16_t payload_size{0u};                    /* 载荷字节数，范围 1..kParamStoreMaxPayloadBytes */
    uint8_t slot_sector[2]{0u, 1u};               /* 两个互异 Ping-Pong 逻辑扇区索引 */
    const ParamStoreBackend *backend{nullptr};    /* nullptr 时默认使用 bsp_flash */
};

class ParamStore {
public:
    ParamStore() noexcept = default;

    /* 扫描双槽位确定最新合法序号；均无效时不报错，active_slot 置 -1。 */
    bsp_status_t Init(const ParamStoreConfig &cfg) noexcept;

    /* 加载最新合法载荷；无有效数据时返回 BSP_ERR_NOT_READY。 */
    bsp_status_t Load(void *out_payload, size_t out_size) noexcept;

    /* 交替擦写非活动槽位并回读校验，写中断电不破坏旧有效槽位。 */
    bsp_status_t Save(const void *payload, size_t size) noexcept;

    template <typename T>
    bsp_status_t Load(T &out) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamStore 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kParamStoreMaxPayloadBytes,
                      "ParamStore 载荷超过 kParamStoreMaxPayloadBytes 上限");
        return Load(&out, sizeof(T));
    }

    template <typename T>
    bsp_status_t Save(const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamStore 载荷须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kParamStoreMaxPayloadBytes,
                      "ParamStore 载荷超过 kParamStoreMaxPayloadBytes 上限");
        return Save(&payload, sizeof(T));
    }

    bsp_status_t EraseAll() noexcept;

    uint32_t ActiveSeq() const noexcept { return active_seq_; }
    int8_t ActiveSlot() const noexcept { return active_slot_; }
    bool IsInitialized() const noexcept { return initialized_; }

private:
    bool ProbeSlot(uint8_t slot_idx, uint32_t *seq_out, uint8_t *payload_out) const noexcept;

    ParamStoreConfig cfg_{};
    bsp_flash_info_t flash_info_{};
    uint32_t active_seq_{0u};
    int8_t active_slot_{-1};
    bool initialized_{false};
};

struct ParamKvConfig {
    uint8_t slot_sector[2]{0u, 1u};            /* 两个互备扇区索引，满区自动压缩切换 */
    const ParamStoreBackend *backend{nullptr}; /* nullptr 时默认使用 bsp_flash */
};

struct ParamKvIndex {
    uint16_t key_id{0u};
    uint16_t val_size{0u};
    uint32_t offset_in_sector{0u};
    uint32_t seq{0u};
};

class ParamStoreKV {
public:
    ParamStoreKV() noexcept = default;

    /* 扫描双扇区建立内存索引；自动跳过半写残帧并按最新合法 generation 恢复。 */
    bsp_status_t Init(const ParamKvConfig &cfg) noexcept;

    /* 读取指定 key_id 最新值（实时 CRC32 复检）；不存在返回 BSP_ERR_NOT_READY。 */
    bsp_status_t GetRaw(uint16_t key_id, void *out, size_t size) const noexcept;

    /* 追加写入指定 key_id（内容相同跳过写 Flash；扇区满时自动压缩搬移到备份扇区）。 */
    bsp_status_t SetRaw(uint16_t key_id, const void *val, size_t size) noexcept;

    /* 追加 tombstone 记录删除指定 key_id，压缩时自动回收空间。 */
    bsp_status_t Delete(uint16_t key_id) noexcept;

    bsp_status_t EraseAll() noexcept;

    template <typename T>
    bsp_status_t Get(uint16_t key_id, T &out) const noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamKV 值须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kParamKvMaxValueBytes,
                      "ParamKV 值超过 kParamKvMaxValueBytes 上限");
        return GetRaw(key_id, &out, sizeof(T));
    }

    template <typename T>
    bsp_status_t Set(uint16_t key_id, const T &val) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "ParamKV 值须为可平凡拷贝类型");
        static_assert(sizeof(T) > 0u && sizeof(T) <= kParamKvMaxValueBytes,
                      "ParamKV 值超过 kParamKvMaxValueBytes 上限");
        return SetRaw(key_id, &val, sizeof(T));
    }

    uint8_t KeyCount() const noexcept { return key_count_; }
    uint32_t CompactCount() const noexcept { return compact_count_; }
    uint8_t ActiveSlot() const noexcept { return active_slot_; }
    uint32_t ActiveGen() const noexcept { return active_gen_; }
    bool IsInitialized() const noexcept { return initialized_; }

private:
    uint32_t SectorBase(uint8_t slot) const noexcept;
    uint32_t SectorHdrAlignedSize() const noexcept;
    uint32_t RecAlignedSize(uint16_t val_size) const noexcept;
    int FindKey(uint16_t key_id) const noexcept;
    void IndexUpsert(uint16_t key_id, uint16_t val_size, uint32_t offset_in_sector,
                     uint32_t seq) noexcept;
    void IndexRemove(uint16_t key_id) noexcept;
    bool ProbeSectorHdr(uint8_t slot, uint32_t *gen_out) const noexcept;
    bsp_status_t FormatSector(uint8_t slot, uint32_t generation) const noexcept;
    bsp_status_t WriteRecordAt(uint8_t slot, uint32_t rel_off, uint16_t key_id, uint16_t flags,
                               const void *val, uint16_t val_size, uint32_t seq) const noexcept;
    void ScanActiveSector() noexcept;
    bsp_status_t Compact() noexcept;

    ParamKvConfig cfg_{};
    bsp_flash_info_t flash_info_{};
    uint8_t active_slot_{0u};
    uint32_t active_gen_{0u};
    uint32_t write_cursor_{0u};
    uint32_t next_seq_{1u};
    ParamKvIndex index_[kParamKvMaxKeys]{};
    uint8_t key_count_{0u};
    uint32_t compact_count_{0u};
    bool initialized_{false};
};

/* 单键绑定对象：LoadOrDefault 缺失时保留默认值；Save 值未变时底层自动跳过写 Flash。 */
template <typename T>
class ParamKey {
    static_assert(std::is_trivially_copyable_v<T>, "ParamKey 值须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= kParamKvMaxValueBytes,
                  "ParamKey 值超过 kParamKvMaxValueBytes 上限");

public:
    ParamKey(ParamStoreKV &store, uint16_t key_id, const T &default_val = T{}) noexcept
        : store_(&store), key_id_(key_id), data_(default_val) {}

    bool Load() noexcept {
        if (store_ == nullptr) {
            return false;
        }
        return store_->Get(key_id_, data_) == BSP_OK;
    }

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
