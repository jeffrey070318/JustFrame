/**
 * @file param_store.cpp
 * @brief 双扇区 Ping-Pong 与多 Key 追加日志磨损均衡参数存储实现。
 */

#include "param_store.hpp"

#include <cstring>

#include "crc.hpp"

namespace jf {

namespace {

inline constexpr uint32_t kStoreMagic = 0x5053464Au;    /* "JFSP" */
inline constexpr uint32_t kKvSectorMagic = 0x564B464Au; /* "JFKV" */
inline constexpr uint16_t kKvRecordMagic = 0x524Bu;     /* "KR" */
inline constexpr uint16_t kKvFlagDeleted = 0x0001u;
inline constexpr uint32_t kMaxWriteAlign = 32u;
inline constexpr size_t kStoreHeaderBytes = 16u;
inline constexpr size_t kKvSectorHdrBytes = 16u;
inline constexpr size_t kKvRecHdrBytes = 16u;
inline constexpr size_t kStoreBufBytes =
    kStoreHeaderBytes + kParamStoreMaxPayloadBytes + kMaxWriteAlign;
inline constexpr size_t kKvRecBufBytes =
    kKvRecHdrBytes + kParamKvMaxValueBytes + kMaxWriteAlign;

struct StoreHeader {
    uint32_t magic;
    uint16_t schema_version;
    uint16_t payload_size;
    uint32_t seq;
    uint32_t crc32;
};

struct KvSectorHeader {
    uint32_t magic;
    uint32_t generation;
    uint32_t reserved;
    uint32_t crc32;
};

struct KvRecordHeader {
    uint16_t magic;
    uint16_t flags;
    uint16_t key_id;
    uint16_t val_size;
    uint32_t seq;
    uint32_t crc32;
};

static_assert(sizeof(StoreHeader) == kStoreHeaderBytes, "StoreHeader 必须为 16 字节");
static_assert(sizeof(KvSectorHeader) == kKvSectorHdrBytes, "KvSectorHeader 必须为 16 字节");
static_assert(sizeof(KvRecordHeader) == kKvRecHdrBytes, "KvRecordHeader 必须为 16 字节");

bsp_status_t RawGetInfo(const ParamStoreBackend *be, bsp_flash_info_t *info) noexcept {
    if (be != nullptr && be->get_info != nullptr) {
        return be->get_info(info, be->ctx);
    }
    return bsp_flash_get_info(info);
}

bsp_status_t RawErase(const ParamStoreBackend *be, uint8_t sector_idx) noexcept {
    if (be != nullptr && be->erase_sector != nullptr) {
        return be->erase_sector(sector_idx, be->ctx);
    }
    return bsp_flash_erase_sector(sector_idx);
}

bsp_status_t RawWrite(const ParamStoreBackend *be, uint32_t offset, const uint8_t *data,
                      size_t len) noexcept {
    if (be != nullptr && be->write != nullptr) {
        return be->write(offset, data, len, be->ctx);
    }
    return bsp_flash_write(offset, data, len);
}

bsp_status_t RawRead(const ParamStoreBackend *be, uint32_t offset, uint8_t *out,
                     size_t len) noexcept {
    if (be != nullptr && be->read != nullptr) {
        return be->read(offset, out, len, be->ctx);
    }
    return bsp_flash_read(offset, out, len);
}

size_t AlignUp(size_t val, uint32_t align) noexcept {
    if (align <= 1u) {
        return val;
    }
    const size_t rem = val % static_cast<size_t>(align);
    return (rem == 0u) ? val : (val + (static_cast<size_t>(align) - rem));
}

bool BufIsErasedFf(const uint8_t *buf, size_t len) noexcept {
    for (size_t i = 0u; i < len; ++i) {
        if (buf[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

uint32_t CalcStoreCrc(const StoreHeader &hdr, const uint8_t *payload) noexcept {
    const uint32_t crc = Crc32IeeeUpdate(0u, reinterpret_cast<const uint8_t *>(&hdr), 12u);
    return Crc32IeeeUpdate(crc, payload, hdr.payload_size);
}

uint32_t CalcKvSectorCrc(const KvSectorHeader &sh) noexcept {
    return Crc32Ieee(reinterpret_cast<const uint8_t *>(&sh), 12u);
}

uint32_t CalcKvRecCrc(const KvRecordHeader &rh, const uint8_t *val) noexcept {
    uint32_t crc = Crc32IeeeUpdate(0u, reinterpret_cast<const uint8_t *>(&rh), 12u);
    if (rh.val_size > 0u && val != nullptr) {
        crc = Crc32IeeeUpdate(crc, val, rh.val_size);
    }
    return crc;
}

} // namespace

bool ParamStore::ProbeSlot(uint8_t slot_idx, uint32_t *seq_out,
                           uint8_t *payload_out) const noexcept {
    const uint32_t offset =
        static_cast<uint32_t>(cfg_.slot_sector[slot_idx]) * flash_info_.sector_size;
    uint8_t buf[kStoreHeaderBytes + kParamStoreMaxPayloadBytes];
    const size_t total = kStoreHeaderBytes + static_cast<size_t>(cfg_.payload_size);

    if (RawRead(cfg_.backend, offset, buf, total) != BSP_OK) {
        return false;
    }

    StoreHeader hdr{};
    std::memcpy(&hdr, buf, sizeof(hdr));
    if (hdr.magic != kStoreMagic || hdr.schema_version != cfg_.schema_version ||
        hdr.payload_size != cfg_.payload_size || hdr.seq == 0u) {
        return false;
    }

    const uint8_t *payload = buf + kStoreHeaderBytes;
    if (CalcStoreCrc(hdr, payload) != hdr.crc32) {
        return false;
    }

    if (seq_out != nullptr) {
        *seq_out = hdr.seq;
    }
    if (payload_out != nullptr) {
        std::memcpy(payload_out, payload, cfg_.payload_size);
    }
    return true;
}

bsp_status_t ParamStore::Init(const ParamStoreConfig &cfg) noexcept {
    if (cfg.payload_size == 0u || cfg.payload_size > kParamStoreMaxPayloadBytes ||
        cfg.slot_sector[0] == cfg.slot_sector[1]) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    flash_info_ = {};
    active_seq_ = 0u;
    active_slot_ = -1;
    initialized_ = false;

    const bsp_status_t st = RawGetInfo(cfg_.backend, &flash_info_);
    if (st != BSP_OK) {
        return st;
    }

    if (flash_info_.sector_count < 2u || cfg_.slot_sector[0] >= flash_info_.sector_count ||
        cfg_.slot_sector[1] >= flash_info_.sector_count || flash_info_.write_align == 0u ||
        flash_info_.write_align > kMaxWriteAlign) {
        return BSP_ERR_INVALID_ARG;
    }

    const size_t record_len =
        AlignUp(kStoreHeaderBytes + static_cast<size_t>(cfg_.payload_size),
                flash_info_.write_align);
    if (record_len > flash_info_.sector_size) {
        return BSP_ERR_NO_MEM;
    }

    uint32_t seq0 = 0u;
    uint32_t seq1 = 0u;
    const bool ok0 = ProbeSlot(0u, &seq0, nullptr);
    const bool ok1 = ProbeSlot(1u, &seq1, nullptr);

    if (ok0 && ok1) {
        if (seq1 >= seq0) {
            active_slot_ = 1;
            active_seq_ = seq1;
        } else {
            active_slot_ = 0;
            active_seq_ = seq0;
        }
    } else if (ok0) {
        active_slot_ = 0;
        active_seq_ = seq0;
    } else if (ok1) {
        active_slot_ = 1;
        active_seq_ = seq1;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t ParamStore::Load(void *out_payload, size_t out_size) noexcept {
    if (!initialized_ || out_payload == nullptr ||
        out_size != static_cast<size_t>(cfg_.payload_size)) {
        return BSP_ERR_INVALID_ARG;
    }
    if (active_slot_ < 0) {
        return BSP_ERR_NOT_READY;
    }

    uint32_t seq = 0u;
    if (ProbeSlot(static_cast<uint8_t>(active_slot_), &seq,
                  static_cast<uint8_t *>(out_payload))) {
        return BSP_OK;
    }

    const uint8_t fallback = (active_slot_ == 0) ? 1u : 0u;
    if (!ProbeSlot(fallback, &seq, static_cast<uint8_t *>(out_payload))) {
        return BSP_ERR_IO;
    }
    active_slot_ = static_cast<int8_t>(fallback);
    active_seq_ = seq;
    return BSP_OK;
}

bsp_status_t ParamStore::Save(const void *payload, size_t size) noexcept {
    if (!initialized_ || payload == nullptr || size != static_cast<size_t>(cfg_.payload_size)) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint8_t target_slot = (active_slot_ == 0) ? 1u : 0u;
    const uint8_t sector_idx = cfg_.slot_sector[target_slot];
    const uint32_t offset = static_cast<uint32_t>(sector_idx) * flash_info_.sector_size;
    const size_t write_len = AlignUp(kStoreHeaderBytes + size, flash_info_.write_align);

    uint8_t tx_buf[kStoreBufBytes];
    std::memset(tx_buf, 0xFF, write_len);

    StoreHeader hdr{};
    hdr.magic = kStoreMagic;
    hdr.schema_version = cfg_.schema_version;
    hdr.payload_size = static_cast<uint16_t>(size);
    hdr.seq = (active_seq_ + 1u == 0u) ? 1u : (active_seq_ + 1u);
    hdr.crc32 = CalcStoreCrc(hdr, static_cast<const uint8_t *>(payload));

    std::memcpy(tx_buf, &hdr, sizeof(hdr));
    std::memcpy(tx_buf + kStoreHeaderBytes, payload, size);

    bsp_status_t st = RawErase(cfg_.backend, sector_idx);
    if (st != BSP_OK) {
        return st;
    }
    st = RawWrite(cfg_.backend, offset, tx_buf, write_len);
    if (st != BSP_OK) {
        return st;
    }

    uint8_t verify_buf[kStoreBufBytes];
    st = RawRead(cfg_.backend, offset, verify_buf, write_len);
    if (st != BSP_OK) {
        return st;
    }
    if (std::memcmp(tx_buf, verify_buf, write_len) != 0) {
        return BSP_ERR_IO;
    }

    active_slot_ = static_cast<int8_t>(target_slot);
    active_seq_ = hdr.seq;
    return BSP_OK;
}

bsp_status_t ParamStore::EraseAll() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const bsp_status_t st0 = RawErase(cfg_.backend, cfg_.slot_sector[0]);
    const bsp_status_t st1 = RawErase(cfg_.backend, cfg_.slot_sector[1]);
    active_slot_ = -1;
    active_seq_ = 0u;
    return (st0 != BSP_OK) ? st0 : st1;
}

uint32_t ParamStoreKV::SectorBase(uint8_t slot) const noexcept {
    return static_cast<uint32_t>(cfg_.slot_sector[slot]) * flash_info_.sector_size;
}

uint32_t ParamStoreKV::SectorHdrAlignedSize() const noexcept {
    return static_cast<uint32_t>(AlignUp(kKvSectorHdrBytes, flash_info_.write_align));
}

uint32_t ParamStoreKV::RecAlignedSize(uint16_t val_size) const noexcept {
    return static_cast<uint32_t>(
        AlignUp(kKvRecHdrBytes + static_cast<size_t>(val_size), flash_info_.write_align));
}

int ParamStoreKV::FindKey(uint16_t key_id) const noexcept {
    for (uint8_t i = 0u; i < key_count_; ++i) {
        if (index_[i].key_id == key_id) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void ParamStoreKV::IndexUpsert(uint16_t key_id, uint16_t val_size, uint32_t offset_in_sector,
                               uint32_t seq) noexcept {
    const int pos = FindKey(key_id);
    if (pos >= 0) {
        index_[pos].val_size = val_size;
        index_[pos].offset_in_sector = offset_in_sector;
        index_[pos].seq = seq;
        return;
    }
    if (key_count_ >= kParamKvMaxKeys) {
        return;
    }
    ParamKvIndex &e = index_[key_count_++];
    e.key_id = key_id;
    e.val_size = val_size;
    e.offset_in_sector = offset_in_sector;
    e.seq = seq;
}

void ParamStoreKV::IndexRemove(uint16_t key_id) noexcept {
    const int pos = FindKey(key_id);
    if (pos < 0) {
        return;
    }
    const uint8_t last = static_cast<uint8_t>(key_count_ - 1u);
    if (static_cast<uint8_t>(pos) != last) {
        index_[pos] = index_[last];
    }
    key_count_--;
}

bool ParamStoreKV::ProbeSectorHdr(uint8_t slot, uint32_t *gen_out) const noexcept {
    KvSectorHeader sh{};
    if (RawRead(cfg_.backend, SectorBase(slot), reinterpret_cast<uint8_t *>(&sh), sizeof(sh)) !=
        BSP_OK) {
        return false;
    }
    if (sh.magic != kKvSectorMagic || sh.generation == 0u || CalcKvSectorCrc(sh) != sh.crc32) {
        return false;
    }
    if (gen_out != nullptr) {
        *gen_out = sh.generation;
    }
    return true;
}

bsp_status_t ParamStoreKV::FormatSector(uint8_t slot, uint32_t generation) const noexcept {
    const uint8_t sector_idx = cfg_.slot_sector[slot];
    bsp_status_t st = RawErase(cfg_.backend, sector_idx);
    if (st != BSP_OK) {
        return st;
    }

    const uint32_t hdr_len = SectorHdrAlignedSize();
    uint8_t buf[kKvSectorHdrBytes + kMaxWriteAlign];
    std::memset(buf, 0xFF, hdr_len);

    KvSectorHeader sh{kKvSectorMagic, generation, 0u, 0u};
    sh.crc32 = CalcKvSectorCrc(sh);
    std::memcpy(buf, &sh, sizeof(sh));

    const uint32_t base = SectorBase(slot);
    st = RawWrite(cfg_.backend, base, buf, hdr_len);
    if (st != BSP_OK) {
        return st;
    }

    uint8_t verify[kKvSectorHdrBytes + kMaxWriteAlign];
    st = RawRead(cfg_.backend, base, verify, hdr_len);
    if (st != BSP_OK) {
        return st;
    }
    return (std::memcmp(buf, verify, hdr_len) == 0) ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t ParamStoreKV::WriteRecordAt(uint8_t slot, uint32_t rel_off, uint16_t key_id,
                                         uint16_t flags, const void *val, uint16_t val_size,
                                         uint32_t seq) const noexcept {
    const uint32_t write_len = RecAlignedSize(val_size);
    uint8_t tx_buf[kKvRecBufBytes];
    std::memset(tx_buf, 0xFF, write_len);

    KvRecordHeader rh{kKvRecordMagic, flags, key_id, val_size, seq, 0u};
    rh.crc32 = CalcKvRecCrc(rh, static_cast<const uint8_t *>(val));
    std::memcpy(tx_buf, &rh, sizeof(rh));
    if (val_size > 0u && val != nullptr) {
        std::memcpy(tx_buf + kKvRecHdrBytes, val, val_size);
    }

    const uint32_t abs_off = SectorBase(slot) + rel_off;
    bsp_status_t st = RawWrite(cfg_.backend, abs_off, tx_buf, write_len);
    if (st != BSP_OK) {
        return st;
    }

    uint8_t verify[kKvRecBufBytes];
    st = RawRead(cfg_.backend, abs_off, verify, write_len);
    if (st != BSP_OK) {
        return st;
    }
    return (std::memcmp(tx_buf, verify, write_len) == 0) ? BSP_OK : BSP_ERR_IO;
}

void ParamStoreKV::ScanActiveSector() noexcept {
    key_count_ = 0u;
    next_seq_ = 1u;

    const uint32_t base = SectorBase(active_slot_);
    const uint32_t sector_size = flash_info_.sector_size;
    const uint32_t align = flash_info_.write_align;
    uint32_t cursor = SectorHdrAlignedSize();
    uint8_t val_buf[kParamKvMaxValueBytes];

    while (cursor + kKvRecHdrBytes <= sector_size) {
        KvRecordHeader rh{};
        if (RawRead(cfg_.backend, base + cursor, reinterpret_cast<uint8_t *>(&rh), sizeof(rh)) !=
            BSP_OK) {
            break;
        }
        if (BufIsErasedFf(reinterpret_cast<const uint8_t *>(&rh), sizeof(rh))) {
            break;
        }
        if (rh.magic != kKvRecordMagic || rh.val_size > kParamKvMaxValueBytes || rh.seq == 0u) {
            /* 遇半写残帧按对齐步进探测下一个空白区，避免后续追加落在未擦除块上。 */
            cursor += align;
            continue;
        }

        const uint32_t rec_len = RecAlignedSize(rh.val_size);
        if (cursor + rec_len > sector_size) {
            break;
        }

        if (rh.val_size > 0u) {
            if (RawRead(cfg_.backend, base + cursor + kKvRecHdrBytes, val_buf, rh.val_size) !=
                BSP_OK) {
                break;
            }
        }

        if (CalcKvRecCrc(rh, (rh.val_size > 0u) ? val_buf : nullptr) == rh.crc32) {
            if ((rh.flags & kKvFlagDeleted) != 0u) {
                IndexRemove(rh.key_id);
            } else {
                IndexUpsert(rh.key_id, rh.val_size, cursor, rh.seq);
            }
            if (rh.seq >= next_seq_) {
                next_seq_ = rh.seq + 1u;
            }
        }

        cursor += rec_len;
    }

    write_cursor_ = cursor;
}

bsp_status_t ParamStoreKV::Compact() noexcept {
    const uint8_t dst_slot = (active_slot_ == 0u) ? 1u : 0u;
    const uint32_t new_gen = (active_gen_ == UINT32_MAX) ? 1u : (active_gen_ + 1u);

    bsp_status_t st = FormatSector(dst_slot, new_gen);
    if (st != BSP_OK) {
        return st;
    }

    uint32_t dst_cursor = SectorHdrAlignedSize();
    ParamKvIndex new_index[kParamKvMaxKeys]{};
    uint8_t val_buf[kParamKvMaxValueBytes];
    const uint32_t src_base = SectorBase(active_slot_);

    for (uint8_t i = 0u; i < key_count_; ++i) {
        const ParamKvIndex &e = index_[i];
        const uint32_t rec_len = RecAlignedSize(e.val_size);
        if (dst_cursor + rec_len > flash_info_.sector_size) {
            return BSP_ERR_NO_MEM;
        }

        st = RawRead(cfg_.backend, src_base + e.offset_in_sector + kKvRecHdrBytes, val_buf,
                     e.val_size);
        if (st != BSP_OK) {
            return st;
        }

        st = WriteRecordAt(dst_slot, dst_cursor, e.key_id, 0u, val_buf, e.val_size, e.seq);
        if (st != BSP_OK) {
            return st;
        }

        new_index[i] = e;
        new_index[i].offset_in_sector = dst_cursor;
        dst_cursor += rec_len;
    }

    /* 备份扇区全部回读校验通过后再切换并擦除旧扇区，写中断电旧扇区仍完好。 */
    const uint8_t old_slot = active_slot_;
    active_slot_ = dst_slot;
    active_gen_ = new_gen;
    write_cursor_ = dst_cursor;
    std::memcpy(index_, new_index, sizeof(ParamKvIndex) * key_count_);
    compact_count_++;
    (void)RawErase(cfg_.backend, cfg_.slot_sector[old_slot]);
    return BSP_OK;
}

bsp_status_t ParamStoreKV::Init(const ParamKvConfig &cfg) noexcept {
    if (cfg.slot_sector[0] == cfg.slot_sector[1]) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    flash_info_ = {};
    active_slot_ = 0u;
    active_gen_ = 0u;
    write_cursor_ = 0u;
    next_seq_ = 1u;
    key_count_ = 0u;
    compact_count_ = 0u;
    initialized_ = false;

    const bsp_status_t st = RawGetInfo(cfg_.backend, &flash_info_);
    if (st != BSP_OK) {
        return st;
    }

    if (flash_info_.sector_count < 2u || cfg_.slot_sector[0] >= flash_info_.sector_count ||
        cfg_.slot_sector[1] >= flash_info_.sector_count || flash_info_.write_align == 0u ||
        flash_info_.write_align > kMaxWriteAlign) {
        return BSP_ERR_INVALID_ARG;
    }

    uint32_t gen0 = 0u;
    uint32_t gen1 = 0u;
    const bool ok0 = ProbeSectorHdr(0u, &gen0);
    const bool ok1 = ProbeSectorHdr(1u, &gen1);

    if (ok0 && ok1) {
        if (gen1 >= gen0) {
            active_slot_ = 1u;
            active_gen_ = gen1;
        } else {
            active_slot_ = 0u;
            active_gen_ = gen0;
        }
    } else if (ok0) {
        active_slot_ = 0u;
        active_gen_ = gen0;
    } else if (ok1) {
        active_slot_ = 1u;
        active_gen_ = gen1;
    } else {
        active_slot_ = 0u;
        active_gen_ = 1u;
        const bsp_status_t fst = FormatSector(0u, 1u);
        if (fst != BSP_OK) {
            return fst;
        }
    }

    ScanActiveSector();
    initialized_ = true;
    return BSP_OK;
}

bsp_status_t ParamStoreKV::GetRaw(uint16_t key_id, void *out, size_t size) const noexcept {
    if (!initialized_ || out == nullptr || size == 0u || size > kParamKvMaxValueBytes) {
        return BSP_ERR_INVALID_ARG;
    }

    const int pos = FindKey(key_id);
    if (pos < 0) {
        return BSP_ERR_NOT_READY;
    }
    if (index_[pos].val_size != static_cast<uint16_t>(size)) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint32_t abs_off = SectorBase(active_slot_) + index_[pos].offset_in_sector;
    KvRecordHeader rh{};
    bsp_status_t st =
        RawRead(cfg_.backend, abs_off, reinterpret_cast<uint8_t *>(&rh), sizeof(rh));
    if (st != BSP_OK) {
        return st;
    }

    uint8_t val_buf[kParamKvMaxValueBytes];
    st = RawRead(cfg_.backend, abs_off + kKvRecHdrBytes, val_buf, size);
    if (st != BSP_OK) {
        return st;
    }

    if (rh.magic != kKvRecordMagic || rh.key_id != key_id ||
        rh.val_size != static_cast<uint16_t>(size) || CalcKvRecCrc(rh, val_buf) != rh.crc32) {
        return BSP_ERR_IO;
    }

    std::memcpy(out, val_buf, size);
    return BSP_OK;
}

bsp_status_t ParamStoreKV::SetRaw(uint16_t key_id, const void *val, size_t size) noexcept {
    if (!initialized_ || val == nullptr || size == 0u || size > kParamKvMaxValueBytes) {
        return BSP_ERR_INVALID_ARG;
    }

    /* 内容与当前已存值一致时跳过写入，减少 Flash 磨损。 */
    const int pos = FindKey(key_id);
    if (pos >= 0 && index_[pos].val_size == static_cast<uint16_t>(size)) {
        uint8_t cur[kParamKvMaxValueBytes];
        if (GetRaw(key_id, cur, size) == BSP_OK && std::memcmp(cur, val, size) == 0) {
            return BSP_OK;
        }
    }
    if (pos < 0 && key_count_ >= kParamKvMaxKeys) {
        return BSP_ERR_NO_MEM;
    }

    const uint32_t rec_len = RecAlignedSize(static_cast<uint16_t>(size));
    if (write_cursor_ + rec_len > flash_info_.sector_size) {
        const bsp_status_t cst = Compact();
        if (cst != BSP_OK) {
            return cst;
        }
        if (write_cursor_ + rec_len > flash_info_.sector_size) {
            return BSP_ERR_NO_MEM;
        }
    }

    const uint32_t seq = (next_seq_ == 0u) ? 1u : next_seq_;
    const uint32_t rec_off = write_cursor_;
    const bsp_status_t st = WriteRecordAt(active_slot_, rec_off, key_id, 0u, val,
                                          static_cast<uint16_t>(size), seq);
    if (st != BSP_OK) {
        return st;
    }

    IndexUpsert(key_id, static_cast<uint16_t>(size), rec_off, seq);
    write_cursor_ += rec_len;
    next_seq_ = seq + 1u;
    return BSP_OK;
}

bsp_status_t ParamStoreKV::Delete(uint16_t key_id) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    if (FindKey(key_id) < 0) {
        return BSP_OK;
    }

    const uint32_t rec_len = RecAlignedSize(0u);
    if (write_cursor_ + rec_len > flash_info_.sector_size) {
        IndexRemove(key_id);
        return Compact();
    }

    const uint32_t seq = (next_seq_ == 0u) ? 1u : next_seq_;
    const bsp_status_t st =
        WriteRecordAt(active_slot_, write_cursor_, key_id, kKvFlagDeleted, nullptr, 0u, seq);
    if (st != BSP_OK) {
        return st;
    }

    IndexRemove(key_id);
    write_cursor_ += rec_len;
    next_seq_ = seq + 1u;
    return BSP_OK;
}

bsp_status_t ParamStoreKV::EraseAll() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const bsp_status_t st1 = RawErase(cfg_.backend, cfg_.slot_sector[1]);
    const bsp_status_t st0 = FormatSector(0u, 1u);
    active_slot_ = 0u;
    active_gen_ = 1u;
    key_count_ = 0u;
    next_seq_ = 1u;
    write_cursor_ = SectorHdrAlignedSize();
    return (st0 != BSP_OK) ? st0 : st1;
}

} // namespace jf
