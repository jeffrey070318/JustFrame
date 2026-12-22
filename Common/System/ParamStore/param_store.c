/**
 * @file param_store.c
 * @brief 双扇区 Ping-Pong 与多 Key 追加日志磨损均衡参数存储实现（全 CRC32 + 回读确认）。
 */

#include "param_store.h"
#include "crc.h"
#include <string.h>

#define PARAM_STORE_MAGIC           0x5053464Au /* "JFSP" */
#define PARAM_KV_SECTOR_MAGIC       0x564B464Au /* "JFKV" */
#define PARAM_KV_RECORD_MAGIC       0x524Bu     /* "KR" */
#define PARAM_KV_FLAG_DELETED       0x0001u
#define PARAM_STORE_MAX_WRITE_ALIGN 32u
#define PARAM_STORE_HEADER_BYTES    16u
#define PARAM_KV_SECTOR_HDR_BYTES   16u
#define PARAM_KV_REC_HDR_BYTES      16u
#define PARAM_STORE_BUF_BYTES \
    (PARAM_STORE_HEADER_BYTES + PARAM_STORE_MAX_PAYLOAD_BYTES + PARAM_STORE_MAX_WRITE_ALIGN)
#define PARAM_KV_REC_BUF_BYTES \
    (PARAM_KV_REC_HDR_BYTES + PARAM_KV_MAX_VALUE_BYTES + PARAM_STORE_MAX_WRITE_ALIGN)

typedef struct
{
    uint32_t magic;
    uint16_t schema_version;
    uint16_t payload_size;
    uint32_t seq;
    uint32_t crc32;
} param_store_header_t;

typedef struct
{
    uint32_t magic;
    uint32_t generation;
    uint32_t reserved;
    uint32_t crc32;
} param_kv_sector_hdr_t;

typedef struct
{
    uint16_t magic;
    uint16_t flags;
    uint16_t key_id;
    uint16_t val_size;
    uint32_t seq;
    uint32_t crc32;
} param_kv_rec_hdr_t;

_Static_assert(sizeof(param_store_header_t) == PARAM_STORE_HEADER_BYTES,
               "param_store_header_t 必须为 16 字节");
_Static_assert(sizeof(param_kv_sector_hdr_t) == PARAM_KV_SECTOR_HDR_BYTES,
               "param_kv_sector_hdr_t 必须为 16 字节");
_Static_assert(sizeof(param_kv_rec_hdr_t) == PARAM_KV_REC_HDR_BYTES,
               "param_kv_rec_hdr_t 必须为 16 字节");

static bsp_status_t raw_get_info(const param_store_backend_t *be, bsp_flash_info_t *info)
{
    if (be != NULL && be->get_info != NULL)
        return be->get_info(info, be->ctx);
    return bsp_flash_get_info(info);
}

static bsp_status_t raw_erase(const param_store_backend_t *be, uint8_t sector_idx)
{
    if (be != NULL && be->erase_sector != NULL)
        return be->erase_sector(sector_idx, be->ctx);
    return bsp_flash_erase_sector(sector_idx);
}

static bsp_status_t raw_write(const param_store_backend_t *be, uint32_t offset,
                              const uint8_t *data, size_t len)
{
    if (be != NULL && be->write != NULL)
        return be->write(offset, data, len, be->ctx);
    return bsp_flash_write(offset, data, len);
}

static bsp_status_t raw_read(const param_store_backend_t *be, uint32_t offset,
                             uint8_t *out, size_t len)
{
    if (be != NULL && be->read != NULL)
        return be->read(offset, out, len, be->ctx);
    return bsp_flash_read(offset, out, len);
}

static size_t align_up(size_t val, uint32_t align)
{
    if (align <= 1u)
        return val;
    const size_t rem = val % (size_t)align;
    return (rem == 0u) ? val : (val + ((size_t)align - rem));
}

static bool buf_is_erased_ff(const uint8_t *buf, size_t len)
{
    for (size_t i = 0u; i < len; ++i)
    {
        if (buf[i] != 0xFFu)
            return false;
    }
    return true;
}

/* ==================== 1. 原有单结构 Ping-Pong 模式 ==================== */

static uint32_t calc_record_crc(const param_store_header_t *hdr, const uint8_t *payload)
{
    uint32_t crc = crc32_ieee_update(0u, (const uint8_t *)hdr, 12u);
    return crc32_ieee_update(crc, payload, hdr->payload_size);
}

static bool probe_slot(const param_store_t *store, uint8_t slot_idx,
                       uint32_t *seq_out, uint8_t *payload_out)
{
    const uint32_t offset = (uint32_t)store->cfg.slot_sector[slot_idx] * store->flash_info.sector_size;
    uint8_t buf[PARAM_STORE_HEADER_BYTES + PARAM_STORE_MAX_PAYLOAD_BYTES];
    const size_t total = PARAM_STORE_HEADER_BYTES + (size_t)store->cfg.payload_size;

    if (raw_read(store->cfg.backend, offset, buf, total) != BSP_OK)
        return false;

    param_store_header_t hdr;
    memcpy(&hdr, buf, sizeof(hdr));
    if (hdr.magic != PARAM_STORE_MAGIC ||
        hdr.schema_version != store->cfg.schema_version ||
        hdr.payload_size != store->cfg.payload_size ||
        hdr.seq == 0u)
        return false;

    const uint8_t *payload = buf + PARAM_STORE_HEADER_BYTES;
    if (calc_record_crc(&hdr, payload) != hdr.crc32)
        return false;

    if (seq_out != NULL)
        *seq_out = hdr.seq;
    if (payload_out != NULL)
        memcpy(payload_out, payload, store->cfg.payload_size);
    return true;
}

bsp_status_t param_store_init(param_store_t *store, const param_store_cfg_t *cfg)
{
    if (store == NULL || cfg == NULL ||
        cfg->payload_size == 0u || cfg->payload_size > PARAM_STORE_MAX_PAYLOAD_BYTES ||
        cfg->slot_sector[0] == cfg->slot_sector[1])
        return BSP_ERR_INVALID_ARG;

    memset(store, 0, sizeof(*store));
    store->cfg = *cfg;
    store->active_slot = -1;

    const bsp_status_t st = raw_get_info(cfg->backend, &store->flash_info);
    if (st != BSP_OK)
        return st;

    if (store->flash_info.sector_count < 2u ||
        cfg->slot_sector[0] >= store->flash_info.sector_count ||
        cfg->slot_sector[1] >= store->flash_info.sector_count ||
        store->flash_info.write_align == 0u ||
        store->flash_info.write_align > PARAM_STORE_MAX_WRITE_ALIGN)
        return BSP_ERR_INVALID_ARG;

    const size_t record_len = align_up(PARAM_STORE_HEADER_BYTES + (size_t)cfg->payload_size,
                                       store->flash_info.write_align);
    if (record_len > store->flash_info.sector_size)
        return BSP_ERR_NO_MEM;

    uint32_t seq0 = 0u;
    uint32_t seq1 = 0u;
    const bool ok0 = probe_slot(store, 0u, &seq0, NULL);
    const bool ok1 = probe_slot(store, 1u, &seq1, NULL);

    if (ok0 && ok1)
    {
        if (seq1 >= seq0)
        {
            store->active_slot = 1;
            store->active_seq = seq1;
        }
        else
        {
            store->active_slot = 0;
            store->active_seq = seq0;
        }
    }
    else if (ok0)
    {
        store->active_slot = 0;
        store->active_seq = seq0;
    }
    else if (ok1)
    {
        store->active_slot = 1;
        store->active_seq = seq1;
    }

    store->initialized = true;
    return BSP_OK;
}

bsp_status_t param_store_load(param_store_t *store, void *out_payload, size_t out_size)
{
    if (store == NULL || !store->initialized || out_payload == NULL ||
        out_size != (size_t)store->cfg.payload_size)
        return BSP_ERR_INVALID_ARG;

    if (store->active_slot < 0)
        return BSP_ERR_NOT_READY;

    uint32_t seq = 0u;
    if (!probe_slot(store, (uint8_t)store->active_slot, &seq, (uint8_t *)out_payload))
    {
        const uint8_t fallback = (store->active_slot == 0) ? 1u : 0u;
        if (!probe_slot(store, fallback, &seq, (uint8_t *)out_payload))
            return BSP_ERR_IO;
        store->active_slot = (int8_t)fallback;
        store->active_seq = seq;
    }

    return BSP_OK;
}

bsp_status_t param_store_save(param_store_t *store, const void *payload, size_t size)
{
    if (store == NULL || !store->initialized || payload == NULL ||
        size != (size_t)store->cfg.payload_size)
        return BSP_ERR_INVALID_ARG;

    const uint8_t target_slot = (store->active_slot == 0) ? 1u : 0u;
    const uint8_t sector_idx = store->cfg.slot_sector[target_slot];
    const uint32_t offset = (uint32_t)sector_idx * store->flash_info.sector_size;
    const size_t total_raw = PARAM_STORE_HEADER_BYTES + size;
    const size_t write_len = align_up(total_raw, store->flash_info.write_align);

    uint8_t tx_buf[PARAM_STORE_BUF_BYTES];
    memset(tx_buf, 0xFF, write_len);

    param_store_header_t hdr;
    hdr.magic = PARAM_STORE_MAGIC;
    hdr.schema_version = store->cfg.schema_version;
    hdr.payload_size = (uint16_t)size;
    hdr.seq = store->active_seq + 1u;
    if (hdr.seq == 0u)
        hdr.seq = 1u;
    hdr.crc32 = calc_record_crc(&hdr, (const uint8_t *)payload);

    memcpy(tx_buf, &hdr, sizeof(hdr));
    memcpy(tx_buf + PARAM_STORE_HEADER_BYTES, payload, size);

    bsp_status_t st = raw_erase(store->cfg.backend, sector_idx);
    if (st != BSP_OK)
        return st;

    st = raw_write(store->cfg.backend, offset, tx_buf, write_len);
    if (st != BSP_OK)
        return st;

    uint8_t verify_buf[PARAM_STORE_BUF_BYTES];
    st = raw_read(store->cfg.backend, offset, verify_buf, write_len);
    if (st != BSP_OK)
        return st;
    if (memcmp(tx_buf, verify_buf, write_len) != 0)
        return BSP_ERR_IO;

    store->active_slot = (int8_t)target_slot;
    store->active_seq = hdr.seq;
    return BSP_OK;
}

bsp_status_t param_store_erase_all(param_store_t *store)
{
    if (store == NULL || !store->initialized)
        return BSP_ERR_INVALID_ARG;

    const bsp_status_t st0 = raw_erase(store->cfg.backend, store->cfg.slot_sector[0]);
    const bsp_status_t st1 = raw_erase(store->cfg.backend, store->cfg.slot_sector[1]);
    store->active_slot = -1;
    store->active_seq = 0u;
    return (st0 != BSP_OK) ? st0 : st1;
}

/* ==================== 2. 多 Key 扇区内追加日志磨损均衡模式 ==================== */

static uint32_t kv_sector_hdr_crc(const param_kv_sector_hdr_t *sh)
{
    return crc32_ieee((const uint8_t *)sh, 12u);
}

static uint32_t kv_rec_crc(const param_kv_rec_hdr_t *rh, const uint8_t *val)
{
    uint32_t crc = crc32_ieee_update(0u, (const uint8_t *)rh, 12u);
    if (rh->val_size > 0u && val != NULL)
        crc = crc32_ieee_update(crc, val, rh->val_size);
    return crc;
}

static uint32_t kv_sector_base(const param_kv_t *kv, uint8_t slot)
{
    return (uint32_t)kv->cfg.slot_sector[slot] * kv->flash_info.sector_size;
}

static uint32_t kv_sector_hdr_aligned_size(const param_kv_t *kv)
{
    return (uint32_t)align_up(PARAM_KV_SECTOR_HDR_BYTES, kv->flash_info.write_align);
}

static uint32_t kv_rec_aligned_size(const param_kv_t *kv, uint16_t val_size)
{
    return (uint32_t)align_up(PARAM_KV_REC_HDR_BYTES + (size_t)val_size, kv->flash_info.write_align);
}

static int kv_find_key(const param_kv_t *kv, uint16_t key_id)
{
    for (uint8_t i = 0u; i < kv->key_count; ++i)
    {
        if (kv->index[i].key_id == key_id)
            return (int)i;
    }
    return -1;
}

static void kv_index_upsert(param_kv_t *kv, uint16_t key_id, uint16_t val_size,
                            uint32_t offset_in_sector, uint32_t seq)
{
    const int pos = kv_find_key(kv, key_id);
    if (pos >= 0)
    {
        kv->index[pos].val_size = val_size;
        kv->index[pos].offset_in_sector = offset_in_sector;
        kv->index[pos].seq = seq;
        return;
    }
    if (kv->key_count >= PARAM_KV_MAX_KEYS)
        return;
    param_kv_index_t *e = &kv->index[kv->key_count++];
    e->key_id = key_id;
    e->val_size = val_size;
    e->offset_in_sector = offset_in_sector;
    e->seq = seq;
}

static void kv_index_remove(param_kv_t *kv, uint16_t key_id)
{
    const int pos = kv_find_key(kv, key_id);
    if (pos < 0)
        return;
    const uint8_t last = (uint8_t)(kv->key_count - 1u);
    if ((uint8_t)pos != last)
        kv->index[pos] = kv->index[last];
    kv->key_count--;
}

static bool kv_probe_sector_hdr(const param_kv_t *kv, uint8_t slot, uint32_t *gen_out)
{
    param_kv_sector_hdr_t sh;
    if (raw_read(kv->cfg.backend, kv_sector_base(kv, slot), (uint8_t *)&sh, sizeof(sh)) != BSP_OK)
        return false;
    if (sh.magic != PARAM_KV_SECTOR_MAGIC || sh.generation == 0u ||
        kv_sector_hdr_crc(&sh) != sh.crc32)
        return false;
    if (gen_out != NULL)
        *gen_out = sh.generation;
    return true;
}

static bsp_status_t kv_format_sector(const param_kv_t *kv, uint8_t slot, uint32_t generation)
{
    const uint8_t sector_idx = kv->cfg.slot_sector[slot];
    bsp_status_t st = raw_erase(kv->cfg.backend, sector_idx);
    if (st != BSP_OK)
        return st;

    const uint32_t hdr_len = kv_sector_hdr_aligned_size(kv);
    uint8_t buf[PARAM_KV_SECTOR_HDR_BYTES + PARAM_STORE_MAX_WRITE_ALIGN];
    memset(buf, 0xFF, hdr_len);

    param_kv_sector_hdr_t sh = {
        .magic = PARAM_KV_SECTOR_MAGIC,
        .generation = generation,
        .reserved = 0u,
        .crc32 = 0u,
    };
    sh.crc32 = kv_sector_hdr_crc(&sh);
    memcpy(buf, &sh, sizeof(sh));

    const uint32_t base = kv_sector_base(kv, slot);
    st = raw_write(kv->cfg.backend, base, buf, hdr_len);
    if (st != BSP_OK)
        return st;

    uint8_t verify[PARAM_KV_SECTOR_HDR_BYTES + PARAM_STORE_MAX_WRITE_ALIGN];
    st = raw_read(kv->cfg.backend, base, verify, hdr_len);
    if (st != BSP_OK)
        return st;
    return (memcmp(buf, verify, hdr_len) == 0) ? BSP_OK : BSP_ERR_IO;
}

static bsp_status_t kv_write_record_at(const param_kv_t *kv, uint8_t slot, uint32_t rel_off,
                                       uint16_t key_id, uint16_t flags, const void *val,
                                       uint16_t val_size, uint32_t seq)
{
    const uint32_t write_len = kv_rec_aligned_size(kv, val_size);
    uint8_t tx_buf[PARAM_KV_REC_BUF_BYTES];
    memset(tx_buf, 0xFF, write_len);

    param_kv_rec_hdr_t rh = {
        .magic = PARAM_KV_RECORD_MAGIC,
        .flags = flags,
        .key_id = key_id,
        .val_size = val_size,
        .seq = seq,
        .crc32 = 0u,
    };
    rh.crc32 = kv_rec_crc(&rh, (const uint8_t *)val);
    memcpy(tx_buf, &rh, sizeof(rh));
    if (val_size > 0u && val != NULL)
        memcpy(tx_buf + PARAM_KV_REC_HDR_BYTES, val, val_size);

    const uint32_t abs_off = kv_sector_base(kv, slot) + rel_off;
    bsp_status_t st = raw_write(kv->cfg.backend, abs_off, tx_buf, write_len);
    if (st != BSP_OK)
        return st;

    uint8_t verify[PARAM_KV_REC_BUF_BYTES];
    st = raw_read(kv->cfg.backend, abs_off, verify, write_len);
    if (st != BSP_OK)
        return st;
    return (memcmp(tx_buf, verify, write_len) == 0) ? BSP_OK : BSP_ERR_IO;
}

static void kv_scan_active_sector(param_kv_t *kv)
{
    kv->key_count = 0u;
    kv->next_seq = 1u;

    const uint32_t base = kv_sector_base(kv, kv->active_slot);
    const uint32_t sector_size = kv->flash_info.sector_size;
    const uint32_t align = kv->flash_info.write_align;
    uint32_t cursor = kv_sector_hdr_aligned_size(kv);
    uint8_t val_buf[PARAM_KV_MAX_VALUE_BYTES];

    while (cursor + PARAM_KV_REC_HDR_BYTES <= sector_size)
    {
        param_kv_rec_hdr_t rh;
        if (raw_read(kv->cfg.backend, base + cursor, (uint8_t *)&rh, sizeof(rh)) != BSP_OK)
            break;

        if (buf_is_erased_ff((const uint8_t *)&rh, sizeof(rh)))
            break;

        if (rh.magic != PARAM_KV_RECORD_MAGIC || rh.val_size > PARAM_KV_MAX_VALUE_BYTES ||
            rh.seq == 0u)
        {
            /* 遇半写残帧按写入对齐步进探测下一个空白区，避免后续追加落在未擦除块上。 */
            cursor += align;
            continue;
        }

        const uint32_t rec_len = kv_rec_aligned_size(kv, rh.val_size);
        if (cursor + rec_len > sector_size)
            break;

        bool crc_ok = true;
        if (rh.val_size > 0u)
        {
            if (raw_read(kv->cfg.backend, base + cursor + PARAM_KV_REC_HDR_BYTES, val_buf,
                         rh.val_size) != BSP_OK)
                break;
        }
        crc_ok = (kv_rec_crc(&rh, (rh.val_size > 0u) ? val_buf : NULL) == rh.crc32);

        if (crc_ok)
        {
            if ((rh.flags & PARAM_KV_FLAG_DELETED) != 0u)
                kv_index_remove(kv, rh.key_id);
            else
                kv_index_upsert(kv, rh.key_id, rh.val_size, cursor, rh.seq);

            if (rh.seq >= kv->next_seq)
                kv->next_seq = rh.seq + 1u;
        }

        cursor += rec_len;
    }

    kv->write_cursor = cursor;
}

static bsp_status_t kv_compact(param_kv_t *kv)
{
    const uint8_t dst_slot = (kv->active_slot == 0u) ? 1u : 0u;
    const uint32_t new_gen = (kv->active_gen == UINT32_MAX) ? 1u : (kv->active_gen + 1u);

    bsp_status_t st = kv_format_sector(kv, dst_slot, new_gen);
    if (st != BSP_OK)
        return st;

    uint32_t dst_cursor = kv_sector_hdr_aligned_size(kv);
    param_kv_index_t new_index[PARAM_KV_MAX_KEYS];
    uint8_t val_buf[PARAM_KV_MAX_VALUE_BYTES];
    const uint32_t src_base = kv_sector_base(kv, kv->active_slot);

    for (uint8_t i = 0u; i < kv->key_count; ++i)
    {
        const param_kv_index_t *e = &kv->index[i];
        const uint32_t rec_len = kv_rec_aligned_size(kv, e->val_size);
        if (dst_cursor + rec_len > kv->flash_info.sector_size)
            return BSP_ERR_NO_MEM;

        st = raw_read(kv->cfg.backend, src_base + e->offset_in_sector + PARAM_KV_REC_HDR_BYTES,
                      val_buf, e->val_size);
        if (st != BSP_OK)
            return st;

        st = kv_write_record_at(kv, dst_slot, dst_cursor, e->key_id, 0u, val_buf, e->val_size,
                                e->seq);
        if (st != BSP_OK)
            return st;

        new_index[i] = *e;
        new_index[i].offset_in_sector = dst_cursor;
        dst_cursor += rec_len;
    }

    /* 备份扇区全部回读校验通过后再切换活动扇区，最后擦除旧扇区，写中断电旧扇区仍完好。 */
    const uint8_t old_slot = kv->active_slot;
    kv->active_slot = dst_slot;
    kv->active_gen = new_gen;
    kv->write_cursor = dst_cursor;
    memcpy(kv->index, new_index, sizeof(param_kv_index_t) * kv->key_count);
    kv->compact_count++;
    (void)raw_erase(kv->cfg.backend, kv->cfg.slot_sector[old_slot]);
    return BSP_OK;
}

bsp_status_t param_kv_init(param_kv_t *kv, const param_kv_cfg_t *cfg)
{
    if (kv == NULL || cfg == NULL || cfg->slot_sector[0] == cfg->slot_sector[1])
        return BSP_ERR_INVALID_ARG;

    memset(kv, 0, sizeof(*kv));
    kv->cfg = *cfg;

    const bsp_status_t st = raw_get_info(cfg->backend, &kv->flash_info);
    if (st != BSP_OK)
        return st;

    if (kv->flash_info.sector_count < 2u ||
        cfg->slot_sector[0] >= kv->flash_info.sector_count ||
        cfg->slot_sector[1] >= kv->flash_info.sector_count ||
        kv->flash_info.write_align == 0u ||
        kv->flash_info.write_align > PARAM_STORE_MAX_WRITE_ALIGN)
        return BSP_ERR_INVALID_ARG;

    uint32_t gen0 = 0u;
    uint32_t gen1 = 0u;
    const bool ok0 = kv_probe_sector_hdr(kv, 0u, &gen0);
    const bool ok1 = kv_probe_sector_hdr(kv, 1u, &gen1);

    if (ok0 && ok1)
    {
        if (gen1 >= gen0)
        {
            kv->active_slot = 1u;
            kv->active_gen = gen1;
        }
        else
        {
            kv->active_slot = 0u;
            kv->active_gen = gen0;
        }
    }
    else if (ok0)
    {
        kv->active_slot = 0u;
        kv->active_gen = gen0;
    }
    else if (ok1)
    {
        kv->active_slot = 1u;
        kv->active_gen = gen1;
    }
    else
    {
        kv->active_slot = 0u;
        kv->active_gen = 1u;
        const bsp_status_t fst = kv_format_sector(kv, 0u, 1u);
        if (fst != BSP_OK)
            return fst;
    }

    kv_scan_active_sector(kv);
    kv->initialized = true;
    return BSP_OK;
}

bsp_status_t param_kv_get(const param_kv_t *kv, uint16_t key_id, void *out, size_t size)
{
    if (kv == NULL || !kv->initialized || out == NULL || size == 0u ||
        size > PARAM_KV_MAX_VALUE_BYTES)
        return BSP_ERR_INVALID_ARG;

    const int pos = kv_find_key(kv, key_id);
    if (pos < 0)
        return BSP_ERR_NOT_READY;
    if (kv->index[pos].val_size != (uint16_t)size)
        return BSP_ERR_INVALID_ARG;

    const uint32_t abs_off = kv_sector_base(kv, kv->active_slot) + kv->index[pos].offset_in_sector;
    param_kv_rec_hdr_t rh;
    bsp_status_t st = raw_read(kv->cfg.backend, abs_off, (uint8_t *)&rh, sizeof(rh));
    if (st != BSP_OK)
        return st;

    uint8_t val_buf[PARAM_KV_MAX_VALUE_BYTES];
    st = raw_read(kv->cfg.backend, abs_off + PARAM_KV_REC_HDR_BYTES, val_buf, size);
    if (st != BSP_OK)
        return st;

    if (rh.magic != PARAM_KV_RECORD_MAGIC || rh.key_id != key_id ||
        rh.val_size != (uint16_t)size || kv_rec_crc(&rh, val_buf) != rh.crc32)
        return BSP_ERR_IO;

    memcpy(out, val_buf, size);
    return BSP_OK;
}

bsp_status_t param_kv_set(param_kv_t *kv, uint16_t key_id, const void *val, size_t size)
{
    if (kv == NULL || !kv->initialized || val == NULL || size == 0u ||
        size > PARAM_KV_MAX_VALUE_BYTES)
        return BSP_ERR_INVALID_ARG;

    /* 写入值与当前已存储值完全相同时跳过 Flash 写入，减少磨损。 */
    const int pos = kv_find_key(kv, key_id);
    if (pos >= 0 && kv->index[pos].val_size == (uint16_t)size)
    {
        uint8_t cur[PARAM_KV_MAX_VALUE_BYTES];
        if (param_kv_get(kv, key_id, cur, size) == BSP_OK && memcmp(cur, val, size) == 0)
            return BSP_OK;
    }
    if (pos < 0 && kv->key_count >= PARAM_KV_MAX_KEYS)
        return BSP_ERR_NO_MEM;

    const uint32_t rec_len = kv_rec_aligned_size(kv, (uint16_t)size);
    if (kv->write_cursor + rec_len > kv->flash_info.sector_size)
    {
        const bsp_status_t cst = kv_compact(kv);
        if (cst != BSP_OK)
            return cst;
        if (kv->write_cursor + rec_len > kv->flash_info.sector_size)
            return BSP_ERR_NO_MEM;
    }

    const uint32_t seq = (kv->next_seq == 0u) ? 1u : kv->next_seq;
    const uint32_t rec_off = kv->write_cursor;
    const bsp_status_t st = kv_write_record_at(kv, kv->active_slot, rec_off, key_id, 0u, val,
                                               (uint16_t)size, seq);
    if (st != BSP_OK)
        return st;

    kv_index_upsert(kv, key_id, (uint16_t)size, rec_off, seq);
    kv->write_cursor += rec_len;
    kv->next_seq = seq + 1u;
    return BSP_OK;
}

bsp_status_t param_kv_delete(param_kv_t *kv, uint16_t key_id)
{
    if (kv == NULL || !kv->initialized)
        return BSP_ERR_INVALID_ARG;
    if (kv_find_key(kv, key_id) < 0)
        return BSP_OK;

    const uint32_t rec_len = kv_rec_aligned_size(kv, 0u);
    if (kv->write_cursor + rec_len > kv->flash_info.sector_size)
    {
        kv_index_remove(kv, key_id);
        return kv_compact(kv);
    }

    const uint32_t seq = (kv->next_seq == 0u) ? 1u : kv->next_seq;
    const bsp_status_t st = kv_write_record_at(kv, kv->active_slot, kv->write_cursor, key_id,
                                               PARAM_KV_FLAG_DELETED, NULL, 0u, seq);
    if (st != BSP_OK)
        return st;

    kv_index_remove(kv, key_id);
    kv->write_cursor += rec_len;
    kv->next_seq = seq + 1u;
    return BSP_OK;
}

bsp_status_t param_kv_erase_all(param_kv_t *kv)
{
    if (kv == NULL || !kv->initialized)
        return BSP_ERR_INVALID_ARG;

    const bsp_status_t st1 = raw_erase(kv->cfg.backend, kv->cfg.slot_sector[1]);
    const bsp_status_t st0 = kv_format_sector(kv, 0u, 1u);
    kv->active_slot = 0u;
    kv->active_gen = 1u;
    kv->key_count = 0u;
    kv->next_seq = 1u;
    kv->write_cursor = kv_sector_hdr_aligned_size(kv);
    return (st0 != BSP_OK) ? st0 : st1;
}
