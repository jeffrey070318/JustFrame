/**
 * @file param_store.c
 * @brief 双扇区 Ping-Pong 掉电保护参数存储实现。
 */

#include "param_store.h"
#include "crc.h"
#include <string.h>

#define PARAM_STORE_MAGIC          0x5053464Au /* "JFSP" */
#define PARAM_STORE_MAX_WRITE_ALIGN 32u
#define PARAM_STORE_HEADER_BYTES   16u
#define PARAM_STORE_BUF_BYTES      (PARAM_STORE_HEADER_BYTES + PARAM_STORE_MAX_PAYLOAD_BYTES + PARAM_STORE_MAX_WRITE_ALIGN)

typedef struct
{
    uint32_t magic;
    uint16_t schema_version;
    uint16_t payload_size;
    uint32_t seq;
    uint32_t crc32;
} param_store_header_t;

_Static_assert(sizeof(param_store_header_t) == PARAM_STORE_HEADER_BYTES,
               "param_store_header_t 必须为 16 字节");

static bsp_status_t backend_get_info(const param_store_t *s, bsp_flash_info_t *info)
{
    if (s->cfg.backend != NULL && s->cfg.backend->get_info != NULL)
        return s->cfg.backend->get_info(info, s->cfg.backend->ctx);
    return bsp_flash_get_info(info);
}

static bsp_status_t backend_erase(const param_store_t *s, uint8_t sector_idx)
{
    if (s->cfg.backend != NULL && s->cfg.backend->erase_sector != NULL)
        return s->cfg.backend->erase_sector(sector_idx, s->cfg.backend->ctx);
    return bsp_flash_erase_sector(sector_idx);
}

static bsp_status_t backend_write(const param_store_t *s, uint32_t offset,
                                  const uint8_t *data, size_t len)
{
    if (s->cfg.backend != NULL && s->cfg.backend->write != NULL)
        return s->cfg.backend->write(offset, data, len, s->cfg.backend->ctx);
    return bsp_flash_write(offset, data, len);
}

static bsp_status_t backend_read(const param_store_t *s, uint32_t offset,
                                 uint8_t *out, size_t len)
{
    if (s->cfg.backend != NULL && s->cfg.backend->read != NULL)
        return s->cfg.backend->read(offset, out, len, s->cfg.backend->ctx);
    return bsp_flash_read(offset, out, len);
}

static size_t align_up(size_t val, uint32_t align)
{
    if (align <= 1u)
        return val;
    const size_t rem = val % (size_t)align;
    return (rem == 0u) ? val : (val + ((size_t)align - rem));
}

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

    if (backend_read(store, offset, buf, total) != BSP_OK)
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

    const bsp_status_t st = backend_get_info(store, &store->flash_info);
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

    bsp_status_t st = backend_erase(store, sector_idx);
    if (st != BSP_OK)
        return st;

    st = backend_write(store, offset, tx_buf, write_len);
    if (st != BSP_OK)
        return st;

    /* 回读校验确保落盘完整后再切换活动槽位。 */
    uint8_t verify_buf[PARAM_STORE_BUF_BYTES];
    st = backend_read(store, offset, verify_buf, write_len);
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

    bsp_status_t st0 = backend_erase(store, store->cfg.slot_sector[0]);
    bsp_status_t st1 = backend_erase(store, store->cfg.slot_sector[1]);
    store->active_slot = -1;
    store->active_seq = 0u;
    return (st0 != BSP_OK) ? st0 : st1;
}
