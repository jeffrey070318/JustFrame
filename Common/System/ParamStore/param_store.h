/**
 * @file param_store.h
 * @brief 双扇区掉电保护参数存储：支持单结构 Ping-Pong 模式与多 Key 追加日志磨损均衡模式（全 CRC32 + 回读确认）。
 */

#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_flash.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PARAM_STORE_MAX_PAYLOAD_BYTES 512u
#define PARAM_KV_MAX_VALUE_BYTES      128u
#define PARAM_KV_MAX_KEYS             24u

/* 可注入存储后端（为 NULL 时默认使用 Common/BSP 的 bsp_flash 接口）。 */
typedef struct
{
    bsp_status_t (*get_info)(bsp_flash_info_t *info, void *ctx);
    bsp_status_t (*erase_sector)(uint8_t sector_idx, void *ctx);
    bsp_status_t (*write)(uint32_t offset, const uint8_t *data, size_t len, void *ctx);
    bsp_status_t (*read)(uint32_t offset, uint8_t *out, size_t len, void *ctx);
    void *ctx;
} param_store_backend_t;

typedef struct
{
    uint16_t schema_version; /* 参数结构体版本号，变更后旧数据自动拒收 */
    uint16_t payload_size;   /* 参数载荷字节数，须满足 1 .. PARAM_STORE_MAX_PAYLOAD_BYTES */
    uint8_t slot_sector[2];  /* 两个 Ping-Pong 逻辑扇区索引（须互异且在板卡扇区范围内） */
    const param_store_backend_t *backend; /* NULL 表示直接使用 bsp_flash */
} param_store_cfg_t;

typedef struct
{
    param_store_cfg_t cfg;
    bsp_flash_info_t flash_info;
    uint32_t active_seq;
    int8_t active_slot; /* 0 或 1，尚未找到有效槽位时为 -1 */
    bool initialized;
} param_store_t;

/* 初始化并扫描两个槽位，确定最新合法槽位与序号；均无效时不报错，active_slot 置 -1。 */
bsp_status_t param_store_init(param_store_t *store, const param_store_cfg_t *cfg);

/* 加载最新合法参数到 out_payload；无有效数据时返回 BSP_ERR_NOT_READY。 */
bsp_status_t param_store_load(param_store_t *store, void *out_payload, size_t out_size);

/* 交替擦写非活动槽位并回读校验，写中断电不会破坏旧有效槽位。 */
bsp_status_t param_store_save(param_store_t *store, const void *payload, size_t size);

/* 擦除两个槽位恢复出厂空白态。 */
bsp_status_t param_store_erase_all(param_store_t *store);

/* ==================== 多 Key 扇区内追加日志模式（大幅降低扇区擦除频次） ==================== */

typedef struct
{
    uint8_t slot_sector[2];               /* 两个互备扇区索引，满区自动压缩切换并保留掉电完整性 */
    const param_store_backend_t *backend; /* NULL 表示直接使用 bsp_flash */
} param_kv_cfg_t;

typedef struct
{
    uint16_t key_id;
    uint16_t val_size;
    uint32_t offset_in_sector;
    uint32_t seq;
} param_kv_index_t;

typedef struct
{
    param_kv_cfg_t cfg;
    bsp_flash_info_t flash_info;
    uint8_t active_slot;
    uint32_t active_gen;
    uint32_t write_cursor;
    uint32_t next_seq;
    param_kv_index_t index[PARAM_KV_MAX_KEYS];
    uint8_t key_count;
    uint32_t compact_count;
    bool initialized;
} param_kv_t;

/* 扫描双扇区建立最新合法 Key 内存索引；自动跳过半写残帧并按最新合法 generation 恢复。 */
bsp_status_t param_kv_init(param_kv_t *kv, const param_kv_cfg_t *cfg);

/* 读取指定 key_id 最新值（实时 CRC32 复检）；不存在返回 BSP_ERR_NOT_READY，尺寸不匹配返回 INVALID_ARG。 */
bsp_status_t param_kv_get(const param_kv_t *kv, uint16_t key_id, void *out, size_t size);

/* 追加写入指定 key_id（内容相同自动跳过写 Flash；扇区满时自动压缩搬移到备份扇区后再擦旧扇区）。 */
bsp_status_t param_kv_set(param_kv_t *kv, uint16_t key_id, const void *val, size_t size);

/* 删除指定 key_id（追加 tombstone 记录，后续读取返回 BSP_ERR_NOT_READY，压缩时自动回收空间）。 */
bsp_status_t param_kv_delete(param_kv_t *kv, uint16_t key_id);

/* 擦除双扇区清空所有键值。 */
bsp_status_t param_kv_erase_all(param_kv_t *kv);


#ifdef __cplusplus
}
#endif

#endif
