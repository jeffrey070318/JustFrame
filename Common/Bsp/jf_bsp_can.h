/**
 * @file jf_bsp_can.h
 * @brief 平台无关 CAN / FDCAN 总线与设备路由接口，隔离 bxCAN 与 FDCAN 句柄差异。
 */

#ifndef JF_BSP_CAN_H
#define JF_BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "jf_bsp_status.h"

/* 逻辑 CAN 总线编号；不存在于当前板卡的总线将在初始化或注册时返回错误。 */
typedef enum
{
    JF_CAN_BUS_1 = 0,
    JF_CAN_BUS_2 = 1,
    JF_CAN_BUS_3 = 2,
    JF_CAN_BUS_MAX
} jf_can_bus_t;

/* 总线运行模式；KEEP 表示保留 CubeMX 默认配置，FD_5M 仅在 FDCAN 平台受支持。 */
typedef enum
{
    JF_CAN_MODE_KEEP = 0,
    JF_CAN_MODE_CLASSIC_1M,
    JF_CAN_MODE_FD_5M
} jf_can_mode_t;

/* 单条物理总线只读诊断计数，供故障检测或调试观测使用。 */
typedef struct
{
    uint32_t rx_count;
    uint32_t fifo_full_count;
    uint32_t msg_lost_count;
    uint32_t bus_off_count;
    uint32_t recovery_count;
    uint32_t tx_drop_count;
} jf_can_bus_diag_t;

/* 不透明 CAN 设备句柄，由板级静态池分配，禁止动态内存分配。 */
typedef struct jf_can_dev jf_can_dev_t;

/* 接收帧元数据；data 仅在回调期间有效，回调在 CAN 接收中断上下文执行，禁止阻塞。 */
typedef struct
{
    uint32_t id;
    uint8_t len;
    bool is_ext;
    bool is_fd;
    const uint8_t *data;
} jf_can_frame_t;

typedef void (*jf_can_rx_cb_t)(const jf_can_frame_t *frame, void *ctx);

/* 逻辑设备注册配置；rx_mask 为 0x7FF 表示标准帧精确匹配 rx_id，为 0 表示不注册接收匹配。 */
typedef struct
{
    jf_can_bus_t bus;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;
    bool is_ext;
    bool is_fd;
    jf_can_rx_cb_t rx_cb;
    void *ctx;
} jf_can_dev_cfg_t;

/* 按指定模式初始化并启动单条物理 CAN 总线（含 Bus-Off 自动恢复中断）；可重复调用切换模式。 */
jf_status_t jf_can_bus_init(jf_can_bus_t bus, jf_can_mode_t mode);

/* 注册 CAN 逻辑设备，若对应总线尚未启动则自动以默认模式启动；失败返回 NULL。 */
jf_can_dev_t *jf_can_register(const jf_can_dev_cfg_t *cfg);

/* 使用设备绑定的 tx_id 与帧类型发送数据；timeout_us 为 0 表示非阻塞，中断内必须传 0。 */
jf_status_t jf_can_send(jf_can_dev_t *dev, const uint8_t *data, uint8_t len, uint32_t timeout_us);

/* 不依赖设备句柄直接发送标准经典帧（1~8 字节），用于一对多合帧发送等高频场景。 */
jf_status_t jf_can_send_raw(jf_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len);

/* 查询单条物理总线发送队列剩余槽位，以及只读诊断统计指针。 */
uint32_t jf_can_tx_free_level(jf_can_bus_t bus);
const jf_can_bus_diag_t *jf_can_get_bus_diag(jf_can_bus_t bus);

#endif
