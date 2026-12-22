/**
 * @file bsp_can.h
 * @brief 平台无关 CAN / FDCAN 总线与设备路由接口，隔离 bxCAN 与 FDCAN 句柄差异。
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 逻辑 CAN 总线编号；不存在于当前板卡的总线将在初始化或注册时返回错误。 */
typedef enum
{
    BSP_CAN_BUS_1 = 0,
    BSP_CAN_BUS_2 = 1,
    BSP_CAN_BUS_3 = 2,
    BSP_CAN_BUS_MAX
} bsp_can_bus_t;

/* 总线运行模式；KEEP 保留 CubeMX 默认配置，FD_5M 仅在 FDCAN 平台受支持。 */
typedef enum
{
    BSP_CAN_MODE_KEEP = 0,
    BSP_CAN_MODE_CLASSIC_1M,
    BSP_CAN_MODE_FD_5M
} bsp_can_mode_t;

/* 单条物理总线只读诊断计数，供故障检测或调试观测使用。 */
typedef struct
{
    uint32_t rx_count;
    uint32_t fifo_full_count;
    uint32_t msg_lost_count;
    uint32_t bus_off_count;
    uint32_t recovery_count;
    uint32_t tx_drop_count;
} bsp_can_bus_diag_t;

/* 不透明 CAN 设备句柄，由板级静态池分配，禁止动态内存分配。 */
typedef struct bsp_can_dev bsp_can_dev_t;

/* 接收帧元数据；data 仅在回调期间有效，回调在 CAN 接收中断上下文执行，禁止阻塞。 */
typedef struct
{
    uint32_t id;
    uint8_t len;
    bool is_ext;
    bool is_fd;
    const uint8_t *data;
} bsp_can_frame_t;

typedef void (*bsp_can_rx_cb_t)(const bsp_can_frame_t *frame, void *ctx);

/* 逻辑设备注册配置；rx_mask 为 0x7FF 表示标准帧精确匹配 rx_id，为 0 表示只发不收。 */
typedef struct
{
    bsp_can_bus_t bus;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t rx_mask;
    bool is_ext;
    bool is_fd;
    bsp_can_rx_cb_t rx_cb;
    void *ctx;
} bsp_can_dev_cfg_t;

/* 按指定模式初始化并启动单条物理 CAN 总线（含 Bus-Off 自动恢复中断）；可重复调用切换模式。 */
bsp_status_t bsp_can_bus_init(bsp_can_bus_t bus, bsp_can_mode_t mode);

/* 注册 CAN 逻辑设备，若对应总线尚未启动则自动以默认模式启动；失败返回 NULL。 */
bsp_can_dev_t *bsp_can_register(const bsp_can_dev_cfg_t *cfg);

/* 使用设备绑定的 tx_id 与帧类型发送数据；timeout_us 为 0 表示非阻塞，中断内必须传 0。 */
bsp_status_t bsp_can_send(bsp_can_dev_t *dev, const uint8_t *data, uint8_t len,
                          uint32_t timeout_us);

/* 不依赖设备句柄直接发送标准经典帧（1~8 字节），用于一对多合帧发送等高频场景。 */
bsp_status_t bsp_can_send_raw(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len);

/* 不依赖设备句柄直接发送 29 位扩展经典帧（1~8 字节），用于灵足/小米等扩展 ID 动态编码电机。 */
bsp_status_t bsp_can_send_ext_raw(bsp_can_bus_t bus, uint32_t ext_id, const uint8_t *data, uint8_t len);

/* 查询单条物理总线发送队列剩余槽位，以及只读诊断统计指针。 */
uint32_t bsp_can_tx_free_level(bsp_can_bus_t bus);
const bsp_can_bus_diag_t *bsp_can_get_bus_diag(bsp_can_bus_t bus);


#ifdef __cplusplus
}
#endif

#endif
