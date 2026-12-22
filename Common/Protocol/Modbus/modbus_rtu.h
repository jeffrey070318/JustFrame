/**
 * @file modbus_rtu.h
 * @brief Modbus-RTU 主站帧编解码库（支持 FC03/04 读寄存器、FC06/10 写寄存器及 CRC16/异常码解析）。
 */

#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_rs485.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MODBUS_FC_READ_HOLDING  0x03u
#define MODBUS_FC_READ_INPUT    0x04u
#define MODBUS_FC_WRITE_SINGLE  0x06u
#define MODBUS_FC_WRITE_MULTI   0x10u

/* 打包读寄存器请求帧（固定 8 字节），返回字节数，失败返回 0。 */
uint16_t modbus_rtu_pack_read(uint8_t slave_addr, uint8_t fc, uint16_t start_reg,
                              uint16_t reg_count, uint8_t *out_buf, size_t out_cap);

/* 打包写单个寄存器请求帧（FC06，固定 8 字节）。 */
uint16_t modbus_rtu_pack_write_single(uint8_t slave_addr, uint16_t reg_addr, uint16_t value,
                                      uint8_t *out_buf, size_t out_cap);

/* 打包写多个寄存器请求帧（FC10）。 */
uint16_t modbus_rtu_pack_write_multi(uint8_t slave_addr, uint16_t start_reg,
                                     const uint16_t *values, uint16_t reg_count,
                                     uint8_t *out_buf, size_t out_cap);

/* 解析 FC03/04 读响应帧；异常帧时置 *exc_code_out 非零并返回 false。 */
bool modbus_rtu_parse_read_resp(const uint8_t *frame, size_t len,
                                uint8_t expected_slave, uint8_t expected_fc,
                                uint16_t *out_regs, uint16_t max_regs,
                                uint16_t *reg_count_out, uint8_t *exc_code_out);

/* 直接经已初始化的 bsp_rs485 半双工总线发送 Modbus-RTU 请求帧。 */
bsp_status_t modbus_rtu_send_read(bsp_rs485_t *rs485, uint8_t slave_addr, uint8_t fc,
                                  uint16_t start_reg, uint16_t reg_count);
bsp_status_t modbus_rtu_send_write_single(bsp_rs485_t *rs485, uint8_t slave_addr,
                                          uint16_t reg_addr, uint16_t value);
bsp_status_t modbus_rtu_send_write_multi(bsp_rs485_t *rs485, uint8_t slave_addr,
                                         uint16_t start_reg, const uint16_t *values,
                                         uint16_t reg_count);


#ifdef __cplusplus
}
#endif

#endif
