/**
 * @file dji_crc.h
 * @brief 大疆 RoboMaster 官方裁判系统 CRC8/CRC16 与图传链路 CRC16-CCITT-FALSE 校验工具。
 */

#ifndef DJI_CRC_H
#define DJI_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 裁判系统官方 CRC8（初值 0xFF，多项式 0x31 反射查表）。 */
uint8_t dji_crc8_calc(const uint8_t *data, size_t len);
bool dji_crc8_verify(const uint8_t *frame, size_t total_len);
void dji_crc8_append(uint8_t *frame, size_t total_len);

/* 裁判系统官方 CRC16（初值 0xFFFF，反射查表 0x8408，帧尾小端存储）。 */
uint16_t dji_crc16_calc(const uint8_t *data, size_t len);
bool dji_crc16_verify(const uint8_t *frame, size_t total_len);
void dji_crc16_append(uint8_t *frame, size_t total_len);

/* 标准 CRC-16/CCITT-FALSE（初值 0xFFFF，非反射多项式 0x1021），供 VT13 图传链路使用。 */
uint16_t dji_crc16_ccitt_false(const uint8_t *data, size_t len);


#ifdef __cplusplus
}
#endif

#endif
