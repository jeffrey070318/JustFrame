/**
 * @file crc.h
 * @brief 通用无硬件依赖校验库：CRC8（Maxim/DJI）、CRC16（Modbus/CCITT-MCRF4XX）、CRC32（IEEE）及和/异或校验。
 */

#ifndef JF_CRC_H
#define JF_CRC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC-8/MAXIM（多项式 0x31 反射 0x8C，初值 0x00），支持流式更新。 */
uint8_t crc8_maxim_update(uint8_t init, const uint8_t *data, size_t len);
uint8_t crc8_maxim(const uint8_t *data, size_t len);

/* CRC-8/DJI（多项式 0x31 反射 0x8C，初值 0xFF，常用于 RM 通信帧头与 CAN 分包）。 */
uint8_t crc8_dji(const uint8_t *data, size_t len);

/* CRC-16/MODBUS（多项式 0x8005 反射 0xA001，初值 0xFFFF）。 */
uint16_t crc16_modbus_update(uint16_t init, const uint8_t *data, size_t len);
uint16_t crc16_modbus(const uint8_t *data, size_t len);

/* CRC-16/MCRF4XX（多项式 0x1021 反射 0x8408，初值 0xFFFF，用于视觉与 RM 帧尾校验）。 */
uint16_t crc16_mcrf4xx_update(uint16_t init, const uint8_t *data, size_t len);
uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len);

/* CRC-16/CCITT-FALSE（多项式 0x1021 非反射，初值 0x0000，宇树 GO8010 等 RS485 协议）。 */
uint16_t crc16_ccitt_zero(const uint8_t *data, size_t len);

/* CRC-32/IEEE 802.3（多项式 0x04C11DB7 反射 0xEDB88320，常用于 ParamStore 掉电校验）。 */
uint32_t crc32_ieee_update(uint32_t state, const uint8_t *data, size_t len);
uint32_t crc32_ieee(const uint8_t *data, size_t len);

/* 字节累加和低 8 位与逐字节异或校验。 */
uint8_t checksum_sum8(const uint8_t *data, size_t len);
uint8_t checksum_xor8(const uint8_t *data, size_t len);


#ifdef __cplusplus
}
#endif

#endif
