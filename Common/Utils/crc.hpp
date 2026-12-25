/**
 * @file crc.hpp
 * @brief 通用无硬件依赖校验库：CRC8（Maxim/DJI）、CRC16（Modbus/CCITT-MCRF4XX）、CRC32（IEEE）及和/异或校验。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf {

/* CRC-8/MAXIM（多项式 0x31 反射 0x8C，初值 0x00），支持流式更新。 */
uint8_t Crc8MaximUpdate(uint8_t init, const uint8_t *data, std::size_t len) noexcept;
uint8_t Crc8Maxim(const uint8_t *data, std::size_t len) noexcept;

/* CRC-8/DJI（多项式 0x31 反射 0x8C，初值 0xFF，常用于 RM 通信帧头与 CAN 分包）。 */
uint8_t Crc8Dji(const uint8_t *data, std::size_t len) noexcept;

/* CRC-16/MODBUS（多项式 0x8005 反射 0xA001，初值 0xFFFF）。 */
uint16_t Crc16ModbusUpdate(uint16_t init, const uint8_t *data, std::size_t len) noexcept;
uint16_t Crc16Modbus(const uint8_t *data, std::size_t len) noexcept;

/* CRC-16/MCRF4XX（多项式 0x1021 反射 0x8408，初值 0xFFFF，用于视觉与 RM 帧尾校验）。 */
uint16_t Crc16Mcrf4xxUpdate(uint16_t init, const uint8_t *data, std::size_t len) noexcept;
uint16_t Crc16Mcrf4xx(const uint8_t *data, std::size_t len) noexcept;

/* CRC-16/CCITT-FALSE（多项式 0x1021 非反射，初值 0x0000，宇树 GO8010 等 RS485 协议）。 */
uint16_t Crc16CcittZero(const uint8_t *data, std::size_t len) noexcept;

/* CRC-32/IEEE 802.3（多项式 0x04C11DB7 反射 0xEDB88320，常用于 ParamStore 掉电校验）。 */
uint32_t Crc32IeeeUpdate(uint32_t state, const uint8_t *data, std::size_t len) noexcept;
uint32_t Crc32Ieee(const uint8_t *data, std::size_t len) noexcept;

/* 字节累加和低 8 位与逐字节异或校验。 */
uint8_t ChecksumSum8(const uint8_t *data, std::size_t len) noexcept;
uint8_t ChecksumXor8(const uint8_t *data, std::size_t len) noexcept;

} // namespace jf
