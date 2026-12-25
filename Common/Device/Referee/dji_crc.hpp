/**
 * @file dji_crc.hpp
 * @brief 大疆 RoboMaster 官方裁判系统 CRC8/CRC16 与图传链路 CRC16-CCITT-FALSE 校验工具。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf {

/* 裁判系统官方 CRC8（初值 0xFF，多项式 0x31 反射查表）。 */
uint8_t DjiCrc8Calc(const uint8_t *data, std::size_t len) noexcept;
bool DjiCrc8Verify(const uint8_t *frame, std::size_t total_len) noexcept;
void DjiCrc8Append(uint8_t *frame, std::size_t total_len) noexcept;

/* 裁判系统官方 CRC16（初值 0xFFFF，反射查表 0x8408，帧尾小端存储）。 */
uint16_t DjiCrc16Calc(const uint8_t *data, std::size_t len) noexcept;
bool DjiCrc16Verify(const uint8_t *frame, std::size_t total_len) noexcept;
void DjiCrc16Append(uint8_t *frame, std::size_t total_len) noexcept;

/* 标准 CRC-16/CCITT-FALSE（初值 0xFFFF，非反射多项式 0x1021），供图传链路使用。 */
uint16_t DjiCrc16CcittFalse(const uint8_t *data, std::size_t len) noexcept;

} // namespace jf
