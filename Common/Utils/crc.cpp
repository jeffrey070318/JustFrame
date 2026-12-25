/**
 * @file crc.cpp
 * @brief 通用位运算校验算法实现，兼顾 Flash 占用与嵌入式实时性。
 */

#include "crc.hpp"

namespace jf {

uint8_t Crc8MaximUpdate(uint8_t crc, const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = (crc & 0x01u) ? static_cast<uint8_t>((crc >> 1) ^ 0x8Cu)
                                : static_cast<uint8_t>(crc >> 1);
        }
    }
    return crc;
}

uint8_t Crc8Maxim(const uint8_t *data, std::size_t len) noexcept {
    return Crc8MaximUpdate(0x00u, data, len);
}

uint8_t Crc8Dji(const uint8_t *data, std::size_t len) noexcept {
    return Crc8MaximUpdate(0xFFu, data, len);
}

uint16_t Crc16ModbusUpdate(uint16_t crc, const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]);
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = (crc & 0x0001u) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001u)
                                  : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

uint16_t Crc16Modbus(const uint8_t *data, std::size_t len) noexcept {
    return Crc16ModbusUpdate(0xFFFFu, data, len);
}

uint16_t Crc16Mcrf4xxUpdate(uint16_t crc, const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]);
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = (crc & 0x0001u) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408u)
                                  : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

uint16_t Crc16Mcrf4xx(const uint8_t *data, std::size_t len) noexcept {
    return Crc16Mcrf4xxUpdate(0xFFFFu, data, len);
}

uint16_t Crc16CcittZero(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return 0u;
    }
    uint16_t crc = 0x0000u;
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

uint32_t Crc32IeeeUpdate(uint32_t state, const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return state;
    }
    uint32_t crc = ~state;
    for (std::size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t b = 0u; b < 8u; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

uint32_t Crc32Ieee(const uint8_t *data, std::size_t len) noexcept {
    return Crc32IeeeUpdate(0u, data, len);
}

uint8_t ChecksumSum8(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return 0u;
    }
    uint8_t sum = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        sum = static_cast<uint8_t>(sum + data[i]);
    }
    return sum;
}

uint8_t ChecksumXor8(const uint8_t *data, std::size_t len) noexcept {
    if (data == nullptr) {
        return 0u;
    }
    uint8_t acc = 0u;
    for (std::size_t i = 0u; i < len; ++i) {
        acc ^= data[i];
    }
    return acc;
}

} // namespace jf
