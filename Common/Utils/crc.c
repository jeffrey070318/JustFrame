/**
 * @file crc.c
 * @brief 通用位运算与小表校验算法实现，兼顾 Flash 占用与嵌入式实时性。
 */

#include "crc.h"

uint8_t crc8_maxim_update(uint8_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL)
        return crc;

    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= data[i];
        for (uint8_t b = 0u; b < 8u; ++b)
            crc = (crc & 0x01u) ? (uint8_t)((crc >> 1) ^ 0x8Cu) : (uint8_t)(crc >> 1);
    }
    return crc;
}

uint8_t crc8_maxim(const uint8_t *data, size_t len)
{
    return crc8_maxim_update(0x00u, data, len);
}

uint8_t crc8_dji(const uint8_t *data, size_t len)
{
    return crc8_maxim_update(0xFFu, data, len);
}

uint16_t crc16_modbus_update(uint16_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL)
        return crc;

    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint16_t)data[i];
        for (uint8_t b = 0u; b < 8u; ++b)
            crc = (crc & 0x0001u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

uint16_t crc16_modbus(const uint8_t *data, size_t len)
{
    return crc16_modbus_update(0xFFFFu, data, len);
}

uint16_t crc16_mcrf4xx_update(uint16_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL)
        return crc;

    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint16_t)data[i];
        for (uint8_t b = 0u; b < 8u; ++b)
            crc = (crc & 0x0001u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len)
{
    return crc16_mcrf4xx_update(0xFFFFu, data, len);
}

uint16_t crc16_ccitt_zero(const uint8_t *data, size_t len)
{
    if (data == NULL)
        return 0u;

    uint16_t crc = 0x0000u;
    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t b = 0u; b < 8u; ++b)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint32_t crc32_ieee_update(uint32_t state, const uint8_t *data, size_t len)
{
    if (data == NULL)
        return state;

    uint32_t crc = ~state;
    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0u; b < 8u; ++b)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return ~crc;
}

uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
    return crc32_ieee_update(0u, data, len);
}

uint8_t checksum_sum8(const uint8_t *data, size_t len)
{
    if (data == NULL)
        return 0u;
    uint8_t sum = 0u;
    for (size_t i = 0u; i < len; ++i)
        sum = (uint8_t)(sum + data[i]);
    return sum;
}

uint8_t checksum_xor8(const uint8_t *data, size_t len)
{
    if (data == NULL)
        return 0u;
    uint8_t acc = 0u;
    for (size_t i = 0u; i < len; ++i)
        acc ^= data[i];
    return acc;
}
