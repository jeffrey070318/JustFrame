/**
 * @file modbus_rtu.c
 * @brief Modbus-RTU 主站帧编解码实现。
 */

#include "modbus_rtu.h"
#include "crc.h"

static void append_modbus_crc(uint8_t *buf, size_t payload_len)
{
    const uint16_t crc = crc16_modbus(buf, payload_len);
    buf[payload_len] = (uint8_t)(crc & 0xFFu);
    buf[payload_len + 1u] = (uint8_t)(crc >> 8);
}

uint16_t modbus_rtu_pack_read(uint8_t slave_addr, uint8_t fc, uint16_t start_reg,
                              uint16_t reg_count, uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || out_cap < 8u || reg_count == 0u || reg_count > 125u ||
        (fc != MODBUS_FC_READ_HOLDING && fc != MODBUS_FC_READ_INPUT))
        return 0u;

    out_buf[0] = slave_addr;
    out_buf[1] = fc;
    out_buf[2] = (uint8_t)(start_reg >> 8);
    out_buf[3] = (uint8_t)(start_reg & 0xFFu);
    out_buf[4] = (uint8_t)(reg_count >> 8);
    out_buf[5] = (uint8_t)(reg_count & 0xFFu);
    append_modbus_crc(out_buf, 6u);
    return 8u;
}

uint16_t modbus_rtu_pack_write_single(uint8_t slave_addr, uint16_t reg_addr, uint16_t value,
                                      uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || out_cap < 8u)
        return 0u;

    out_buf[0] = slave_addr;
    out_buf[1] = MODBUS_FC_WRITE_SINGLE;
    out_buf[2] = (uint8_t)(reg_addr >> 8);
    out_buf[3] = (uint8_t)(reg_addr & 0xFFu);
    out_buf[4] = (uint8_t)(value >> 8);
    out_buf[5] = (uint8_t)(value & 0xFFu);
    append_modbus_crc(out_buf, 6u);
    return 8u;
}

uint16_t modbus_rtu_pack_write_multi(uint8_t slave_addr, uint16_t start_reg,
                                     const uint16_t *values, uint16_t reg_count,
                                     uint8_t *out_buf, size_t out_cap)
{
    if (out_buf == NULL || values == NULL || reg_count == 0u || reg_count > 123u)
        return 0u;

    const uint16_t byte_cnt = (uint16_t)(reg_count * 2u);
    const uint16_t total = (uint16_t)(9u + byte_cnt);
    if (out_cap < total)
        return 0u;

    out_buf[0] = slave_addr;
    out_buf[1] = MODBUS_FC_WRITE_MULTI;
    out_buf[2] = (uint8_t)(start_reg >> 8);
    out_buf[3] = (uint8_t)(start_reg & 0xFFu);
    out_buf[4] = (uint8_t)(reg_count >> 8);
    out_buf[5] = (uint8_t)(reg_count & 0xFFu);
    out_buf[6] = (uint8_t)byte_cnt;

    for (uint16_t i = 0u; i < reg_count; ++i)
    {
        out_buf[7u + i * 2u] = (uint8_t)(values[i] >> 8);
        out_buf[8u + i * 2u] = (uint8_t)(values[i] & 0xFFu);
    }

    append_modbus_crc(out_buf, (size_t)(7u + byte_cnt));
    return total;
}

bool modbus_rtu_parse_read_resp(const uint8_t *frame, size_t len,
                                uint8_t expected_slave, uint8_t expected_fc,
                                uint16_t *out_regs, uint16_t max_regs,
                                uint16_t *reg_count_out, uint8_t *exc_code_out)
{
    if (exc_code_out != NULL)
        *exc_code_out = 0u;
    if (reg_count_out != NULL)
        *reg_count_out = 0u;

    if (frame == NULL || len < 5u || frame[0] != expected_slave)
        return false;

    const uint16_t rx_crc = (uint16_t)frame[len - 2u] | ((uint16_t)frame[len - 1u] << 8);
    if (crc16_modbus(frame, len - 2u) != rx_crc)
        return false;

    if (frame[1] == (uint8_t)(expected_fc | 0x80u))
    {
        if (exc_code_out != NULL)
            *exc_code_out = frame[2];
        return false;
    }

    if (frame[1] != expected_fc)
        return false;

    const uint8_t byte_cnt = frame[2];
    if ((byte_cnt % 2u) != 0u || len != (size_t)(5u + byte_cnt))
        return false;

    const uint16_t n = (uint16_t)(byte_cnt / 2u);
    if (out_regs == NULL || n > max_regs)
        return false;

    for (uint16_t i = 0u; i < n; ++i)
        out_regs[i] = ((uint16_t)frame[3u + i * 2u] << 8) | (uint16_t)frame[4u + i * 2u];

    if (reg_count_out != NULL)
        *reg_count_out = n;
    return true;
}

bsp_status_t modbus_rtu_send_read(bsp_rs485_t *rs485, uint8_t slave_addr, uint8_t fc,
                                  uint16_t start_reg, uint16_t reg_count)
{
    uint8_t buf[8];
    const uint16_t len = modbus_rtu_pack_read(slave_addr, fc, start_reg, reg_count, buf, sizeof(buf));
    if (len == 0u)
        return BSP_ERR_INVALID_ARG;
    return bsp_rs485_send(rs485, buf, len);
}

bsp_status_t modbus_rtu_send_write_single(bsp_rs485_t *rs485, uint8_t slave_addr,
                                          uint16_t reg_addr, uint16_t value)
{
    uint8_t buf[8];
    const uint16_t len = modbus_rtu_pack_write_single(slave_addr, reg_addr, value, buf, sizeof(buf));
    if (len == 0u)
        return BSP_ERR_INVALID_ARG;
    return bsp_rs485_send(rs485, buf, len);
}

bsp_status_t modbus_rtu_send_write_multi(bsp_rs485_t *rs485, uint8_t slave_addr,
                                         uint16_t start_reg, const uint16_t *values,
                                         uint16_t reg_count)
{
    uint8_t buf[256];
    const uint16_t len = modbus_rtu_pack_write_multi(slave_addr, start_reg, values, reg_count, buf, sizeof(buf));
    if (len == 0u)
        return BSP_ERR_INVALID_ARG;
    return bsp_rs485_send(rs485, buf, len);
}
