/**
 * @file modbus_rtu.cpp
 * @brief Modbus-RTU 主站帧编解码与 RS485 发送实现。
 */

#include "modbus_rtu.hpp"
#include "crc.hpp"

namespace jf {

namespace {

inline void AppendModbusCrc(uint8_t *buf, std::size_t payload_len) noexcept {
    const uint16_t crc = Crc16Modbus(buf, payload_len);
    buf[payload_len] = static_cast<uint8_t>(crc & 0xFFu);
    buf[payload_len + 1u] = static_cast<uint8_t>(crc >> 8);
}

} // namespace

uint16_t ModbusRtu::PackRead(uint8_t slave_addr, ModbusFunctionCode fc, uint16_t start_reg,
                             uint16_t reg_count, uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || out_cap < 8u || reg_count == 0u || reg_count > kModbusMaxReadRegs ||
        (fc != ModbusFunctionCode::ReadHolding && fc != ModbusFunctionCode::ReadInput)) {
        return 0u;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = static_cast<uint8_t>(fc);
    out_buf[2] = static_cast<uint8_t>(start_reg >> 8);
    out_buf[3] = static_cast<uint8_t>(start_reg & 0xFFu);
    out_buf[4] = static_cast<uint8_t>(reg_count >> 8);
    out_buf[5] = static_cast<uint8_t>(reg_count & 0xFFu);
    AppendModbusCrc(out_buf, 6u);
    return 8u;
}

uint16_t ModbusRtu::PackWriteSingle(uint8_t slave_addr, uint16_t reg_addr, uint16_t value,
                                    uint8_t *out_buf, std::size_t out_cap) noexcept {
    if (out_buf == nullptr || out_cap < 8u) {
        return 0u;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = static_cast<uint8_t>(ModbusFunctionCode::WriteSingle);
    out_buf[2] = static_cast<uint8_t>(reg_addr >> 8);
    out_buf[3] = static_cast<uint8_t>(reg_addr & 0xFFu);
    out_buf[4] = static_cast<uint8_t>(value >> 8);
    out_buf[5] = static_cast<uint8_t>(value & 0xFFu);
    AppendModbusCrc(out_buf, 6u);
    return 8u;
}

uint16_t ModbusRtu::PackWriteMulti(uint8_t slave_addr, uint16_t start_reg, const uint16_t *values,
                                   uint16_t reg_count, uint8_t *out_buf,
                                   std::size_t out_cap) noexcept {
    if (out_buf == nullptr || values == nullptr || reg_count == 0u ||
        reg_count > kModbusMaxWriteRegs) {
        return 0u;
    }

    const uint16_t byte_cnt = static_cast<uint16_t>(reg_count * 2u);
    const uint16_t total = static_cast<uint16_t>(9u + byte_cnt);
    if (out_cap < total) {
        return 0u;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = static_cast<uint8_t>(ModbusFunctionCode::WriteMulti);
    out_buf[2] = static_cast<uint8_t>(start_reg >> 8);
    out_buf[3] = static_cast<uint8_t>(start_reg & 0xFFu);
    out_buf[4] = static_cast<uint8_t>(reg_count >> 8);
    out_buf[5] = static_cast<uint8_t>(reg_count & 0xFFu);
    out_buf[6] = static_cast<uint8_t>(byte_cnt);

    for (uint16_t i = 0u; i < reg_count; ++i) {
        out_buf[7u + i * 2u] = static_cast<uint8_t>(values[i] >> 8);
        out_buf[8u + i * 2u] = static_cast<uint8_t>(values[i] & 0xFFu);
    }

    AppendModbusCrc(out_buf, static_cast<std::size_t>(7u + byte_cnt));
    return total;
}

bool ModbusRtu::ParseReadResp(const uint8_t *frame, std::size_t len, uint8_t expected_slave,
                              ModbusFunctionCode expected_fc, uint16_t *out_regs, uint16_t max_regs,
                              uint16_t *reg_count_out, uint8_t *exc_code_out) noexcept {
    if (exc_code_out != nullptr) {
        *exc_code_out = 0u;
    }
    if (reg_count_out != nullptr) {
        *reg_count_out = 0u;
    }

    if (frame == nullptr || len < 5u || frame[0] != expected_slave) {
        return false;
    }

    const uint16_t rx_crc = static_cast<uint16_t>(frame[len - 2u]) |
                            static_cast<uint16_t>(static_cast<uint16_t>(frame[len - 1u]) << 8);
    if (Crc16Modbus(frame, len - 2u) != rx_crc) {
        return false;
    }

    const uint8_t fc_u8 = static_cast<uint8_t>(expected_fc);
    if (frame[1] == static_cast<uint8_t>(fc_u8 | 0x80u)) {
        if (exc_code_out != nullptr) {
            *exc_code_out = frame[2];
        }
        return false;
    }

    if (frame[1] != fc_u8) {
        return false;
    }

    const uint8_t byte_cnt = frame[2];
    if ((byte_cnt % 2u) != 0u || len != static_cast<std::size_t>(5u + byte_cnt)) {
        return false;
    }

    const uint16_t n = static_cast<uint16_t>(byte_cnt / 2u);
    if (out_regs == nullptr || n > max_regs) {
        return false;
    }

    for (uint16_t i = 0u; i < n; ++i) {
        out_regs[i] = static_cast<uint16_t>(static_cast<uint16_t>(frame[3u + i * 2u]) << 8) |
                      static_cast<uint16_t>(frame[4u + i * 2u]);
    }

    if (reg_count_out != nullptr) {
        *reg_count_out = n;
    }
    return true;
}

bsp_status_t ModbusRtu::SendRead(bsp_rs485_t *rs485, uint8_t slave_addr, ModbusFunctionCode fc,
                                 uint16_t start_reg, uint16_t reg_count) noexcept {
    uint8_t buf[8];
    const uint16_t len = PackRead(slave_addr, fc, start_reg, reg_count, buf, sizeof(buf));
    if (len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_rs485_send(rs485, buf, len);
}

bsp_status_t ModbusRtu::SendWriteSingle(bsp_rs485_t *rs485, uint8_t slave_addr, uint16_t reg_addr,
                                        uint16_t value) noexcept {
    uint8_t buf[8];
    const uint16_t len = PackWriteSingle(slave_addr, reg_addr, value, buf, sizeof(buf));
    if (len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_rs485_send(rs485, buf, len);
}

bsp_status_t ModbusRtu::SendWriteMulti(bsp_rs485_t *rs485, uint8_t slave_addr, uint16_t start_reg,
                                       const uint16_t *values, uint16_t reg_count) noexcept {
    uint8_t buf[kModbusMaxFrameLen];
    const uint16_t len =
        PackWriteMulti(slave_addr, start_reg, values, reg_count, buf, sizeof(buf));
    if (len == 0u) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_rs485_send(rs485, buf, len);
}

} // namespace jf
