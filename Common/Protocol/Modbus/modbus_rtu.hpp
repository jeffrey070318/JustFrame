/**
 * @file modbus_rtu.hpp
 * @brief Modbus-RTU 主站帧编解码与 RS485 发送接口（FC03/04 读寄存器、FC06/10 写寄存器）。
 *
 * 地址、计数与寄存器数据均采用大端字节序；帧尾 CRC16/MODBUS 采用小端字节序（低字节在前）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_rs485.h"
#include "bsp_status.h"

namespace jf {

enum class ModbusFunctionCode : uint8_t {
    ReadHolding = 0x03u,
    ReadInput = 0x04u,
    WriteSingle = 0x06u,
    WriteMulti = 0x10u,
};

inline constexpr uint16_t kModbusMaxReadRegs = 125u;
inline constexpr uint16_t kModbusMaxWriteRegs = 123u;
inline constexpr std::size_t kModbusMaxFrameLen = 256u;

class ModbusRtu {
public:
    /* 打包 FC03/04 读寄存器请求帧（固定 8B，reg_count 有效范围 [1, 125]），失败返回 0。 */
    static uint16_t PackRead(uint8_t slave_addr, ModbusFunctionCode fc, uint16_t start_reg,
                             uint16_t reg_count, uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 打包 FC06 写单寄存器请求帧（固定 8B），失败返回 0。 */
    static uint16_t PackWriteSingle(uint8_t slave_addr, uint16_t reg_addr, uint16_t value,
                                    uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 打包 FC10 写多寄存器请求帧（reg_count 有效范围 [1, 123]），返回总字节数，失败返回 0。 */
    static uint16_t PackWriteMulti(uint8_t slave_addr, uint16_t start_reg,
                                   const uint16_t *values, uint16_t reg_count,
                                   uint8_t *out_buf, std::size_t out_cap) noexcept;

    /* 解析 FC03/04 读响应帧并校验 CRC16/MODBUS；收到异常帧时置 *exc_code_out 非零并返回 false。 */
    static bool ParseReadResp(const uint8_t *frame, std::size_t len, uint8_t expected_slave,
                              ModbusFunctionCode expected_fc, uint16_t *out_regs, uint16_t max_regs,
                              uint16_t *reg_count_out = nullptr,
                              uint8_t *exc_code_out = nullptr) noexcept;

    /* 经已初始化的 bsp_rs485 半双工总线阻塞发送 Modbus-RTU 请求帧。 */
    static bsp_status_t SendRead(bsp_rs485_t *rs485, uint8_t slave_addr, ModbusFunctionCode fc,
                                 uint16_t start_reg, uint16_t reg_count) noexcept;
    static bsp_status_t SendWriteSingle(bsp_rs485_t *rs485, uint8_t slave_addr,
                                        uint16_t reg_addr, uint16_t value) noexcept;
    static bsp_status_t SendWriteMulti(bsp_rs485_t *rs485, uint8_t slave_addr, uint16_t start_reg,
                                       const uint16_t *values, uint16_t reg_count) noexcept;
};

} // namespace jf
