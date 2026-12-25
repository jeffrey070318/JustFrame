/**
 * @file tjc_hmi.hpp
 * @brief 淘晶驰（TJC）串口屏指令帧发送与 0x65 触摸事件流式解包驱动（0xFF 0xFF 0xFF 结尾）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include "bsp_status.h"
#include "bsp_uart.h"

namespace jf {

/* event: 1=按下，0=抬起。 */
struct TjcTouchEvent {
    uint8_t page_id{0u};
    uint8_t comp_id{0u};
    uint8_t event{0u};
};

using TjcTouchCb = void (*)(const TjcTouchEvent &evt, void *ctx);

class TjcHmi {
public:
    TjcHmi() noexcept = default;

    void Init(bsp_uart_dev_t *uart, TjcTouchCb touch_cb = nullptr, void *ctx = nullptr) noexcept;

    /* 打包带 0xFF 0xFF 0xFF 结束符的 ASCII 指令帧，返回总字节数。 */
    static uint16_t PackCmd(const char *cmd, uint8_t *out_buf, std::size_t out_cap) noexcept;

    bsp_status_t SendCmd(const char *cmd) noexcept;
    bsp_status_t SetText(const char *obj_name, const char *text) noexcept;
    bsp_status_t SetVal(const char *obj_name, int32_t val) noexcept;
    bsp_status_t AddWave(uint8_t comp_id, uint8_t ch, uint8_t val) noexcept;

    /* 流式喂入串口字节，解析 7 字节 0x65 page comp event FF FF FF 触摸事件，返回解析事件数。 */
    uint16_t FeedBytes(const uint8_t *data, std::size_t len) noexcept;

    uint32_t TouchCount() const noexcept { return touch_count_; }

private:
    bsp_uart_dev_t *uart_{nullptr};
    TjcTouchCb touch_cb_{nullptr};
    void *ctx_{nullptr};
    uint8_t rx_buf_[16]{};
    uint8_t rx_len_{0u};
    uint32_t touch_count_{0u};
};

} // namespace jf
