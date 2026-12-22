/**
 * @file devices.hpp
 * @brief C++17 外设设备统一封装：遥控器（DBUS/VT13/SBUS）、裁判系统与 UI、超电、相机同步及指示器。
 */

#pragma once

#include <cstdint>
#include "buzzer.h"
#include "camera_sync.h"
#include "dbus.h"
#include "keyboard_handler.h"
#include "led.h"
#include "power_meter.h"
#include "referee.h"
#include "referee_ui.h"
#include "sbus.h"
#include "supercap.h"
#include "vt13.h"
#include "ws2812.h"

namespace jf {

class Dbus {
public:
    bsp_status_t Init(const dbus_cfg_t &cfg) noexcept { return dbus_init(&dev_, &cfg); }
    dbus_state_t State() const noexcept {
        dbus_state_t st{};
        dbus_get_state(&dev_, &st);
        return st;
    }
    bool IsOnline() const noexcept { return State().online; }
    dbus_t &Raw() noexcept { return dev_; }

private:
    dbus_t dev_{};
};

class Vt13 {
public:
    bsp_status_t Init(const vt13_cfg_t &cfg) noexcept { return vt13_init(&dev_, &cfg); }
    uint16_t FeedBytes(const uint8_t *data, size_t len, uint32_t now_ms) noexcept {
        return vt13_feed_bytes(&dev_, data, len, now_ms);
    }
    vt13_state_t State() const noexcept {
        vt13_state_t st{};
        vt13_get_state(&dev_, &st);
        return st;
    }
    bool IsOnline() const noexcept { return State().online; }
    vt13_t &Raw() noexcept { return dev_; }

private:
    vt13_t dev_{};
};

class Sbus {
public:
    bsp_status_t Init(const sbus_cfg_t &cfg) noexcept { return sbus_init(&dev_, &cfg); }
    sbus_state_t State() const noexcept {
        sbus_state_t st{};
        sbus_get_state(&dev_, &st);
        return st;
    }
    bool IsOnline() const noexcept { return State().online; }
    sbus_t &Raw() noexcept { return dev_; }

private:
    sbus_t dev_{};
};

class Keyboard {
public:
    void Init(uint32_t long_press_ms = 500u) noexcept { kb_handler_init(&kb_, long_press_ms); }
    void Update(uint16_t key_bits, uint32_t dt_ms) noexcept {
        kb_handler_update(&kb_, key_bits, dt_ms);
    }
    bool IsPressed(uint16_t mask) const noexcept { return kb_is_pressed(&kb_, mask); }
    bool IsRising(uint16_t mask) const noexcept { return kb_is_rising(&kb_, mask); }
    bool IsLongPressed(uint16_t mask) const noexcept { return kb_is_long_pressed(&kb_, mask); }
    bool IsToggled(uint16_t mask) const noexcept { return kb_is_toggled(&kb_, mask); }
    bool ComboRising(uint16_t mod, uint16_t key) const noexcept {
        return kb_combo_rising(&kb_, mod, key);
    }

private:
    kb_handler_t kb_{};
};

class Referee {
public:
    bsp_status_t Init(const referee_cfg_t &cfg) noexcept { return referee_init(&dev_, &cfg); }
    uint16_t FeedBytes(const uint8_t *data, size_t len, uint32_t now_ms) noexcept {
        return referee_feed_bytes(&dev_, data, len, now_ms);
    }
    referee_state_t State() const noexcept {
        referee_state_t st{};
        referee_get_state(&dev_, &st);
        return st;
    }
    bool IsOnline() const noexcept { return State().online; }
    referee_t &Raw() noexcept { return dev_; }

private:
    referee_t dev_{};
};

class RefereeUi {
public:
    bool Init(uint16_t robot_id, referee_ui_tx_fn_t tx_fn, void *ctx = nullptr) noexcept {
        return referee_ui_init(&ui_, robot_id, tx_fn, ctx);
    }
    bool InitWithReferee(Referee &ref, bsp_uart_tx_mode_t mode = BSP_UART_TX_DMA) noexcept {
        return referee_ui_init_with_referee(&ui_, &ref.Raw(), mode);
    }
    bool Poll(uint32_t now_ms) noexcept { return referee_ui_poll(&ui_, now_ms); }
    void RequestRedrawAll() noexcept { referee_ui_force_redraw_all(&ui_); }
    referee_ui_t &Raw() noexcept { return ui_; }

private:
    referee_ui_t ui_{};
};

class Supercap {
public:
    bsp_status_t Init(const supercap_cfg_t &cfg) noexcept { return supercap_init(&dev_, &cfg); }
    supercap_state_t State() const noexcept {
        supercap_state_t st{};
        supercap_get_state(&dev_, &st);
        return st;
    }
    bsp_status_t SendCtrl(const supercap_tx_frame_t &ctrl) noexcept {
        return supercap_send_ctrl(&dev_, &ctrl);
    }
    bool IsOnline() const noexcept { return State().online; }
    supercap_t &Raw() noexcept { return dev_; }

private:
    supercap_t dev_{};
};

class CameraSync {
public:
    bool Init(const camera_sync_cfg_t &cfg) noexcept { return camera_sync_init(&cs_, &cfg); }
    bool HandleCmd(camera_sync_cmd_type_t cmd, uint8_t cmd_seq, uint32_t period_us,
                   uint64_t now_us, camera_sync_event_t *ack_out = nullptr) noexcept {
        return camera_sync_handle_cmd(&cs_, cmd, cmd_seq, period_us, now_us, ack_out);
    }
    bool Step(uint64_t now_us, camera_sync_event_t *evt_out = nullptr) noexcept {
        return camera_sync_step(&cs_, now_us, evt_out);
    }
    const camera_sync_t &Raw() const noexcept { return cs_; }

private:
    camera_sync_t cs_{};
};

class Buzzer {
public:
    bsp_status_t Init(const buzzer_cfg_t &cfg) noexcept { return buzzer_init(&dev_, &cfg); }
    void Poll() noexcept { buzzer_poll(&dev_); }
    buzzer_alarm_t *RegisterAlarm(const buzzer_alarm_cfg_t &cfg) noexcept {
        return buzzer_register_alarm(&dev_, &cfg);
    }
    buzzer_t &Raw() noexcept { return dev_; }

private:
    buzzer_t dev_{};
};

class Led {
public:
    bsp_status_t Init(const led_cfg_t &cfg) noexcept { return led_init(&dev_, &cfg); }
    void Off() noexcept { led_set_off(&dev_); }
    void On() noexcept { led_set_on(&dev_); }
    bool Blink(uint8_t count, uint32_t now_ms) noexcept { return led_set_blink(&dev_, count, now_ms); }
    void Update(uint32_t now_ms) noexcept { led_update(&dev_, now_ms); }

private:
    led_t dev_{};
};

} // namespace jf
