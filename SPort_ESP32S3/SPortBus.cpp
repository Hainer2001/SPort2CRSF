// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

#include "SPortBus.h"
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <soc/gpio_sig_map.h>
#include <hal/uart_ll.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace sport {

bool Bus::begin(gpio_num_t pin, uart_port_t port, bool inverted) {
    uint32_t rxSig;
    switch (port) {
    case UART_NUM_1: txSig_ = U1TXD_OUT_IDX; rxSig = U1RXD_IN_IDX; break;
    case UART_NUM_2: txSig_ = U2TXD_OUT_IDX; rxSig = U2RXD_IN_IDX; break;
    default: return false;  // UART0 ist meist die Konsole
    }
    pin_ = pin;
    port_ = port;
    inverted_ = inverted;

    uart_config_t cfg = {};
    cfg.baud_rate = BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity    = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
#if ESP_IDF_VERSION_MAJOR >= 5
    cfg.source_clk = UART_SCLK_DEFAULT;
#else
    cfg.source_clk = UART_SCLK_APB;
#endif
    if (uart_driver_install(port_, 1024, 0, 0, nullptr, 0) != ESP_OK) return false;
    if (uart_param_config(port_, &cfg) != ESP_OK) return false;
    uart_set_line_inverse(port_, inverted_ ? (UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV)
                                           : UART_SIGNAL_INV_DISABLE);
    // Jedes Byte sofort in den Ringpuffer (geringe Latenz)
    uart_set_rx_full_threshold(port_, 1);
    uart_set_rx_timeout(port_, 1);

    gpio_reset_pin(pin_);
    // Ruhepegel: invertiert = LOW, sonst HIGH
    gpio_set_pull_mode(pin_, inverted_ ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);
    rxMode();
    esp_rom_gpio_connect_in_signal(pin_, rxSig, false);
    uart_flush_input(port_);
    return true;
}

void Bus::txMode() {
    gpio_set_level(pin_, inverted_ ? 0 : 1);
    gpio_set_direction(pin_, GPIO_MODE_INPUT_OUTPUT);   // Eingang bleibt aktiv (Echo)
    esp_rom_gpio_connect_out_signal(pin_, txSig_, false, false);
}

void Bus::rxMode() {
    gpio_set_direction(pin_, GPIO_MODE_INPUT);           // Leitung freigeben
}

void Bus::write(const uint8_t* data, size_t len) {
    txMode();
    uart_write_bytes(port_, reinterpret_cast<const char*>(data), len);
    // Busy-Wait statt uart_wait_tx_done(): Leitung wird direkt nach dem
    // letzten Stoppbit freigegeben (Sensoren antworten sehr schnell).
    uart_dev_t* hw = UART_LL_GET_HW(port_);
    const int64_t deadline = esp_timer_get_time() + 10000;
    while (!uart_ll_is_tx_idle(hw) && esp_timer_get_time() < deadline) {}
    rxMode();
}

bool Bus::idleLevelOk() const {
    const int idle = inverted_ ? 0 : 1;
    for (int i = 0; i < 50; ++i) {          // ~5 ms beobachten
        if (gpio_get_level(pin_) == idle) return true;
        esp_rom_delay_us(100);
    }
    return false;
}

bool Bus::readByte(uint8_t& b) {
    if (uart_read_bytes(port_, &b, 1, 1) != 1) return false;
    if (rawLen_ < sizeof(raw_)) raw_[rawLen_++] = b;
    return true;
}

bool Bus::poll(uint8_t physId, Packet& out, uint32_t timeoutUs) {
    if (physId >= NUM_PHYS_IDS) return false;
    uart_flush_input(port_);
    rawLen_ = 0;
    const uint8_t req[2] = {START_BYTE, physIdToWire(physId)};
    write(req, sizeof(req));
    // Echo (0x7E, ID) setzt den Parser ebenfalls korrekt; ohne Echo greift dies:
    parser_.expectReply(physId);

    const int64_t deadline = esp_timer_get_time() + timeoutUs;
    uint8_t b;
    while (esp_timer_get_time() < deadline) {
        if (!readByte(b)) continue;
        if (parser_.feed(b, out)) return out.physId == physId;
    }
    return false;
}

bool Bus::sniff(Packet& out, uint32_t timeoutMs) {
    const int64_t deadline = esp_timer_get_time() + int64_t(timeoutMs) * 1000;
    uint8_t b;
    while (esp_timer_get_time() < deadline) {
        if (rawLen_ >= sizeof(raw_)) rawLen_ = 0;
        if (!readByte(b)) continue;
        const uint32_t crcBefore = parser_.crcErrors();
        if (parser_.feed(b, out)) return true;
        if (parser_.crcErrors() != crcBefore) return false;   // Rohbytes fuer Diagnose behalten
        if (b == START_BYTE) { rawLen_ = 0; raw_[rawLen_++] = b; }
    }
    return false;
}

void Bus::sendFrame(uint8_t physId, uint8_t frameId, uint16_t dataId, uint32_t value) {
    uint8_t buf[2 + 16];
    buf[0] = START_BYTE;
    buf[1] = physIdToWire(physId);
    const size_t n = 2 + buildFrame(frameId, dataId, value, buf + 2);
    write(buf, n);
}

} // namespace sport
