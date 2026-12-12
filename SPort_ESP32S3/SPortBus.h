// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// FrSky Smart.Port – Halbduplex-One-Wire-Treiber fuer ESP32-S3
// Ein GPIO fuer RX und TX, Richtungsumschaltung ueber die GPIO-Matrix,
// Signalinvertierung in der UART-Hardware (kein externer Inverter noetig).
#pragma once
#include <driver/uart.h>
#include <driver/gpio.h>
#include "SPortProtocol.h"

namespace sport {

class Bus {
public:
    // port: UART_NUM_1 oder UART_NUM_2; inverted = true fuer Standard-S.Port
    bool begin(gpio_num_t pin, uart_port_t port = UART_NUM_1, bool inverted = true);

    // Master-Betrieb: Sensor mit physId (0..27) pollen und auf Antwort warten.
    // true = gueltiges Paket von genau diesem Sensor empfangen.
    bool poll(uint8_t physId, Packet& out, uint32_t timeoutUs = 6000);

    // Sniffer-Betrieb (nur lesen, z.B. parallel zu einem Empfaenger):
    // liefert das naechste gueltige Paket, das auf dem Bus vorbeikommt.
    bool sniff(Packet& out, uint32_t timeoutMs);

    // Rohes Senden eines Frames (z.B. Konfig-Frame an Sensor 0x31 nach Poll)
    void sendFrame(uint8_t physId, uint8_t frameId, uint16_t dataId, uint32_t value);

    const Parser& parser() const { return parser_; }

    // Ruhepegel pruefen (invertiert: LOW). false = z.B. externer Pull-up am Pin
    bool idleLevelOk() const;

    // Diagnose: Rohbytes des letzten Polls (inkl. Echo) bzw. seit dem letzten
    // Paket im Sniffer-Betrieb
    const uint8_t* rawBytes() const { return raw_; }
    size_t rawLen() const { return rawLen_; }

private:
    void txMode();
    void rxMode();
    void write(const uint8_t* data, size_t len);
    bool readByte(uint8_t& b);

    gpio_num_t  pin_  = GPIO_NUM_NC;
    uart_port_t port_ = UART_NUM_1;
    bool        inverted_ = true;
    uint32_t    txSig_ = 0;
    Parser      parser_;
    uint8_t     raw_[64] = {};
    size_t      rawLen_ = 0;
};

} // namespace sport
