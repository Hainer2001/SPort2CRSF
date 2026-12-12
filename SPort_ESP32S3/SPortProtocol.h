// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// FrSky Smart.Port – Protokoll (Frame-Parser, CRC, Physical-IDs)
// Plattformunabhaengig (kein Arduino), damit auch auf dem PC testbar.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace sport {

constexpr uint32_t BAUD        = 57600;   // 8N1, invertiert
constexpr uint8_t  START_BYTE  = 0x7E;    // Poll-/Frame-Start
constexpr uint8_t  STUFF_BYTE  = 0x7D;    // Byte-Stuffing
constexpr uint8_t  STUFF_XOR   = 0x20;
constexpr uint8_t  DATA_FRAME  = 0x10;    // normaler Telemetrie-Frame
constexpr uint8_t  NUM_PHYS_IDS = 28;     // Physical-IDs 0x00..0x1B
constexpr uint8_t  INVALID_ID  = 0xFF;

// Physical-ID (0..27) -> Byte auf der Leitung (Bits 5..7 = Paritaet)
uint8_t physIdToWire(uint8_t id);
// Byte auf der Leitung -> Physical-ID (0..27) oder INVALID_ID
uint8_t physIdFromWire(uint8_t wire);

// CRC ueber Frame-Bytes (ohne Start/ID, ohne Stuffing)
uint8_t crc(const uint8_t* data, size_t len);

struct Packet {
    uint8_t  physId;   // 0..27
    uint8_t  frameId;  // 0x10 = Daten
    uint16_t dataId;   // Sensor-Wert-ID (AppID)
    uint32_t value;
};

// Byte-weiser Parser: 0x7E <ID> <Frame(8 Bytes, gestufft)>
class Parser {
public:
    // true, wenn ein gueltiges Paket fertig ist (dann in out)
    bool feed(uint8_t b, Packet& out);
    // Antwort fuer eine gerade gepollte ID erwarten (ohne 0x7E/ID-Echo)
    void expectReply(uint8_t physId);
    void reset();
    uint32_t crcErrors() const { return crcErrors_; }
    uint32_t goodFrames() const { return goodFrames_; }

private:
    enum class State : uint8_t { Idle, PhysId, Data };
    State    state_  = State::Idle;
    bool     escape_ = false;
    uint8_t  physId_ = 0;
    uint8_t  buf_[8] = {};
    uint8_t  len_    = 0;
    uint32_t crcErrors_ = 0;
    uint32_t goodFrames_ = 0;
};

// Frame (8 Bytes inkl. CRC) mit Stuffing erzeugen; liefert Laenge (max. 16)
size_t buildFrame(uint8_t frameId, uint16_t dataId, uint32_t value, uint8_t* out);

} // namespace sport
