// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// S.Port-Werte -> CRSF-Telemetrie-Frames (fuer ELRS-Empfaenger / EdgeTX)
// Plattformunabhaengig (kein Arduino), damit auch auf dem PC testbar.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "SPortProtocol.h"

namespace crsf {

constexpr uint32_t BAUD          = 420000;  // ELRS-Standard (Empfaenger-UART)
constexpr uint8_t  SYNC_BYTE     = 0xC8;    // Flight-Controller -> Empfaenger
constexpr size_t   MAX_FRAME_LEN = 64;

constexpr uint8_t TYPE_GPS      = 0x02;
constexpr uint8_t TYPE_VARIO    = 0x07;
constexpr uint8_t TYPE_BATTERY  = 0x08;
constexpr uint8_t TYPE_BARO_ALT = 0x09;
constexpr uint8_t TYPE_AIRSPEED = 0x0A;
constexpr uint8_t TYPE_RPM      = 0x0C;
constexpr uint8_t TYPE_TEMP     = 0x0D;
constexpr uint8_t TYPE_CELLS    = 0x0E;
constexpr uint8_t TYPE_LINK_STATISTICS = 0x14;
constexpr uint8_t TYPE_RC_CHANNELS     = 0x16;

uint8_t crc8(const uint8_t* data, size_t len);   // Polynom 0xD5

// Frame bauen: C8 <len> <type> <payload> <crc>; liefert Gesamtlaenge
size_t buildFrame(uint8_t type, const uint8_t* payload, size_t len, uint8_t* out);

// Sammelt S.Port-Werte und erzeugt daraus reihum CRSF-Frames
class Telemetry {
public:
    static constexpr uint8_t  MAX_PACKS = 2;      // max. 2 FLVSS/MLVSS
    static constexpr uint8_t  MAX_CELLS = 12;
    static constexpr uint32_t STALE_MS  = 2000;   // aeltere Werte nicht senden

    void update(const sport::Packet& p, uint32_t nowMs);
    // Naechsten Frame mit aktuellen Daten erzeugen; 0 = nichts zu senden
    size_t nextFrame(uint8_t* out, uint32_t nowMs);

private:
    struct Item { int32_t v = 0; uint32_t t = 0; bool set = false; };
    bool fresh(const Item& i, uint32_t now) const { return i.set && now - i.t < STALE_MS; }
    static void put(Item& i, int32_t v, uint32_t now) { i.v = v; i.t = now; i.set = true; }

    size_t buildBattery(uint8_t* out, uint32_t now);
    size_t buildCells(uint8_t pack, uint8_t* out, uint32_t now);
    size_t buildBaro(uint8_t* out, uint32_t now);
    size_t buildGps(uint8_t* out, uint32_t now);
    size_t buildAirspeed(uint8_t* out, uint32_t now);
    size_t buildTemp(uint8_t* out, uint32_t now);
    size_t buildRpm(uint8_t* out, uint32_t now);

    struct Pack {
        uint8_t  physId = sport::INVALID_ID;
        uint8_t  count = 0;
        uint16_t mv[MAX_CELLS] = {};
        uint32_t t = 0;
    } packs_[MAX_PACKS];

    Item vfas_;       // 0.01 V
    Item curr_;       // 0.1 A
    Item fuel_;       // %
    Item alt_;        // cm
    Item vspd_;       // cm/s
    Item lat_, lon_;  // 1e-7 deg
    Item gAlt_;       // cm
    Item gSpd_;       // 0.001 kn
    Item hdg_;        // 0.01 deg
    Item aspd_;       // 0.1 kn
    Item temp_[3];    // Tmp1, Tmp2, EscT (deg C)
    Item rpm_[2];     // RPM, EscRPM

    double   mAh_ = 0;          // aus Strom integriert
    uint32_t lastCurrMs_ = 0;
    uint8_t  next_ = 0;
};

// Minimal-Parser fuer Frames vom Empfaenger (nur Diagnose: Verbindung pruefen)
class Parser {
public:
    // true, wenn ein Frame mit gueltiger CRC fertig ist; type() liefert den Typ
    bool feed(uint8_t b);
    uint8_t type() const { return buf_[0]; }
    const uint8_t* payload() const { return buf_ + 1; }
private:
    uint8_t buf_[MAX_FRAME_LEN] = {};
    uint8_t len_ = 0, pos_ = 0;
    enum class State : uint8_t { Sync, Len, Data } state_ = State::Sync;
};

} // namespace crsf
