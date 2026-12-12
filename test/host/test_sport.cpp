// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// Host-Test: g++ -std=c++17 -I SPort_ESP32S3 test/host/test_sport.cpp SPort_ESP32S3/SPortProtocol.cpp SPort_ESP32S3/SPortTelemetry.cpp
#include "SPortProtocol.h"
#include "SPortTelemetry.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace sport;

static bool parse(const uint8_t* d, size_t n, Packet& p) {
    Parser ps;
    bool ok = false;
    for (size_t i = 0; i < n; ++i) ok = ps.feed(d[i], p) || ok;
    return ok;
}

int main() {
    // Physical-IDs mit Paritaet (bekannte Tabelle)
    const uint8_t ids[28] = {0x00,0xA1,0x22,0x83,0xE4,0x45,0xC6,0x67,0x48,0xE9,0x6A,0xCB,0xAC,0x0D,
                             0x8E,0x2F,0xD0,0x71,0xF2,0x53,0x34,0x95,0x16,0xB7,0x98,0x39,0xBA,0x1B};
    for (uint8_t i = 0; i < 28; ++i) {
        assert(physIdToWire(i) == ids[i]);
        assert(physIdFromWire(ids[i]) == i);
    }
    assert(physIdFromWire(0x7E) == INVALID_ID);

    // VFAS 12.34 V von Sensor 0x02
    uint8_t buf[32] = {START_BYTE, physIdToWire(2)};
    size_t n = 2 + buildFrame(DATA_FRAME, 0x0210, 1234, buf + 2);
    Packet p{};
    assert(parse(buf, n, p) && p.physId == 2 && p.dataId == 0x0210 && p.value == 1234);
    Value v[2];
    assert(decode(p, v, 2) == 1 && !strcmp(v[0].name, "VFAS") && fabsf(v[0].value - 12.34f) < 1e-4);

    // Stuffing: Wert mit 0x7E/0x7D-Bytes
    n = 2 + buildFrame(DATA_FRAME, 0x0100, 0x7D7E7D7E, buf + 2);
    assert(n > 10 && parse(buf, n, p) && p.value == 0x7D7E7D7E);

    // CRC-Fehler wird verworfen
    n = 2 + buildFrame(DATA_FRAME, 0x0210, 1234, buf + 2);
    buf[n - 1] ^= 0x01;
    assert(!parse(buf, n, p));

    // FLVSS: 6 Zellen, Zellen 3+4 = 3.700 V / 4.200 V
    uint32_t cells = 2 | (6 << 4) | (1850u << 8) | (2100u << 20);
    p = {1, DATA_FRAME, 0x0300, cells};
    assert(decode(p, v, 2) == 2);
    assert(!strcmp(v[0].name, "Cell3") && fabsf(v[0].value - 3.7f) < 1e-4);
    assert(!strcmp(v[1].name, "Cell4") && fabsf(v[1].value - 4.2f) < 1e-4);

    // GPS: 50.5 deg S  (Lat, negativ)
    p = {3, DATA_FRAME, 0x0800, 0x40000000u | 30300000u};
    assert(decode(p, v, 2) == 1 && !strcmp(v[0].name, "GPS-Lat") && fabsf(v[0].value + 50.5f) < 1e-4);

    // Antwort ohne Echo nach expectReply()
    Parser ps;
    ps.expectReply(5);
    n = buildFrame(DATA_FRAME, 0x0110, uint32_t(-150), buf);
    bool ok = false;
    for (size_t i = 0; i < n; ++i) ok = ps.feed(buf[i], p) || ok;
    assert(ok && p.physId == 5);
    assert(decode(p, v, 2) == 1 && fabsf(v[0].value + 1.5f) < 1e-4);

    puts("Alle Tests OK");
    return 0;
}
