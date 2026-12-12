// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// Host-Test: g++ -std=c++11 -I SPort_ESP32S3 test/host/test_crsf.cpp SPort_ESP32S3/CrsfTelemetry.cpp SPort_ESP32S3/SPortProtocol.cpp
#include "CrsfTelemetry.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace crsf;

static const uint8_t* findFrame(Telemetry& t, uint8_t type, uint32_t now, size_t& len) {
    static uint8_t buf[MAX_FRAME_LEN];
    for (int i = 0; i < 16; ++i) {
        len = t.nextFrame(buf, now);
        if (len && buf[2] == type) return buf;
    }
    return nullptr;
}

int main() {
    // CRC-8/DVB-S2 Pruefwert
    assert(crc8(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0xBC);

    Telemetry t;
    // FLVSS (Physical-ID 1), 3 Zellen: 4.000 V, 3.900 V, 3.800 V
    t.update({1, sport::DATA_FRAME, 0x0300, 0u | (3u << 4) | (2000u << 8) | (1950u << 20)}, 100);
    t.update({1, sport::DATA_FRAME, 0x0300, 2u | (3u << 4) | (1900u << 8)}, 110);

    size_t n;
    const uint8_t* f = findFrame(t, TYPE_CELLS, 120, n);
    assert(f && n == 4 + 1 + 6);
    assert(f[0] == SYNC_BYTE && f[1] == n - 2 && f[3] == 0);
    assert(f[4] == 0x0F && f[5] == 0xA0);                 // 4000 mV BE
    assert(f[6] == 0x0F && f[7] == 0x3C);                 // 3900
    assert(f[8] == 0x0E && f[9] == 0xD8);                 // 3800
    assert(f[n - 1] == crc8(f + 2, n - 3));

    // Batterie aus Zellsumme: 11.7 V -> 117 dV
    f = findFrame(t, TYPE_BATTERY, 120, n);
    assert(f && n == 4 + 8 && f[3] == 0 && f[4] == 117);

    // Baro: 12.34 m, -1.5 m/s
    t.update({2, sport::DATA_FRAME, 0x0100, 1234}, 130);
    t.update({2, sport::DATA_FRAME, 0x0110, uint32_t(-150)}, 130);
    f = findFrame(t, TYPE_BARO_ALT, 140, n);
    assert(f && ((f[3] << 8) | f[4]) == 10123 && int16_t((f[5] << 8) | f[6]) == -150);

    // Veraltete Daten werden nicht gesendet
    assert(!findFrame(t, TYPE_CELLS, 120 + Telemetry::STALE_MS + 10, n));

    // GPS: 50.5 N / 8.25 E
    t.update({3, sport::DATA_FRAME, 0x0800, 30300000u}, 200);
    t.update({3, sport::DATA_FRAME, 0x0800, 0x80000000u | 4950000u}, 200);
    f = findFrame(t, TYPE_GPS, 210, n);
    assert(f);
    const int32_t lat = int32_t((uint32_t(f[3]) << 24) | (f[4] << 16) | (f[5] << 8) | f[6]);
    const int32_t lon = int32_t((uint32_t(f[7]) << 24) | (f[8] << 16) | (f[9] << 8) | f[10]);
    assert(lat == 505000000 && lon == 82500000);

    // Parser erkennt eigenen Frame
    Parser p;
    bool ok = false;
    for (size_t i = 0; i < n; ++i) ok = p.feed(f[i]) || ok;
    assert(ok && p.type() == TYPE_GPS);

    puts("CRSF-Tests OK");
    return 0;
}
