// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

#include "SPortTelemetry.h"
#include <stdio.h>
#include <string.h>

namespace sport {

namespace {

enum class Kind : uint8_t {
    S32,          // value (signed) / div
    U32,          // value (unsigned) / div
    U8,           // unteres Byte / div
    Cells,        // FLVSS/MLVSS: 2 Zellen pro Frame
    GpsLatLon,    // Lat/Lon in 1/10000 Minuten
    GpsTimeDate,
    Lo16Hi16,     // low16 / div, high16 / div2 (zwei Werte)
};

struct Entry {
    uint16_t    first;   // erste ID des Bereichs (16 Instanzen)
    uint16_t    last;
    const char* name;
    const char* unit;
    float       div;
    Kind        kind;
    const char* name2;   // nur Lo16Hi16
    const char* unit2;
    float       div2;
};

// Quelle: FrSky S.Port Data-IDs (wie in OpenTX/EdgeTX verwendet)
const Entry TABLE[] = {
    {0x0100, 0x010F, "Alt",      "m",    100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0110, 0x011F, "VSpd",     "m/s",  100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0200, 0x020F, "Curr",     "A",    10.0f,    Kind::U32, nullptr, nullptr, 1.0f},
    {0x0210, 0x021F, "VFAS",     "V",    100.0f,   Kind::U32, nullptr, nullptr, 1.0f},
    {0x0300, 0x030F, "Cell",     "V",    500.0f,   Kind::Cells, nullptr, nullptr, 1.0f},
    {0x0400, 0x040F, "Tmp1",     "C",    1.0f,     Kind::S32, nullptr, nullptr, 1.0f},
    {0x0410, 0x041F, "Tmp2",     "C",    1.0f,     Kind::S32, nullptr, nullptr, 1.0f},
    {0x0500, 0x050F, "RPM",      "rpm",  1.0f,     Kind::U32, nullptr, nullptr, 1.0f},
    {0x0600, 0x060F, "Fuel",     "%",    1.0f,     Kind::U32, nullptr, nullptr, 1.0f},
    {0x0700, 0x070F, "AccX",     "g",    100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0710, 0x071F, "AccY",     "g",    100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0720, 0x072F, "AccZ",     "g",    100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0800, 0x080F, "GPS",      "deg",  600000.f, Kind::GpsLatLon, nullptr, nullptr, 1.0f},
    {0x0820, 0x082F, "GAlt",     "m",    100.0f,   Kind::S32, nullptr, nullptr, 1.0f},
    {0x0830, 0x083F, "GSpd",     "kn",   1000.0f,  Kind::U32, nullptr, nullptr, 1.0f},
    {0x0840, 0x084F, "Hdg",      "deg",  100.0f,   Kind::U32, nullptr, nullptr, 1.0f},
    {0x0850, 0x085F, "GPSTime",  "",     1.0f,     Kind::GpsTimeDate, nullptr, nullptr, 1.0f},
    {0x0900, 0x090F, "A3",       "V",    100.0f,   Kind::U32, nullptr, nullptr, 1.0f},
    {0x0910, 0x091F, "A4",       "V",    100.0f,   Kind::U32, nullptr, nullptr, 1.0f},
    {0x0A00, 0x0A0F, "ASpd",     "kn",   10.0f,    Kind::U32, nullptr, nullptr, 1.0f},
    {0x0A10, 0x0A1F, "FuelQty",  "ml",   100.0f,   Kind::U32, nullptr, nullptr, 1.0f},
    {0x0B00, 0x0B0F, "RB1V",     "V",    1000.0f,  Kind::Lo16Hi16, "RB1A", "A", 100.0f},
    {0x0B10, 0x0B1F, "RB2V",     "V",    1000.0f,  Kind::Lo16Hi16, "RB2A", "A", 100.0f},
    {0x0B50, 0x0B5F, "EscV",     "V",    100.0f,   Kind::Lo16Hi16, "EscA", "A", 100.0f},
    {0x0B60, 0x0B6F, "EscR",     "rpm",  0.01f,    Kind::Lo16Hi16, "EscC", "mAh", 1.0f},
    {0x0B70, 0x0B7F, "EscT",     "C",    1.0f,     Kind::U8, nullptr, nullptr, 1.0f},
    {0x0E50, 0x0E5F, "BecV",     "V",    100.0f,   Kind::Lo16Hi16, "BecA", "A", 100.0f},
};

void setName(Value& v, const char* base, uint16_t instance) {
    if (instance) snprintf(v.name, sizeof(v.name), "%s_%u", base, instance);
    else          snprintf(v.name, sizeof(v.name), "%s", base);
}

} // namespace

size_t decode(const Packet& p, Value* out, size_t maxOut) {
    if (maxOut == 0 || p.frameId != DATA_FRAME) return 0;

    const Entry* e = nullptr;
    for (const Entry& t : TABLE)
        if (p.dataId >= t.first && p.dataId <= t.last) { e = &t; break; }

    if (!e) {
        snprintf(out[0].name, sizeof(out[0].name), "0x%04X", p.dataId);
        out[0].value = static_cast<float>(p.value);
        out[0].unit  = "raw";
        return 1;
    }

    const uint16_t inst = p.dataId - e->first;
    switch (e->kind) {
    case Kind::S32:
        setName(out[0], e->name, inst);
        out[0].value = static_cast<int32_t>(p.value) / e->div;
        out[0].unit  = e->unit;
        return 1;
    case Kind::U32:
        setName(out[0], e->name, inst);
        out[0].value = p.value / e->div;
        out[0].unit  = e->unit;
        return 1;
    case Kind::U8:
        setName(out[0], e->name, inst);
        out[0].value = (p.value & 0xFF) / e->div;
        out[0].unit  = e->unit;
        return 1;
    case Kind::Cells: {
        // Bit 0-3: Index der ersten Zelle, Bit 4-7: Zellenanzahl,
        // Bit 8-19 / 20-31: Zellspannungen in 2 mV
        const uint8_t first = p.value & 0x0F;
        const uint8_t count = (p.value >> 4) & 0x0F;
        size_t n = 0;
        for (uint8_t i = 0; i < 2 && n < maxOut; ++i) {
            const uint8_t idx = first + i;
            if (idx >= count) break;
            snprintf(out[n].name, sizeof(out[n].name), inst ? "Cell%u_%u" : "Cell%u",
                     idx + 1, inst);
            out[n].value = ((p.value >> (8 + 12 * i)) & 0xFFF) / e->div;
            out[n].unit  = e->unit;
            ++n;
        }
        return n;
    }
    case Kind::GpsLatLon: {
        // Bit 31: 1 = Laengengrad, Bit 30: negativ (S/W), Bit 0-29: 1/10000 min
        const bool lon = p.value & 0x80000000u;
        const bool neg = p.value & 0x40000000u;
        float deg = (p.value & 0x3FFFFFFFu) / e->div;
        setName(out[0], lon ? "GPS-Lon" : "GPS-Lat", inst);
        out[0].value = neg ? -deg : deg;
        out[0].unit  = e->unit;
        return 1;
    }
    case Kind::GpsTimeDate: {
        // Byte0 == 0xFF: Zeit (hh mm ss), sonst Datum (yy mm dd), je Byte3..1
        const bool time = (p.value & 0xFF) == 0xFF;
        const unsigned a = (p.value >> 24) & 0xFF, b = (p.value >> 16) & 0xFF,
                       c = (p.value >> 8) & 0xFF;
        setName(out[0], time ? "GPS-Time" : "GPS-Date", inst);
        out[0].value = static_cast<float>(a * 10000u + b * 100u + c); // hhmmss / yymmdd
        out[0].unit  = time ? "hhmmss" : "yymmdd";
        return 1;
    }
    case Kind::Lo16Hi16:
        setName(out[0], e->name, inst);
        out[0].value = (p.value & 0xFFFF) / e->div;
        out[0].unit  = e->unit;
        if (maxOut < 2) return 1;
        setName(out[1], e->name2, inst);
        out[1].value = (p.value >> 16) / e->div2;
        out[1].unit  = e->unit2;
        return 2;
    }
    return 0;
}

} // namespace sport
