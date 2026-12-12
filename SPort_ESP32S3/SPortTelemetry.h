// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// FrSky Smart.Port – Dekodierung der Data-IDs in physikalische Werte
#pragma once
#include "SPortProtocol.h"

namespace sport {

struct Value {
    char        name[20];  // z.B. "VFAS", "Cell3", "GPS-Lat"
    float       value;
    const char* unit;      // z.B. "V", "A", "m", "deg"
};

// Dekodiert ein Paket in 0..maxOut Werte (FLVSS liefert 2 Zellen pro Frame).
// Unbekannte IDs werden als Rohwert "0xXXXX" zurueckgegeben.
size_t decode(const Packet& p, Value* out, size_t maxOut);

} // namespace sport
