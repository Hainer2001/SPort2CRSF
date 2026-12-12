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
