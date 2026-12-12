// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

#include "CrsfTelemetry.h"

namespace crsf {

uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0xD5) : uint8_t(crc << 1);
    }
    return crc;
}

size_t buildFrame(uint8_t type, const uint8_t* payload, size_t len, uint8_t* out) {
    out[0] = SYNC_BYTE;
    out[1] = uint8_t(len + 2);           // Typ + Payload + CRC
    out[2] = type;
    for (size_t i = 0; i < len; ++i) out[3 + i] = payload[i];
    out[3 + len] = crc8(out + 2, len + 1);
    return len + 4;
}

namespace {
// Big-Endian schreiben
uint8_t* be16(uint8_t* p, uint32_t v) { *p++ = uint8_t(v >> 8); *p++ = uint8_t(v); return p; }
uint8_t* be24(uint8_t* p, uint32_t v) { *p++ = uint8_t(v >> 16); return be16(p, v); }
uint8_t* be32(uint8_t* p, uint32_t v) { *p++ = uint8_t(v >> 24); return be24(p, v); }
uint32_t clampU16(int64_t v) { return v < 0 ? 0 : (v > 0xFFFF ? 0xFFFF : uint32_t(v)); }
int32_t  clampS16(int64_t v) { return v < -32768 ? -32768 : (v > 32767 ? 32767 : int32_t(v)); }
} // namespace

void Telemetry::update(const sport::Packet& p, uint32_t now) {
    if (p.frameId != sport::DATA_FRAME) return;
    const uint16_t id = p.dataId;
    const int32_t  s  = static_cast<int32_t>(p.value);

    if (id >= 0x0300 && id <= 0x030F) {                 // FLVSS-Zellen
        Pack* pk = nullptr;
        for (Pack& c : packs_) if (c.physId == p.physId) { pk = &c; break; }
        if (!pk) for (Pack& c : packs_) if (c.physId == sport::INVALID_ID) { c.physId = p.physId; pk = &c; break; }
        if (!pk) return;
        const uint8_t first = p.value & 0x0F;
        pk->count = (p.value >> 4) & 0x0F;
        if (pk->count > MAX_CELLS) pk->count = MAX_CELLS;
        for (uint8_t i = 0; i < 2; ++i) {
            const uint8_t idx = first + i;
            if (idx < pk->count) pk->mv[idx] = uint16_t(((p.value >> (8 + 12 * i)) & 0xFFF) * 2);
        }
        pk->t = now;
    }
    else if (id >= 0x0210 && id <= 0x021F) put(vfas_, s, now);
    else if (id >= 0x0200 && id <= 0x020F) {
        if (curr_.set && lastCurrMs_) mAh_ += curr_.v * 100.0 * (now - lastCurrMs_) / 3600000.0;
        lastCurrMs_ = now;
        put(curr_, s, now);
    }
    else if (id >= 0x0600 && id <= 0x060F) put(fuel_, s, now);
    else if (id >= 0x0100 && id <= 0x010F) put(alt_, s, now);
    else if (id >= 0x0110 && id <= 0x011F) put(vspd_, s, now);
    else if (id >= 0x0800 && id <= 0x080F) {
        const int64_t mins = p.value & 0x3FFFFFFF;             // 1/10000 Minuten
        int32_t deg7 = int32_t(mins * 50 / 3);                 // -> 1e-7 Grad
        if (p.value & 0x40000000u) deg7 = -deg7;
        put((p.value & 0x80000000u) ? lon_ : lat_, deg7, now);
    }
    else if (id >= 0x0820 && id <= 0x082F) put(gAlt_, s, now);
    else if (id >= 0x0830 && id <= 0x083F) put(gSpd_, s, now);
    else if (id >= 0x0840 && id <= 0x084F) put(hdg_, s, now);
    else if (id >= 0x0A00 && id <= 0x0A0F) put(aspd_, s, now);
    else if (id >= 0x0400 && id <= 0x040F) put(temp_[0], s, now);
    else if (id >= 0x0410 && id <= 0x041F) put(temp_[1], s, now);
    else if (id >= 0x0B70 && id <= 0x0B7F) put(temp_[2], int8_t(p.value & 0xFF), now);
    else if (id >= 0x0500 && id <= 0x050F) put(rpm_[0], s, now);
    else if (id >= 0x0B60 && id <= 0x0B6F) put(rpm_[1], int32_t((p.value & 0xFFFF) * 100), now);
}

size_t Telemetry::buildBattery(uint8_t* out, uint32_t now) {
    uint32_t dV = 0;                                    // 0.1 V
    if (fresh(vfas_, now)) {
        dV = clampU16((vfas_.v + 5) / 10);
    } else {
        uint32_t mv = 0;
        for (const Pack& pk : packs_)
            if (pk.physId != sport::INVALID_ID && now - pk.t < STALE_MS)
                for (uint8_t i = 0; i < pk.count; ++i) mv += pk.mv[i];
        if (!mv) return 0;
        dV = clampU16((mv + 50) / 100);
    }
    uint8_t pl[8], *p = pl;
    p = be16(p, dV);
    p = be16(p, fresh(curr_, now) ? clampU16(curr_.v) : 0);   // 0.1 A
    p = be24(p, uint32_t(mAh_));
    *p++ = fresh(fuel_, now) ? uint8_t(fuel_.v > 100 ? 100 : fuel_.v) : 0;
    return buildFrame(TYPE_BATTERY, pl, p - pl, out);
}

size_t Telemetry::buildCells(uint8_t pack, uint8_t* out, uint32_t now) {
    const Pack& pk = packs_[pack];
    if (pk.physId == sport::INVALID_ID || pk.count == 0 || now - pk.t >= STALE_MS) return 0;
    uint8_t pl[1 + 2 * MAX_CELLS], *p = pl;
    *p++ = pack;                                        // source_id < 128 -> "Cels"-Sensor
    for (uint8_t i = 0; i < pk.count; ++i) p = be16(p, pk.mv[i]);
    return buildFrame(TYPE_CELLS, pl, p - pl, out);
}

size_t Telemetry::buildBaro(uint8_t* out, uint32_t now) {
    uint8_t pl[4], *p = pl;
    if (fresh(alt_, now)) {
        const int32_t dm = alt_.v / 10;
        uint32_t packed;
        if (dm >= -10000 && dm <= 0x7FFF - 10000) packed = uint32_t(dm + 10000);   // dm + 10000
        else packed = 0x8000 | clampU16(alt_.v / 100);                               // Meter, MSB gesetzt
        p = be16(p, packed);
        p = be16(p, uint16_t(clampS16(fresh(vspd_, now) ? vspd_.v : 0)));
        return buildFrame(TYPE_BARO_ALT, pl, p - pl, out);
    }
    if (fresh(vspd_, now)) {
        p = be16(p, uint16_t(clampS16(vspd_.v)));
        return buildFrame(TYPE_VARIO, pl, p - pl, out);
    }
    return 0;
}

size_t Telemetry::buildGps(uint8_t* out, uint32_t now) {
    if (!fresh(lat_, now) || !fresh(lon_, now)) return 0;
    uint8_t pl[15], *p = pl;
    p = be32(p, uint32_t(lat_.v));
    p = be32(p, uint32_t(lon_.v));
    p = be16(p, fresh(gSpd_, now) ? clampU16(int64_t(gSpd_.v) * 1852 / 100000) : 0);  // km/h * 10
    p = be16(p, fresh(hdg_, now) ? clampU16(hdg_.v) : 0);                            // deg * 100
    p = be16(p, fresh(gAlt_, now) ? clampU16(gAlt_.v / 100 + 1000) : 1000);          // m + 1000
    *p++ = 0;                                                                        // Satelliten: unbekannt
    return buildFrame(TYPE_GPS, pl, p - pl, out);
}

size_t Telemetry::buildAirspeed(uint8_t* out, uint32_t now) {
    if (!fresh(aspd_, now)) return 0;
    uint8_t pl[2];
    be16(pl, clampU16(int64_t(aspd_.v) * 1852 / 1000));                              // km/h * 10
    return buildFrame(TYPE_AIRSPEED, pl, sizeof(pl), out);
}

size_t Telemetry::buildTemp(uint8_t* out, uint32_t now) {
    int n = 0;
    for (int i = 0; i < 3; ++i) if (fresh(temp_[i], now)) n = i + 1;
    if (!n) return 0;
    uint8_t pl[1 + 2 * 3], *p = pl;
    *p++ = 0;
    for (int i = 0; i < n; ++i)
        p = be16(p, uint16_t(clampS16(fresh(temp_[i], now) ? int64_t(temp_[i].v) * 10 : 0)));  // 0.1 deg C
    return buildFrame(TYPE_TEMP, pl, p - pl, out);
}

size_t Telemetry::buildRpm(uint8_t* out, uint32_t now) {
    int n = 0;
    for (int i = 0; i < 2; ++i) if (fresh(rpm_[i], now)) n = i + 1;
    if (!n) return 0;
    uint8_t pl[1 + 3 * 2], *p = pl;
    *p++ = 0;
    for (int i = 0; i < n; ++i) p = be24(p, uint32_t(fresh(rpm_[i], now) ? rpm_[i].v : 0));
    return buildFrame(TYPE_RPM, pl, p - pl, out);
}

size_t Telemetry::nextFrame(uint8_t* out, uint32_t now) {
    constexpr uint8_t SLOTS = 8;
    for (uint8_t tries = 0; tries < SLOTS; ++tries) {
        const uint8_t slot = next_;
        next_ = (next_ + 1) % SLOTS;
        size_t n = 0;
        switch (slot) {
        case 0: n = buildBattery(out, now); break;
        case 1: n = buildCells(0, out, now); break;
        case 2: n = buildCells(1, out, now); break;
        case 3: n = buildBaro(out, now); break;
        case 4: n = buildGps(out, now); break;
        case 5: n = buildAirspeed(out, now); break;
        case 6: n = buildTemp(out, now); break;
        case 7: n = buildRpm(out, now); break;
        }
        if (n) return n;
    }
    return 0;
}

bool Parser::feed(uint8_t b) {
    switch (state_) {
    case State::Sync:
        if (b == SYNC_BYTE || b == 0xEA || b == 0xEC || b == 0xEE) state_ = State::Len;
        return false;
    case State::Len:
        if (b < 2 || b > MAX_FRAME_LEN) { state_ = State::Sync; return false; }
        len_ = b; pos_ = 0; state_ = State::Data;
        return false;
    case State::Data:
        buf_[pos_++] = b;
        if (pos_ < len_) return false;
        state_ = State::Sync;
        return crc8(buf_, len_ - 1) == buf_[len_ - 1];
    }
    return false;
}

} // namespace crsf
