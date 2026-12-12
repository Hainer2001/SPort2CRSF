// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

#include "SPortProtocol.h"

namespace sport {

uint8_t physIdToWire(uint8_t id) {
    id &= 0x1F;
    const uint8_t b0 = id & 1, b1 = (id >> 1) & 1, b2 = (id >> 2) & 1,
                  b3 = (id >> 3) & 1, b4 = (id >> 4) & 1;
    return id | ((b0 ^ b1 ^ b2) << 5) | ((b2 ^ b3 ^ b4) << 6) | ((b0 ^ b2 ^ b4) << 7);
}

uint8_t physIdFromWire(uint8_t wire) {
    const uint8_t id = wire & 0x1F;
    if (id >= NUM_PHYS_IDS || physIdToWire(id) != wire) return INVALID_ID;
    return id;
}

uint8_t crc(const uint8_t* data, size_t len) {
    uint16_t sum = 0;
    for (size_t i = 0; i < len; ++i) {
        sum += data[i];
        sum += sum >> 8;
        sum &= 0xFF;
    }
    return 0xFF - static_cast<uint8_t>(sum);
}

void Parser::reset() {
    state_ = State::Idle;
    escape_ = false;
    len_ = 0;
}

void Parser::expectReply(uint8_t physId) {
    state_ = State::Data;
    physId_ = physId;
    escape_ = false;
    len_ = 0;
}

bool Parser::feed(uint8_t b, Packet& out) {
    if (b == START_BYTE) {          // kommt im Frame nie vor (Stuffing)
        state_ = State::PhysId;
        escape_ = false;
        len_ = 0;
        return false;
    }
    switch (state_) {
    case State::Idle:
        return false;
    case State::PhysId: {
        const uint8_t id = physIdFromWire(b);
        if (id == INVALID_ID) { state_ = State::Idle; return false; }
        expectReply(id);
        return false;
    }
    case State::Data:
        if (b == STUFF_BYTE) { escape_ = true; return false; }
        if (escape_) { b ^= STUFF_XOR; escape_ = false; }
        buf_[len_++] = b;
        if (len_ < sizeof(buf_)) return false;
        state_ = State::Idle;
        if (crc(buf_, 7) != buf_[7]) { ++crcErrors_; return false; }
        ++goodFrames_;
        out.physId  = physId_;
        out.frameId = buf_[0];
        out.dataId  = static_cast<uint16_t>(buf_[1] | (buf_[2] << 8));
        out.value   = static_cast<uint32_t>(buf_[3]) | (static_cast<uint32_t>(buf_[4]) << 8) |
                      (static_cast<uint32_t>(buf_[5]) << 16) | (static_cast<uint32_t>(buf_[6]) << 24);
        return true;
    }
    return false;
}

size_t buildFrame(uint8_t frameId, uint16_t dataId, uint32_t value, uint8_t* out) {
    uint8_t raw[8] = {frameId, uint8_t(dataId), uint8_t(dataId >> 8),
                      uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16), uint8_t(value >> 24), 0};
    raw[7] = crc(raw, 7);
    size_t n = 0;
    for (uint8_t b : raw) {
        if (b == START_BYTE || b == STUFF_BYTE) {
            out[n++] = STUFF_BYTE;
            out[n++] = b ^ STUFF_XOR;
        } else {
            out[n++] = b;
        }
    }
    return n;
}

} // namespace sport
