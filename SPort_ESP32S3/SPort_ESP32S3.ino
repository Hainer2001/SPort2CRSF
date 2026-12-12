// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

// FrSky Smart.Port Master/Sniffer fuer ESP32-S3 mit CRSF-Telemetrie-Ausgabe (ELRS)
#include <Arduino.h>
#include "SPortBus.h"
#include "SPortTelemetry.h"
#include "CrsfTelemetry.h"
#include "config.h"

using namespace sport;

static Bus bus;
static crsf::Telemetry crsfTelemetry;
static crsf::Parser    crsfParser;
static uint32_t crsfFramesSent = 0, crsfFramesRx = 0, crsfLastRxMs = 0;

// ---- Tabelle der zuletzt empfangenen Werte ----
struct Slot {
    bool     used;
    uint8_t  physId;
    Value    v;
    uint32_t stamp;
};
static Slot values[64];

static void store(uint8_t physId, const Value& v) {
    Slot* freeSlot = nullptr;
    for (Slot& s : values) {
        if (s.used && s.physId == physId && strcmp(s.v.name, v.name) == 0) {
            s.v = v;
            s.stamp = millis();
            return;
        }
        if (!s.used && !freeSlot) freeSlot = &s;
    }
    if (freeSlot) *freeSlot = {true, physId, v, millis()};
}

static void handlePacket(const Packet& p) {
    crsfTelemetry.update(p, millis());
    Value vals[2];
    const size_t n = decode(p, vals, 2);
    for (size_t i = 0; i < n; ++i) store(p.physId, vals[i]);
}

static void printTable() {
    Serial.printf("\n--- S.Port Telemetrie (Frames OK: %lu, CRC-Fehler: %lu) ---\n",
                  (unsigned long)bus.parser().goodFrames(),
                  (unsigned long)bus.parser().crcErrors());
    const uint32_t now = millis();
    if (CRSF_ENABLED) {
        Serial.printf("CRSF: %lu Frames gesendet, Empfaenger %s (%lu Frames empfangen)\n",
                      (unsigned long)crsfFramesSent,
                      crsfLastRxMs && now - crsfLastRxMs < 1000 ? "verbunden" : "nicht erkannt",
                      (unsigned long)crsfFramesRx);
    }
    for (const Slot& s : values) {
        if (!s.used) continue;
        Serial.printf("ID 0x%02X  %-12s %12.3f %-6s (vor %lu ms)\n", s.physId, s.v.name,
                      s.v.value, s.v.unit, (unsigned long)(now - s.stamp));
    }
}

// ---- Master: Sensorsuche + Round-Robin-Polling ----
static uint32_t lastSeen[NUM_PHYS_IDS];   // 0 = nie gesehen
static bool isActive(uint8_t id) {
    return lastSeen[id] && (millis() - lastSeen[id] < SENSOR_LOST_MS);
}

static uint8_t nextId(uint8_t from, bool active) {
    for (uint8_t i = 1; i <= NUM_PHYS_IDS; ++i) {
        const uint8_t id = (from + i) % NUM_PHYS_IDS;
        if (isActive(id) == active) return id;
    }
    return INVALID_ID;
}

static void dumpRaw(const char* tag, bool ok) {
    if (!SPORT_DEBUG_RAW || bus.rawLen() <= 2) return;   // nur Echo -> keine Antwort
    Serial.printf("%s %s:", tag, ok ? "OK " : "ERR");
    for (size_t i = 0; i < bus.rawLen(); ++i) Serial.printf(" %02X", bus.rawBytes()[i]);
    Serial.println();
}

static void masterSlot() {
    static uint8_t activeId = NUM_PHYS_IDS - 1, scanId = NUM_PHYS_IDS - 1;
    static uint32_t slot = 0;

    uint8_t id = INVALID_ID;
    if (++slot % SCAN_EVERY_N_SLOTS != 0) id = nextId(activeId, true);
    if (id != INVALID_ID) {
        activeId = id;
    } else {
        id = nextId(scanId, false);           // inaktive IDs nacheinander abfragen
        if (id == INVALID_ID) id = nextId(activeId, true);
        else scanId = id;
    }
    if (id == INVALID_ID) return;

    Packet p;
    const bool ok = bus.poll(id, p, REPLY_TIMEOUT_US);
    dumpRaw("RX", ok);
    if (ok) {
        if (!isActive(id)) Serial.printf("Sensor gefunden: Physical-ID 0x%02X\n", id);
        lastSeen[id] = millis() | 1;
        if (p.frameId == DATA_FRAME && p.dataId != 0) handlePacket(p);
    }
}

static void crsfService() {
    static uint32_t lastTx = 0;
    while (Serial2.available()) {
        if (crsfParser.feed(uint8_t(Serial2.read()))) {
            ++crsfFramesRx;
            crsfLastRxMs = millis();
        }
    }
    if (millis() - lastTx < CRSF_FRAME_INTERVAL_MS) return;
    lastTx = millis();
    uint8_t frame[crsf::MAX_FRAME_LEN];
    const size_t n = crsfTelemetry.nextFrame(frame, millis());
    if (n && Serial2.availableForWrite() >= int(n)) {
        Serial2.write(frame, n);
        ++crsfFramesSent;
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.printf("FrSky S.Port %s auf GPIO %d\n", SPORT_MASTER ? "Master" : "Sniffer",
                  (int)SPORT_PIN);
    if (!bus.begin(SPORT_PIN, SPORT_UART, SPORT_INVERTED)) {
        Serial.println("Fehler: UART-Initialisierung fehlgeschlagen");
        while (true) delay(1000);
    }
    if (CRSF_ENABLED) {
        Serial2.setRxBufferSize(1024);
        Serial2.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);
        Serial.printf("CRSF an Empfaenger: TX GPIO %d, RX GPIO %d, %lu Baud\n",
                      CRSF_TX_PIN, CRSF_RX_PIN, (unsigned long)CRSF_BAUD);
    }
    if (!bus.idleLevelOk()) {
        Serial.printf("WARNUNG: falscher Ruhepegel an GPIO %d (erwartet %s). "
                      "Externen Pull-%s entfernen bzw. SPORT_INVERTED pruefen!\n",
                      (int)SPORT_PIN, SPORT_INVERTED ? "LOW" : "HIGH",
                      SPORT_INVERTED ? "up" : "down");
    }
}

void loop() {
    static uint32_t lastPrint = 0, lastSlot = 0;

    if (SPORT_MASTER) {
        if (millis() - lastSlot >= POLL_SLOT_MS) {
            lastSlot = millis();
            masterSlot();
        }
    } else {
        Packet p;
        const uint32_t crcBefore = bus.parser().crcErrors();
        const bool ok = bus.sniff(p, 10);
        if (ok || bus.parser().crcErrors() != crcBefore) dumpRaw("RX", ok);
        if (ok && p.frameId == DATA_FRAME) handlePacket(p);
    }

    if (CRSF_ENABLED) crsfService();

    if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
        lastPrint = millis();
        printTable();
    }
}
