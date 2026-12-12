// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Hainer2001
//
// This file is part of SPort2CRSF: https://github.com/Hainer2001/SPort2CRSF

#pragma once
#include <driver/gpio.h>
#include <driver/uart.h>

// ---- Hardware ----
constexpr gpio_num_t  SPORT_PIN  = GPIO_NUM_4;   // S.Port-Signalleitung
constexpr uart_port_t SPORT_UART = UART_NUM_1;
constexpr bool        SPORT_INVERTED = true;     // Standard-S.Port: invertiert

// ---- Betriebsart ----
// true : ESP32 ist Master und pollt die Sensoren (KEIN Empfaenger am Bus!)
// false: Sniffer, liest nur mit (Empfaenger ist Master)
constexpr bool SPORT_MASTER = true;

// ---- Master-Timing ----
constexpr uint32_t POLL_SLOT_MS       = 12;     // Abstand der Polls (~wie FrSky-Rx)
constexpr uint32_t REPLY_TIMEOUT_US   = 6000;   // Wartezeit auf Antwort
constexpr uint32_t SENSOR_LOST_MS     = 3000;   // ohne Antwort -> inaktiv
constexpr uint32_t SCAN_EVERY_N_SLOTS = 8;      // jeder n-te Slot sucht neue Sensoren

// ---- CRSF-Ausgabe an ELRS-Empfaenger (Telemetrie -> EdgeTX) ----
constexpr bool     CRSF_ENABLED = true;
constexpr int      CRSF_TX_PIN  = 5;             // ESP TX -> RX-Pad des Empfaengers
constexpr int      CRSF_RX_PIN  = 6;             // ESP RX <- TX-Pad des Empfaengers (Diagnose)
constexpr uint32_t CRSF_BAUD    = 420000;        // = "UART baud" im ELRS-Empfaenger
constexpr uint32_t CRSF_FRAME_INTERVAL_MS = 50;  // alle 50 ms ein Telemetrie-Frame

// ---- Ausgabe ----
constexpr uint32_t PRINT_INTERVAL_MS  = 1000;

// ---- Diagnose ----
// true: Rohbytes jeder Sensorantwort in Hex ausgeben (Echo 7E <ID> + Antwort)
constexpr bool SPORT_DEBUG_RAW = false;
