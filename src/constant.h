#pragma once

#include <Arduino.h>

static constexpr bool ENABLE_DEBUG = true;

#define DEBUG_RX_PIN 16
#define DEBUG_TX_PIN 17

#define DEBUG_PRINT(...) do { if (ENABLE_DEBUG) { Serial.printf(__VA_ARGS__); Serial2.printf(__VA_ARGS__); } } while (0)

#if defined(PROTOCOL_J1939) == defined(PROTOCOL_OBD2)
#error "Select exactly one protocol: PROTOCOL_J1939 or PROTOCOL_OBD2"
#endif
