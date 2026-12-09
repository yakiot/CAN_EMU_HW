#include <Arduino.h>

#include <ESP32-TWAI-CAN.hpp>
#include "emulator.h"
#include <math.h>
#include <driver/twai.h>

// Define pins for SN65HVD230 CAN transceiver
#define CAN_TX 5
#define CAN_RX 4

// Emulation state
float engineRpm = 800.0;   // idle
float vehicleSpeed = 0.0;  // km/h
double fuelLevel = 50.0;
double keyVoltage = 12.6;
double odometerKm = 0.0;
double engineHours = 0.0;
char vin[18] = "1XPWD40X1ED215307";
char devId[24] = "ECUEMU";  // device name reported via WHO/DEVID
bool vinDirty = true;

static bool canReady = false;
static bool commandOverflow = false;
String cmdBuffer;

static uint32_t rxSeen = 0;
static uint32_t rxStandard = 0;
static uint32_t rxExtended = 0;
static uint32_t rxRemote = 0;
static uint32_t lastRxId = 0;
static uint32_t lastCanDiagnostic = 0;

void recordCanFrame(uint32_t id, bool extended, bool remote) {
  ++rxSeen;
  if (extended) ++rxExtended;
  else ++rxStandard;
  if (remote) ++rxRemote;
  lastRxId = id;
}

static void printCanDiagnostics() {
  if (!ENABLE_DEBUG || millis() - lastCanDiagnostic < 10000) return;
  lastCanDiagnostic = millis();
  twai_status_info_t status = {};
  const esp_err_t result = twai_get_status_info(&status);
  if (result != ESP_OK) {
    DEBUG_PRINT("[CAN] status unavailable err=%d\n", int(result));
    return;
  }
  DEBUG_PRINT("[CAN] state=%d rxSeen=%lu std=%lu ext=%lu rtr=%lu lastId=0x%08lX rxq=%lu txq=%lu rxErr=%lu txErr=%lu missed=%lu overrun=%lu busErr=%lu\n",
              int(status.state), (unsigned long)rxSeen, (unsigned long)rxStandard,
              (unsigned long)rxExtended, (unsigned long)rxRemote, (unsigned long)lastRxId,
              (unsigned long)status.msgs_to_rx, (unsigned long)status.msgs_to_tx,
              (unsigned long)status.rx_error_counter, (unsigned long)status.tx_error_counter,
              (unsigned long)status.rx_missed_count, (unsigned long)status.rx_overrun_count,
              (unsigned long)status.bus_error_count);
}

static bool readNumber(const String& command, float& value) {
  const char* start = command.c_str() + 4;
  char* end;
  value = strtof(start, &end);
  return end != start && *end == '\0' && isfinite(value);
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  DEBUG_PRINT("USB cmd: %s\n", cmd.c_str());
  char buf[192];

  if (cmd.startsWith("RPM:")) {
    float v;
    if (!readNumber(cmd, v)) { Serial.println("ERR invalid number"); return; }
    if (v < 0.0f) v = 0.0f;
    if (v > 8000.0f) v = 8000.0f;
    engineRpm = v;
    snprintf(buf, sizeof(buf), "OK RPM=%.0f", engineRpm);
    Serial.println(buf);
  } else if (cmd.startsWith("SPD:")) {
    float v;
    if (!readNumber(cmd, v)) { Serial.println("ERR invalid number"); return; }
    if (v < 0.0f) v = 0.0f;
    if (v > 250.0f) v = 250.0f;
    vehicleSpeed = v;
    snprintf(buf, sizeof(buf), "OK SPD=%.1f", vehicleSpeed);
    Serial.println(buf);
  } else if (cmd.startsWith("FUEL:") || cmd.startsWith("KEYV:") ||
             cmd.startsWith("ODO:") || cmd.startsWith("HOURS:")) {
    const int colon = cmd.indexOf(':');
    const char* start = cmd.c_str() + colon + 1;
    char* end;
    double value = strtod(start, &end);
    const bool fuel = cmd.startsWith("FUEL:");
    const bool voltage = cmd.startsWith("KEYV:");
    const bool distance = cmd.startsWith("ODO:");
    const double maximum = fuel ? 100.0 : voltage ? 60.0 : distance ? 20000000.0 : 200000000.0;
    if (end == start || *end != '\0' || !isfinite(value) || value < 0 || value > maximum) {
      Serial.println("ERR invalid metric value or range");
      return;
    }
    if (fuel) fuelLevel = value;
    else if (voltage) keyVoltage = value;
    else if (distance) odometerKm = value;
    else engineHours = value;
    snprintf(buf, sizeof(buf), "OK %s=%.3f", cmd.substring(0, colon).c_str(), value);
    Serial.println(buf);
  } else if (cmd.startsWith("VIN:")) {
    String candidate = cmd.substring(4);
    bool valid = candidate.length() == 17;
    for (size_t i = 0; i < candidate.length() && valid; ++i) {
      char c = candidate[i];
      valid = (c >= '0' && c <= '9') ||
              (c >= 'A' && c <= 'Z' && c != 'I' && c != 'O' && c != 'Q');
    }
    if (!valid) { Serial.println("ERR VIN requires 17 uppercase VIN characters"); return; }
    memcpy(vin, candidate.c_str(), 18);
    vinDirty = true;
    snprintf(buf, sizeof(buf), "OK VIN=%s", vin);
    Serial.println(buf);
  } else if (cmd == "STOP") {
    engineRpm = 0.0f;
    vehicleSpeed = 0.0f;
    Serial.println("OK STOP");
  } else if (cmd == "WHO") {
    snprintf(buf, sizeof(buf), "ID=%s", devId);
    Serial.println(buf);
  } else if (cmd == "STATUS") {
    snprintf(buf, sizeof(buf), "RPM=%.0f SPD=%.1f VIN=%s ID=%s FUEL=%.1f KEYV=%.2f ODO=%.3f HOURS=%.3f",
             engineRpm, vehicleSpeed, vin, devId, fuelLevel, keyVoltage, odometerKm, engineHours);
    Serial.println(buf);
  } else {
    Serial.println("ERR unknown cmd (RPM: / SPD: / VIN: / FUEL: / KEYV: / ODO: / HOURS: / STOP / STATUS / WHO)");
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, DEBUG_RX_PIN, DEBUG_TX_PIN);
  delay(1000);

  DEBUG_PRINT("\n\n=== Starting ESP32 USB CAN Emulator ===\n");
  Serial.printf("DEVID:%s\n", devId);
  DEBUG_PRINT("Commands: RPM:<n> SPD:<km/h> VIN:<17> FUEL:<%%> KEYV:<V> ODO:<km> HOURS:<h> STOP STATUS WHO\n");

  ESP32Can.setRxQueueSize(64);
  ESP32Can.setTxQueueSize(16);
#ifdef PROTOCOL_J1939
  canReady = ESP32Can.begin(TWAI_SPEED_250KBPS, CAN_TX, CAN_RX);
  if (canReady) DEBUG_PRINT("CAN J1939 started at 250 kbps\n");
#else
  canReady = ESP32Can.begin(TWAI_SPEED_500KBPS, CAN_TX, CAN_RX);
  if (canReady) DEBUG_PRINT("CAN OBD-II started at 500 kbps (11-bit, ECU 7E8)\n");
#endif
  if (!canReady) {
    Serial.println("ERR CAN bus failed!");
    Serial2.println("ERR CAN bus failed!");
  }
}

void loop() {
  // Read USB serial commands (line-delimited)
  for (uint16_t i = 0; i < 64 && Serial.available(); ++i) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (commandOverflow) Serial.println("ERR command too long");
      else handleCommand(cmdBuffer);
      cmdBuffer = "";
      commandOverflow = false;
    } else if (cmdBuffer.length() < 64) {
      cmdBuffer += c;
    } else {
      commandOverflow = true;
    }
  }

  if (!canReady) { delay(1); return; }
#ifdef PROTOCOL_J1939
  processJ1939();
#else
  processOBDII();
#endif
  printCanDiagnostics();
  delay(1);
}
