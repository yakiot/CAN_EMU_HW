#include <ESP32-TWAI-CAN.hpp>
#include "emulator.h"
#include <math.h>

#ifdef PROTOCOL_J1939
// J1939 PGNs
#define PGN_EEC1 61444   // Electronic Engine Controller 1 (engine RPM)
#define PGN_CCVS1 65265  // Cruise Control / Vehicle Speed
#define PGN_VI 65260     // Vehicle Identification (VIN)

// J1939 29-bit IDs: priority 6, SA = 0x00 (engine)
#define ID_EEC1 0x18F00400
#define ID_CCVS1 0x18FEF100
#define ID_VI 0x18FEEC00

// Broadcast period for periodic PGNs
#define BROADCAST_INTERVAL_MS 1000
#define VIN_INTERVAL_MS 1000

static unsigned long lastBroadcast = 0;
static unsigned long lastVinSend = 0;
static uint8_t vinTransfer[18] = {};
static uint8_t vinPacket = 0;
static uint32_t lastVinPacketAt = 0;

static bool sendJ1939(uint32_t id, const uint8_t* data, uint8_t len) {
  CanFrame frame = {0};
  frame.identifier = id;
  frame.extd = 1;
  frame.data_length_code = len > 8 ? 8 : len;
  memcpy(frame.data, data, frame.data_length_code);

  if (!ESP32Can.writeFrame(frame)) {
    DEBUG_PRINT("Failed to send J1939 frame ID: 0x%08lX\n", (unsigned long)id);
    return false;
  }
  return true;
}

static void broadcastEEC1() {
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  // Actual engine speed: bytes 3-4 (0-idx), 0.125 rpm/bit, little endian
  uint16_t raw = (uint16_t)(engineRpm / 0.125f);
  d[3] = raw & 0xFF;
  d[4] = (raw >> 8) & 0xFF;
  sendJ1939(ID_EEC1, d, 8);
}

static void broadcastCCVS1() {
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  // Wheel-based vehicle speed: bytes 1-2, 1/256 km/h per bit, little endian
  uint16_t raw = (uint16_t)(vehicleSpeed * 256.0f);
  d[1] = raw & 0xFF;
  d[2] = (raw >> 8) & 0xFF;
  // Ignition switch (byte 4, bits 0-1): 0b01 = on
  d[4] = 0x01;
  sendJ1939(ID_CCVS1, d, 8);
}

static void broadcastVIN() {
  // J1939 VI PGN: VIN as ASCII, '*' delimited, up to 200 bytes over TP.
  // Send the complete VIN with a trailing delimiter in three BAM packets and
  // pad the last packet with 0xFF.
  memcpy(vinTransfer, vin, 17);
  vinTransfer[17] = '*';
  const uint8_t bam[8] = {0x20, 18, 0, 3, 0xFF, 0xEC, 0xFE, 0};
  if (sendJ1939(0x18ECFF00, bam, 8)) {
    vinPacket = 1;
    lastVinPacketAt = millis();
    DEBUG_PRINT("VIN broadcast: %s\n", vin);
  }
}

static void pollVinTransfer() {
  if (!vinPacket) return;
  const uint32_t elapsed = millis() - lastVinPacketAt;
  if (elapsed > 750) { vinPacket = 0; return; }
  if (elapsed < 50) return;
  uint8_t data[8];
  memset(data, 0xFF, sizeof(data));
  data[0] = vinPacket;
  const size_t offset = (vinPacket - 1) * 7;
  memcpy(data + 1, vinTransfer + offset, min(size_t(7), sizeof(vinTransfer) - offset));
  if (!sendJ1939(0x18EBFF00, data, 8)) { vinPacket = 0; return; }
  lastVinPacketAt = millis();
  if (++vinPacket > 3) vinPacket = 0;
}

static void put32(uint8_t* bytes, uint32_t value) {
  for (uint8_t i = 0; i < 4; ++i) bytes[i] = value >> (i * 8);
}

static void broadcastAuxiliary() {
  uint8_t data[8];
  memset(data, 0xFF, sizeof(data));
  data[1] = uint8_t(lround(fuelLevel / 0.4));
  sendJ1939(0x18FEFC00, data, 8);
  memset(data, 0xFF, sizeof(data));
  const uint16_t voltage = uint16_t(lround(keyVoltage / 0.05));
  data[6] = voltage & 0xFF;
  data[7] = voltage >> 8;
  sendJ1939(0x18FEF700, data, 8);
  memset(data, 0xFF, sizeof(data));
  put32(data, uint32_t(llround(odometerKm / 0.005)));
  sendJ1939(0x18FEC100, data, 8);
  memset(data, 0xFF, sizeof(data));
  put32(data, uint32_t(llround(engineHours / 0.05)));
  sendJ1939(0x18FEE500, data, 8);
}

void processJ1939() {
  CanFrame ignored;
  for (uint16_t i = 0; i < 64 && ESP32Can.readFrame(ignored, 0); ++i) {
    recordCanFrame(ignored.identifier, ignored.extd, ignored.rtr);
  }
  unsigned long now = millis();
  if (now - lastBroadcast >= BROADCAST_INTERVAL_MS) {
    lastBroadcast = now;
    broadcastEEC1();
    broadcastCCVS1();
    broadcastAuxiliary();
  }
  pollVinTransfer();
  if (!vinPacket && (vinDirty || now - lastVinSend >= VIN_INTERVAL_MS)) {
    lastVinSend = now;
    vinDirty = false;
    broadcastVIN();
  }
}
#endif
