#include <ESP32-TWAI-CAN.hpp>
#include "emulator.h"

#ifdef PROTOCOL_OBD2
static uint8_t vinPayload[20];
static size_t vinOffset = 0;
static uint8_t sequence = 1;
static uint8_t blockRemaining = 0;
static bool unlimitedBlock = false;
static bool waitingFlow = false;
static uint8_t waitFrames = 0;
static uint32_t transferAt = 0;
static uint32_t lastFrameAt = 0;
static uint32_t separationUs = 0;

static bool sendOBD(const uint8_t* data, size_t length) {
  CanFrame frame = {};
  frame.identifier = 0x7E8;
  frame.data_length_code = 8;
  memcpy(frame.data, data, min(length, size_t(8)));
  bool sent = ESP32Can.writeFrame(frame);
  DEBUG_PRINT("[OBD-II] TX 7E8 %02X %02X %02X %02X %02X %02X %02X %02X %s\n",
              frame.data[0], frame.data[1], frame.data[2], frame.data[3],
              frame.data[4], frame.data[5], frame.data[6], frame.data[7],
              sent ? "OK" : "FAILED");
  return sent;
}

static void reply(const uint8_t* payload, size_t length) {
  uint8_t data[8] = {};
  data[0] = length;
  memcpy(data + 1, payload, length);
  sendOBD(data, length + 1);
}

static void handleOBD(const CanFrame& frame) {
  if (frame.extd || frame.rtr || frame.data_length_code > 8 ||
      frame.data_length_code < 3 ||
      (frame.identifier != 0x7DF && frame.identifier != 0x7E0)) return;
  if ((frame.data[0] >> 4) == 3) {
    if (frame.identifier != 0x7E0 || !vinOffset || !waitingFlow) return;
    uint8_t status = frame.data[0] & 15;
    if (status == 1 && ++waitFrames <= 3) { transferAt = millis(); return; }
    uint8_t stmin = frame.data[2];
    if (status != 0 || (stmin > 0x7F && (stmin < 0xF1 || stmin > 0xF9))) {
      vinOffset = 0;
      return;
    }
    separationUs = stmin <= 0x7F ? uint32_t(stmin) * 1000 : uint32_t(stmin - 0xF0) * 100;
    blockRemaining = frame.data[1];
    unlimitedBlock = blockRemaining == 0;
    waitingFlow = false;
    waitFrames = 0;
    transferAt = millis();
    lastFrameAt = micros();
    return;
  }
  if (frame.data[0] != 2) return;
  DEBUG_PRINT("[OBD-II] RX %03lX mode=%02X pid=%02X\n",
              (unsigned long)frame.identifier, frame.data[1], frame.data[2]);
  if (vinOffset) return;
  const uint8_t mode = frame.data[1];
  const uint8_t pid = frame.data[2];
  if (mode == 1 && pid == 0) {
    // Supported PIDs 0x01-0x20: 0x0C, 0x0D, 0x1F; continuation to page 0x20.
    const uint8_t payload[] = {0x41, 0, 0x00, 0x18, 0x00, 0x03};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x20) {
    // Supported PIDs 0x21-0x40: 0x2F; continuation to page 0x40.
    const uint8_t payload[] = {0x41, 0x20, 0x00, 0x02, 0x00, 0x01};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x40) {
    // Supported PIDs 0x41-0x60: 0x42; continuation to page 0x60.
    const uint8_t payload[] = {0x41, 0x40, 0x40, 0x00, 0x00, 0x01};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && (pid == 0x60 || pid == 0x80)) {
    // Nothing supported in this page; continuation to the next page.
    const uint8_t payload[] = {0x41, pid, 0x00, 0x00, 0x00, 0x01};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0xA0) {
    // Supported PIDs 0xA1-0xC0: 0xA6; no further pages.
    const uint8_t payload[] = {0x41, 0xA0, 0x04, 0x00, 0x00, 0x00};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x1F) {
    const uint16_t raw = uint16_t(engineHours * 3600.0);
    const uint8_t payload[] = {0x41, 0x1F, uint8_t(raw >> 8), uint8_t(raw)};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x2F) {
    const int raw = int(fuelLevel * 255.0 / 100.0);
    const uint8_t payload[] = {0x41, 0x2F, uint8_t(raw < 0 ? 0 : raw > 255 ? 255 : raw)};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x42) {
    const uint16_t raw = uint16_t(keyVoltage * 1000.0);
    const uint8_t payload[] = {0x41, 0x42, uint8_t(raw >> 8), uint8_t(raw)};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0xA6) {
    const uint32_t raw = uint32_t(odometerKm * 10.0);
    const uint8_t payload[] = {0x41, 0xA6, uint8_t(raw >> 24), uint8_t(raw >> 16),
                               uint8_t(raw >> 8), uint8_t(raw)};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x0C) {
    uint16_t raw = uint16_t(engineRpm * 4);
    const uint8_t payload[] = {0x41, 0x0C, uint8_t(raw >> 8), uint8_t(raw)};
    reply(payload, sizeof(payload));
  } else if (mode == 1 && pid == 0x0D) {
    const uint8_t payload[] = {0x41, 0x0D, uint8_t(vehicleSpeed)};
    reply(payload, sizeof(payload));
  } else if (mode == 9 && pid == 0) {
    const uint8_t payload[] = {0x49, 0, 0x40, 0, 0, 0};
    reply(payload, sizeof(payload));
  } else if (mode == 9 && pid == 2) {
    vinPayload[0] = 0x49;
    vinPayload[1] = 2;
    vinPayload[2] = 1;
    memcpy(vinPayload + 3, vin, 17);
    uint8_t data[8] = {0x10, sizeof(vinPayload)};
    memcpy(data + 2, vinPayload, 6);
    if (sendOBD(data, sizeof(data))) {
      vinOffset = 6;
      sequence = 1;
      waitingFlow = true;
      waitFrames = 0;
      transferAt = millis();
    }
  } else if (frame.identifier == 0x7E0) {
    const uint8_t payload[] = {0x7F, mode, uint8_t(mode == 1 || mode == 9 ? 0x12 : 0x11)};
    reply(payload, sizeof(payload));
  }
}

void processOBDII() {
  if (vinOffset && millis() - transferAt >= 1000) {
    DEBUG_PRINT("[OBD-II] VIN transfer timeout\n");
    vinOffset = 0;
  }
  CanFrame frame;
  for (uint16_t i = 0; i < 64 && ESP32Can.readFrame(frame, 0); ++i) {
    recordCanFrame(frame.identifier, frame.extd, frame.rtr);
    handleOBD(frame);
  }
  if (!vinOffset || waitingFlow || uint32_t(micros() - lastFrameAt) < separationUs) return;
  uint8_t data[8] = {};
  data[0] = 0x20 | sequence;
  size_t count = min(size_t(7), sizeof(vinPayload) - vinOffset);
  memcpy(data + 1, vinPayload + vinOffset, count);
  if (!sendOBD(data, sizeof(data))) { vinOffset = 0; return; }
  vinOffset += count;
  sequence = (sequence + 1) & 15;
  lastFrameAt = micros();
  transferAt = millis();
  if (vinOffset == sizeof(vinPayload)) vinOffset = 0;
  else if (!unlimitedBlock && --blockRemaining == 0) waitingFlow = true;
}
#endif
