#include <Arduino.h>
#include <NimBLEDevice.h>

#include <ESP32-TWAI-CAN.hpp>

// Define pins for SN65HVD230 CAN transceiver
#define CAN_TX 5
#define CAN_RX 4

// BLE Service and Characteristic UUIDs (Nordic UART-style)
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_CHAR_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // notify: esp32 -> phone
#define RX_CHAR_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // write: phone -> esp32
#define BLE_PREFIX "ECUEMU"

// J1939 PGNs
#define PGN_EEC1 61444   // Electronic Engine Controller 1 (engine RPM)
#define PGN_CCVS1 65265  // Cruise Control / Vehicle Speed
#define PGN_VI 65260     // Vehicle Identification (VIN)

// J1939 29-bit IDs: priority 6, SA = 0x00 (engine)
#define ID_EEC1 0x18F00400
#define ID_CCVS1 0x18FEF100
#define ID_VI 0x18FEEC00

// Broadcast period for periodic PGNs
#define BROADCAST_INTERVAL_MS 100
#define VIN_INTERVAL_MS 1000

NimBLEServer* pServer = NULL;
NimBLECharacteristic* txChar = NULL;  // notify: esp32 -> phone
bool deviceConnected = false;
bool oldDeviceConnected = false;

// Emulation state
float engineRpm = 800.0;   // idle
float vehicleSpeed = 0.0;  // km/h
char vin[18] = "1XPWD40X1ED215307";
bool vinDirty = true;

unsigned long lastBroadcast = 0;
unsigned long lastVinSend = 0;

void notifyPhone(const char* msg) {
  if (deviceConnected && txChar != NULL) {
    txChar->setValue((uint8_t*)msg, strlen(msg));
    txChar->notify();
  }
}

void sendJ1939(uint32_t id, const uint8_t* data, uint8_t len) {
  CanFrame frame = {0};
  frame.identifier = id;
  frame.extd = 1;
  frame.data_length_code = len > 8 ? 8 : len;
  memcpy(frame.data, data, frame.data_length_code);

  if (!ESP32Can.writeFrame(frame)) {
    log_e("Failed to send J1939 frame ID: 0x%08X", id);
  }
}

void broadcastEEC1() {
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  // Actual engine speed: bytes 3-4 (0-idx), 0.125 rpm/bit, little endian
  uint16_t raw = (uint16_t)(engineRpm / 0.125f);
  d[3] = raw & 0xFF;
  d[4] = (raw >> 8) & 0xFF;
  sendJ1939(ID_EEC1, d, 8);
}

void broadcastCCVS1() {
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  // Wheel-based vehicle speed: bytes 1-2, 1/256 km/h per bit, little endian
  uint16_t raw = (uint16_t)(vehicleSpeed * 256.0f);
  d[1] = raw & 0xFF;
  d[2] = (raw >> 8) & 0xFF;
  // Ignition switch (byte 4, bits 0-1): 0b01 = on
  d[4] = 0x01;
  sendJ1939(ID_CCVS1, d, 8);
}

void broadcastVIN() {
  // J1939 VI PGN: VIN as ASCII, '*' delimited, up to 200 bytes over TP.
  // For a simple single-frame emulator we send as much as fits and
  // pad with 0xFF.
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  d[0] = '*';
  strncpy((char*)&d[1], vin, 7);
  sendJ1939(ID_VI, d, 8);
  log_d("VIN broadcast: %s", vin);
}

void handleCommand(std::string cmd) {
  // Trim whitespace/newlines
  while (!cmd.empty() && (cmd.back() == '\n' || cmd.back() == '\r' ||
                          cmd.back() == ' ')) {
    cmd.pop_back();
  }
  if (cmd.empty()) return;

  log_d("BLE cmd: %s", cmd.c_str());
  char buf[48];

  if (cmd.rfind("RPM:", 0) == 0) {
    float v = atof(cmd.c_str() + 4);
    if (v < 0.0f) v = 0.0f;
    if (v > 8000.0f) v = 8000.0f;
    engineRpm = v;
    snprintf(buf, sizeof(buf), "OK RPM=%.0f", engineRpm);
    notifyPhone(buf);
  } else if (cmd.rfind("SPD:", 0) == 0) {
    float v = atof(cmd.c_str() + 4);
    if (v < 0.0f) v = 0.0f;
    if (v > 250.0f) v = 250.0f;
    vehicleSpeed = v;
    snprintf(buf, sizeof(buf), "OK SPD=%.1f", vehicleSpeed);
    notifyPhone(buf);
  } else if (cmd.rfind("VIN:", 0) == 0) {
    size_t n = cmd.length() - 4;
    if (n > 17) n = 17;
    memcpy(vin, cmd.c_str() + 4, n);
    vin[n] = '\0';
    vinDirty = true;
    snprintf(buf, sizeof(buf), "OK VIN=%s", vin);
    notifyPhone(buf);
  } else if (cmd == "STOP") {
    engineRpm = 0.0f;
    vehicleSpeed = 0.0f;
    notifyPhone("OK STOP");
  } else if (cmd == "STATUS") {
    snprintf(buf, sizeof(buf), "RPM=%.0f SPD=%.1f VIN=%s", engineRpm,
             vehicleSpeed, vin);
    notifyPhone(buf);
  } else {
    notifyPhone("ERR unknown cmd (RPM: / SPD: / VIN: / STOP / STATUS)");
  }
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) {
    deviceConnected = true;
    log_i("BLE device connected");
  }

  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo,
                    int reason) {
    deviceConnected = false;
    log_i("BLE device disconnected, reason: %d", reason);
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pCharacteristic,
               NimBLEConnInfo& connInfo) {
    handleCommand(pCharacteristic->getValue());
  }
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  log_i("\n\n=== Starting ESP32 BLE CAN Emulator ===");

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  char devName[20];
  sprintf(devName, "%s-%02X%02X", BLE_PREFIX, mac[4], mac[5]);
  log_i("BLE Device Name: %s", devName);
  log_i("BLE Address: %02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2],
        mac[3], mac[4], mac[5]);

  NimBLEDevice::init(devName);
  yield();
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(247);

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  yield();

  NimBLEService* pService = pServer->createService(SERVICE_UUID);

  NimBLECharacteristic* rx =
      pService->createCharacteristic(RX_CHAR_UUID,
                                     NIMBLE_PROPERTY::WRITE |
                                         NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new RxCallbacks());

  txChar =
      pService->createCharacteristic(TX_CHAR_UUID, NIMBLE_PROPERTY::NOTIFY);

  pService->start();

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  yield();
  NimBLEAdvertisementData advData;
  advData.setName(devName);
  advData.setCompleteServices(NimBLEUUID(SERVICE_UUID));
  pAdvertising->setAdvertisementData(advData);
  yield();
  pAdvertising->start();
  log_i("BLE Advertising started");

  if (ESP32Can.begin(TWAI_SPEED_250KBPS, CAN_TX, CAN_RX)) {
    log_i("CAN bus started at 250 kbps");
  } else {
    log_e("CAN bus failed!");
  }
}

void loop() {
  // Handle disconnection/re-advertising
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    log_i("Restart advertising");
  }
  oldDeviceConnected = deviceConnected;

  unsigned long now = millis();
  if (now - lastBroadcast >= BROADCAST_INTERVAL_MS) {
    lastBroadcast = now;
    broadcastEEC1();
    broadcastCCVS1();
  }
  if (vinDirty || now - lastVinSend >= VIN_INTERVAL_MS) {
    lastVinSend = now;
    vinDirty = false;
    broadcastVIN();
  }
  delay(10);
}
