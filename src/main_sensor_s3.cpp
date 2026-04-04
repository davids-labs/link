#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>

#include "link_protocol.h"

namespace {

constexpr int kProbeExcitePin = 4;
constexpr int kProbeSensePin = 5;
constexpr uint32_t kStatusIntervalMs = 15000;

NimBLEServer* gServer = nullptr;
NimBLECharacteristic* gFloodCharacteristic = nullptr;

linkproto::SensorReading gReading;
uint32_t gLastSampleMs = 0;
uint32_t gLastStatusMs = 0;
bool gStableWet = false;
bool gCandidateWet = false;
uint8_t gCandidateCount = 0;
uint8_t gOffHighCount = 0;
bool gFault = false;
bool gCentralConnected = false;
bool gBootSamplePublished = false;

void emitJson(const JsonDocument& doc) {
  serializeJson(doc, Serial);
  Serial.println();
}

void refreshCharacteristic() {
  if (!gFloodCharacteristic || !gReading.valid) {
    return;
  }

  String payload = linkproto::renderSensorPayload(gReading);
  gFloodCharacteristic->setValue(payload.c_str());
}

void emitStatus(const char* reason) {
  JsonDocument doc;
  doc["type"] = "status";
  doc["node"] = "S3";
  doc["reason"] = reason;
  doc["uptime_ms"] = millis();
  doc["connected"] = gCentralConnected;
  doc["probe_excite_pin"] = kProbeExcitePin;
  doc["probe_sense_pin"] = kProbeSensePin;
  doc["off_high_count"] = gOffHighCount;
  JsonObject sensor = doc["sensor"].to<JsonObject>();
  linkproto::fillSensorJson(sensor, gReading);
  emitJson(doc);
}

void publishReading(bool notify, const char* reason) {
  refreshCharacteristic();

  JsonDocument doc;
  doc["type"] = "sensor";
  doc["node"] = "S3";
  doc["reason"] = reason;
  doc["connected"] = gCentralConnected;
  JsonObject sensor = doc["sensor"].to<JsonObject>();
  linkproto::fillSensorJson(sensor, gReading);
  emitJson(doc);

  if (notify && gCentralConnected && gFloodCharacteristic) {
    gFloodCharacteristic->notify();
  }
}

bool sampleProbe(bool& invalid) {
  digitalWrite(kProbeExcitePin, HIGH);
  delay(linkproto::kSensorPulseMs);
  const bool wet = digitalRead(kProbeSensePin) == HIGH;
  digitalWrite(kProbeExcitePin, LOW);
  delay(1);

  const bool offHigh = digitalRead(kProbeSensePin) == HIGH;
  if (offHigh) {
    if (gOffHighCount < 255) {
      gOffHighCount++;
    }
  } else {
    gOffHighCount = 0;
  }

  invalid = gOffHighCount >= linkproto::kSensorDebounceSamples;
  return wet;
}

void sampleSensor() {
  if (millis() - gLastSampleMs < linkproto::kSensorSampleMs) {
    return;
  }

  gLastSampleMs = millis();

  bool invalid = false;
  bool wet = sampleProbe(invalid);
  bool changed = false;

  if (!gReading.valid) {
    gStableWet = wet;
    gCandidateWet = wet;
    gCandidateCount = linkproto::kSensorDebounceSamples;
    changed = true;
  } else {
    if (wet == gCandidateWet) {
      if (gCandidateCount < 255) {
        gCandidateCount++;
      }
    } else {
      gCandidateWet = wet;
      gCandidateCount = 1;
    }

    if (gCandidateCount >= linkproto::kSensorDebounceSamples && gCandidateWet != gStableWet) {
      gStableWet = gCandidateWet;
      changed = true;
    }
  }

  const bool faultChanged = invalid != gFault;
  gFault = invalid;

  if (!gReading.valid) {
    gReading.seq = 1;
  } else if (changed || faultChanged) {
    gReading.seq++;
  }

  gReading.valid = true;
  gReading.wet = gStableWet;
  gReading.fault = gFault;
  gReading.battery = 100;
  gReading.sampleMs = linkproto::kSensorSampleMs;
  gReading.updatedAtMs = millis();

  refreshCharacteristic();

  if (changed) {
    publishReading(true, gStableWet ? "wet" : "dry");
  } else if (faultChanged) {
    publishReading(true, gFault ? "fault" : "fault_clear");
  } else if (gReading.seq == 1 && !gBootSamplePublished) {
    gBootSamplePublished = true;
    publishReading(true, "boot_sample");
  }
}

class FloodServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    (void)server;
    (void)connInfo;
    gCentralConnected = true;
    emitStatus("client_connect");
  }

  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    (void)server;
    (void)connInfo;
    (void)reason;
    gCentralConnected = false;
    NimBLEDevice::startAdvertising();
    emitStatus("client_disconnect");
  }
};

FloodServerCallbacks gServerCallbacks;

void setupBle() {
  NimBLEDevice::init(linkproto::kBleDeviceName);
  NimBLEDevice::setPower(3);

  gServer = NimBLEDevice::createServer();
  gServer->setCallbacks(&gServerCallbacks);

  NimBLEService* service = gServer->createService(linkproto::kBleServiceUuid);
  gFloodCharacteristic = service->createCharacteristic(
      linkproto::kBleCharacteristicUuid,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  gFloodCharacteristic->setValue("{\"seq\":0,\"wet\":0,\"fault\":0,\"sample_ms\":1000}");
  service->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(linkproto::kBleServiceUuid);
  advertising->setName(linkproto::kBleDeviceName);
  advertising->start();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(kProbeExcitePin, OUTPUT);
  digitalWrite(kProbeExcitePin, LOW);
  pinMode(kProbeSensePin, INPUT_PULLDOWN);

  setupBle();
  emitStatus("boot");
}

void loop() {
  sampleSensor();

  if (millis() - gLastStatusMs >= kStatusIntervalMs) {
    gLastStatusMs = millis();
    emitStatus("heartbeat");
  }

  delay(10);
}
