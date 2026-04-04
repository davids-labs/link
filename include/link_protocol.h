#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

namespace linkproto {

inline constexpr char kBleServiceUuid[] = "9f6c1000-8f6b-4f9e-a12f-57b8f3c90000";
inline constexpr char kBleCharacteristicUuid[] = "9f6c1001-8f6b-4f9e-a12f-57b8f3c90000";
inline constexpr char kBleDevicePrefix[] = "LINK-FLOOD-S3";
inline constexpr char kBleDeviceName[] = "LINK-FLOOD-S3-01";

inline constexpr float kDefaultFreqMhz = 868.1f;
inline constexpr int kDefaultSf = 7;
inline constexpr float kDefaultBwKhz = 125.0f;
inline constexpr int kDefaultCr = 5;
inline constexpr int kDefaultTxPower = 14;

inline constexpr uint32_t kSensorSampleMs = 1000;
inline constexpr uint32_t kSensorPulseMs = 10;
inline constexpr uint8_t kSensorDebounceSamples = 3;

inline constexpr uint32_t kBlePollMs = 5000;
inline constexpr uint32_t kHeartbeatMs = 15000;
inline constexpr uint32_t kAckTimeoutMs = 1200;
inline constexpr uint8_t kAckAttempts = 2;
inline constexpr char kAckToken[] = "link-ack-v1";

inline constexpr uint16_t kHistoryBuckets = 1440;
inline constexpr size_t kEventCapacity = 80;

inline constexpr char kAccessPointSsid[] = "LINK-NODE-B";
inline constexpr char kAccessPointPassword[] = "linkflood";
inline constexpr uint32_t kStaConnectWindowMs = 15000;

struct MetricsSnapshot {
  uint32_t uptimeMs = 0;
  uint32_t loraPacketsRx = 0;
  uint32_t loraPacketsLost = 0;
  uint32_t bleConnectionTime = 0;
  uint32_t bleDisconnectionCount = 0;
  float loraSuccessRate = 0.0f;
  float bleStabilityPct = 0.0f;
};

struct AlertPreferences {
  int16_t rssiAlertThreshold = -100;
  bool webhookEnabled = false;
  char webhookUrl[256] = "";
  bool alertOnWet = true;
  bool alertOnFault = true;
};

struct SensorReading {
  uint32_t seq = 0;
  bool wet = false;
  bool fault = false;
  uint32_t sampleMs = kSensorSampleMs;
  uint32_t updatedAtMs = 0;
  uint8_t battery = 100;
  bool valid = false;
};

struct FloodPacket {
  uint32_t seq = 0;
  bool wet = false;
  bool changed = false;
  bool fault = false;
  bool bleConnected = false;
  uint32_t ageMs = 0;
  int bleRssi = 0;
  uint32_t uptimeMs = 0;
  uint8_t probeBattery = 100;
  bool valid = false;
};

inline void fillSensorJson(JsonObject obj, const SensorReading& reading) {
  obj["seq"] = reading.seq;
  obj["wet"] = reading.wet ? 1 : 0;
  obj["fault"] = reading.fault ? 1 : 0;
  obj["sample_ms"] = reading.sampleMs;
  obj["battery"] = reading.battery;
}

inline void fillFloodJson(JsonObject obj, const FloodPacket& packet) {
  obj["type"] = "flood";
  obj["seq"] = packet.seq;
  obj["wet"] = packet.wet ? 1 : 0;
  obj["changed"] = packet.changed ? 1 : 0;
  obj["fault"] = packet.fault ? 1 : 0;
  obj["ble"] = packet.bleConnected ? 1 : 0;
  obj["age_ms"] = packet.ageMs;
  obj["rssi"] = packet.bleRssi;
  obj["uptime_ms"] = packet.uptimeMs;
  obj["battery"] = packet.probeBattery;
}

inline String renderSensorPayload(const SensorReading& reading) {
  JsonDocument doc;
  fillSensorJson(doc.to<JsonObject>(), reading);
  String payload;
  serializeJson(doc, payload);
  return payload;
}

inline String renderFloodPayload(const FloodPacket& packet) {
  JsonDocument doc;
  fillFloodJson(doc.to<JsonObject>(), packet);
  String payload;
  serializeJson(doc, payload);
  return payload;
}

inline bool parseSensorPayload(const String& payload, SensorReading& out) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload);
  if (err) {
    return false;
  }

  out.seq = doc["seq"] | 0;
  out.wet = (doc["wet"] | 0) == 1;
  out.fault = (doc["fault"] | 0) == 1;
  out.sampleMs = doc["sample_ms"] | kSensorSampleMs;
  out.battery = doc["battery"] | 100;
  out.updatedAtMs = millis();
  out.valid = true;
  return true;
}

inline bool parseFloodPayload(const String& payload, FloodPacket& out) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload);
  if (err) {
    return false;
  }

  const char* type = doc["type"] | "";
  if (strcmp(type, "flood") != 0) {
    return false;
  }

  out.seq = doc["seq"] | 0;
  out.wet = (doc["wet"] | 0) == 1;
  out.changed = (doc["changed"] | 0) == 1;
  out.fault = (doc["fault"] | 0) == 1;
  out.bleConnected = (doc["ble"] | 0) == 1;
  out.ageMs = doc["age_ms"] | 0;
  out.bleRssi = doc["rssi"] | 0;
  out.uptimeMs = doc["uptime_ms"] | 0;
  out.probeBattery = doc["battery"] | 100;
  out.valid = true;
  return true;
}

inline const char* wetLabel(bool wet) {
  return wet ? "wet" : "dry";
}

}  // namespace linkproto
