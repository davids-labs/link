#include <Arduino.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <heltec_unofficial.h>

#include "link_protocol.h"

namespace {

static float gFreqMhz = linkproto::kDefaultFreqMhz;
static int gSf = linkproto::kDefaultSf;
static float gBwKhz = linkproto::kDefaultBwKhz;
static int gCr = linkproto::kDefaultCr;
static int gTxPower = linkproto::kDefaultTxPower;

struct HistoryBucket {
  bool valid = false;
  uint32_t minuteIndex = 0;
  uint8_t wet = 0;
  uint8_t fault = 0;
  uint8_t bleConnected = 0;
  int16_t loraRssi = 0;
  int16_t bleRssi = 0;
};

struct EventEntry {
  uint32_t id = 0;
  uint32_t ms = 0;
  char level[8] = "";
  char topic[24] = "";
  char detail[128] = "";
};

struct NetworkInfo {
  char mode[8] = "init";
  char ssid[33] = "";
  char ip[24] = "0.0.0.0";
  char apSsid[33] = "";
  bool staSaved = false;
  char lastError[48] = "";
};

struct LiveState {
  bool hasPacket = false;
  linkproto::FloodPacket packet;
  int16_t loraRssi = 0;
  float loraSnr = 0.0f;
  uint32_t lastRxMs = 0;
  uint32_t rxCount = 0;
  uint32_t ackCount = 0;
  uint32_t ackFailCount = 0;
};

WebServer gServer(80);
Preferences gPrefs;
SemaphoreHandle_t gStateMutex = nullptr;
TaskHandle_t gLoRaTaskHandle = nullptr;

HistoryBucket gHistory[linkproto::kHistoryBuckets];
EventEntry gEvents[linkproto::kEventCapacity];
size_t gEventWriteIndex = 0;
size_t gEventCount = 0;
uint32_t gNextEventId = 1;

linkproto::MetricsSnapshot gMetrics;
linkproto::AlertPreferences gAlertPrefs;
uint32_t gLoraPacketsExpected = 0;
uint32_t gLastMetricsUpdateMs = 0;
uint32_t gBootTimeMs = 0;

LiveState gLiveState;
NetworkInfo gNetworkInfo;
bool gNetworkReconnectRequested = false;
String gLine;
static constexpr const char* kDashboardApiKey = "linkadmin";
static constexpr const char* kDefaultStaSsid = "zfold5";
static constexpr const char* kDefaultStaPassword = "tomriddle";

const char* kFallbackHtml =
    "<!doctype html><html><body style='font-family:Trebuchet MS,sans-serif;padding:24px;background:#f4f0e6;'>"
    "<h1>LINK Flood Monitor</h1><p>The dashboard assets were not found on LittleFS.</p>"
    "<p>Upload the filesystem image for <code>env:node_b</code> to load the full dashboard.</p></body></html>";

void lockState() {
  if (gStateMutex) {
    xSemaphoreTake(gStateMutex, portMAX_DELAY);
  }
}

void unlockState() {
  if (gStateMutex) {
    xSemaphoreGive(gStateMutex);
  }
}

void emitJson(const JsonDocument& doc) {
  serializeJson(doc, Serial);
  Serial.println();
}

void copyText(char* dst, size_t size, const char* src) {
  if (!src) {
    src = "";
  }
  snprintf(dst, size, "%s", src);
}

void copyText(char* dst, size_t size, const String& src) {
  snprintf(dst, size, "%s", src.c_str());
}

void appendEvent(const char* level, const char* topic, const String& detail) {
  EventEntry entry;
  entry.ms = millis();
  copyText(entry.level, sizeof(entry.level), level);
  copyText(entry.topic, sizeof(entry.topic), topic);
  copyText(entry.detail, sizeof(entry.detail), detail);

  lockState();
  entry.id = gNextEventId++;
  gEvents[gEventWriteIndex] = entry;
  gEventWriteIndex = (gEventWriteIndex + 1) % linkproto::kEventCapacity;
  if (gEventCount < linkproto::kEventCapacity) {
    gEventCount++;
  }
  unlockState();

  JsonDocument doc;
  doc["type"] = "event";
  doc["node"] = "B";
  doc["level"] = level;
  doc["topic"] = topic;
  doc["detail"] = detail;
  doc["uptime_ms"] = entry.ms;
  emitJson(doc);
}

void emitStatus(const char* reason) {
  LiveState liveCopy;
  NetworkInfo networkCopy;

  lockState();
  liveCopy = gLiveState;
  networkCopy = gNetworkInfo;
  unlockState();

  JsonDocument doc;
  doc["type"] = "status";
  doc["node"] = "B";
  doc["reason"] = reason;
  doc["uptime_ms"] = millis();
  JsonObject network = doc["network"].to<JsonObject>();
  network["mode"] = networkCopy.mode;
  network["ssid"] = networkCopy.ssid;
  network["ip"] = networkCopy.ip;
  network["ap_ssid"] = networkCopy.apSsid;
  network["sta_saved"] = networkCopy.staSaved;
  network["last_error"] = networkCopy.lastError;
  JsonObject live = doc["live"].to<JsonObject>();
  live["has_packet"] = liveCopy.hasPacket;
  live["rx_count"] = liveCopy.rxCount;
  live["ack_count"] = liveCopy.ackCount;
  live["ack_fail_count"] = liveCopy.ackFailCount;
  live["last_rx_ms"] = liveCopy.lastRxMs;
  live["lora_rssi"] = liveCopy.loraRssi;
  live["lora_snr"] = liveCopy.loraSnr;
  JsonObject payload = live["payload"].to<JsonObject>();
  linkproto::fillFloodJson(payload, liveCopy.packet);
  emitJson(doc);
}

bool applyRadioConfig() {
  int state = radio.setFrequency(gFreqMhz);
  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }
  state = radio.setSpreadingFactor(gSf);
  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }
  state = radio.setBandwidth(gBwKhz);
  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }
  state = radio.setCodingRate(gCr);
  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }
  state = radio.setOutputPower(gTxPower);
  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }
  return true;
}

void setNetworkInfo(const char* mode, const String& ssid, const String& ip, bool staSaved, const String& lastError) {
  lockState();
  copyText(gNetworkInfo.mode, sizeof(gNetworkInfo.mode), mode);
  copyText(gNetworkInfo.ssid, sizeof(gNetworkInfo.ssid), ssid);
  copyText(gNetworkInfo.ip, sizeof(gNetworkInfo.ip), ip);
  copyText(gNetworkInfo.apSsid, sizeof(gNetworkInfo.apSsid), linkproto::kAccessPointSsid);
  gNetworkInfo.staSaved = staSaved;
  copyText(gNetworkInfo.lastError, sizeof(gNetworkInfo.lastError), lastError);
  unlockState();
}

bool loadStaCredentials(String& ssid, String& password) {
  gPrefs.begin("network", true);
  ssid = gPrefs.getString("ssid", "");
  password = gPrefs.getString("password", "");
  gPrefs.end();
  return ssid.length() > 0;
}

void saveStaCredentials(const String& ssid, const String& password) {
  gPrefs.begin("network", false);
  gPrefs.putString("ssid", ssid);
  gPrefs.putString("password", password);
  gPrefs.end();
}

void clearStaCredentials() {
  gPrefs.begin("network", false);
  gPrefs.remove("ssid");
  gPrefs.remove("password");
  gPrefs.end();
}

void startAccessPoint(const String& reason, bool staSaved) {
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  const bool ok = WiFi.softAP(linkproto::kAccessPointSsid, linkproto::kAccessPointPassword);
  if (!ok) {
    setNetworkInfo("fail", linkproto::kAccessPointSsid, "0.0.0.0", staSaved, "ap_start_failed");
    appendEvent("warn", "network", "SoftAP start failed");
    return;
  }
  setNetworkInfo("ap", linkproto::kAccessPointSsid, WiFi.softAPIP().toString(), staSaved, reason);
  appendEvent("warn", "network", String("SoftAP active on ") + WiFi.softAPIP().toString());
}

bool isAuthorizedMutation() {
  const String headerKey = gServer.header("X-Api-Key");
  return headerKey.equals(kDashboardApiKey);
}

bool connectStation(const String& ssid, const String& password, bool staSaved) {
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(linkproto::kAccessPointSsid, linkproto::kAccessPointPassword);
  WiFi.begin(ssid.c_str(), password.c_str());

  const uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < linkproto::kStaConnectWindowMs) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    setNetworkInfo("sta+ap", ssid, WiFi.localIP().toString(), staSaved, "");
    appendEvent("info", "network", String("Connected to Wi-Fi ") + ssid + " (hotspot still active)");
    return true;
  }

  setNetworkInfo("fail", ssid, "0.0.0.0", staSaved, "sta_connect_timeout");
  appendEvent("warn", "network", String("Wi-Fi timeout for ") + ssid + ", falling back to AP");
  return false;
}

void connectNetworkFromPrefs() {
  String ssid;
  String password;
  const bool haveCredentials = loadStaCredentials(ssid, password);
  if (haveCredentials && connectStation(ssid, password, true)) {
    return;
  }

  if (!haveCredentials) {
    ssid = kDefaultStaSsid;
    password = kDefaultStaPassword;
    if (connectStation(ssid, password, false)) {
      appendEvent("info", "network", String("Connected with default Wi-Fi profile ") + ssid);
      return;
    }
  }

  startAccessPoint(haveCredentials ? "ap_fallback" : "no_saved_credentials", haveCredentials);
}

void updateHistory(const linkproto::FloodPacket& packet, int loraRssi) {
  const uint32_t minuteIndex = millis() / 60000;
  const size_t slot = minuteIndex % linkproto::kHistoryBuckets;

  lockState();
  HistoryBucket& bucket = gHistory[slot];
  bucket.valid = true;
  bucket.minuteIndex = minuteIndex;
  bucket.wet = packet.wet ? 1 : 0;
  bucket.fault = packet.fault ? 1 : 0;
  bucket.bleConnected = packet.bleConnected ? 1 : 0;
  bucket.loraRssi = loraRssi;
  bucket.bleRssi = packet.bleRssi;
  unlockState();
}

bool sendAck(const linkproto::FloodPacket& packet, uint32_t seq) {
  NetworkInfo networkCopy;
  LiveState liveCopy;
  lockState();
  networkCopy = gNetworkInfo;
  liveCopy = gLiveState;
  unlockState();

  JsonDocument ack;
  ack["type"] = "ack";
  ack["seq"] = seq;
  ack["token"] = linkproto::kAckToken;
  JsonObject nodeB = ack["node_b"].to<JsonObject>();
  nodeB["uptime_ms"] = millis();
  nodeB["network_mode"] = networkCopy.mode;
  nodeB["network_ip"] = networkCopy.ip;
  nodeB["rx_count"] = liveCopy.rxCount + 1;
  nodeB["ack_count"] = liveCopy.ackCount + 1;
  nodeB["ack_fail_count"] = liveCopy.ackFailCount;
  nodeB["lora_rssi"] = static_cast<int>(radio.getRSSI());
  nodeB["lora_snr"] = radio.getSNR();
  nodeB["wet"] = packet.wet ? 1 : 0;
  nodeB["fault"] = packet.fault ? 1 : 0;
  nodeB["ble"] = packet.bleConnected ? 1 : 0;
  nodeB["ble_rssi"] = packet.bleRssi;

  String payload;
  serializeJson(ack, payload);
  return radio.transmit(payload) == RADIOLIB_ERR_NONE;
}

void emitPacketMirror(const linkproto::FloodPacket& packet, int loraRssi, float loraSnr, bool ackOk) {
  JsonDocument doc;
  doc["type"] = "packet";
  doc["node"] = "B";
  doc["ack_ok"] = ackOk;
  doc["lora_rssi"] = loraRssi;
  doc["lora_snr"] = loraSnr;
  doc["uptime_ms"] = millis();
  JsonObject payload = doc["payload"].to<JsonObject>();
  linkproto::fillFloodJson(payload, packet);
  emitJson(doc);
}

void postWebhookAlert(const char* event, bool wet, bool fault) {
  if (!gAlertPrefs.webhookEnabled || strlen(gAlertPrefs.webhookUrl) == 0) {
    return;
  }

  if (!wet && !fault) {
    return;
  }

  // Non-blocking webhook POST in background
  // Format: POST /webhook?event=flood_wet&node_a_rssi=-95&probe_battery=87
  JsonDocument doc;
  doc["event"] = event;
  doc["wet"] = wet ? 1 : 0;
  doc["fault"] = fault ? 1 : 0;
  doc["probe_battery"] = gLiveState.packet.probeBattery;
  doc["lora_rssi"] = gLiveState.loraRssi;
  doc["timestamp_ms"] = millis();

  String payload;
  serializeJson(doc, payload);

  appendEvent("info", "webhook", payload);
}

void updateMetrics() {
  const uint32_t nowMs = millis();
  if (nowMs - gLastMetricsUpdateMs < 60000) {
    return;  // Update metrics every ~60 seconds
  }

  gLastMetricsUpdateMs = nowMs;
  gMetrics.uptimeMs = nowMs - gBootTimeMs;
  gMetrics.loraPacketsRx = gLiveState.rxCount;
  
  if (gLiveState.rxCount + gLiveState.ackFailCount > 0) {
    gMetrics.loraSuccessRate = (100.0f * gLiveState.rxCount) / (gLiveState.rxCount + gLiveState.ackFailCount);
  } else {
    gMetrics.loraSuccessRate = 100.0f;
  }
}

void processLoRaPayload(const String& rawPayload) {
  linkproto::FloodPacket packet;
  if (!linkproto::parseFloodPayload(rawPayload, packet)) {
    appendEvent("warn", "parse", "Invalid LoRa flood payload");

    JsonDocument doc;
    doc["type"] = "rx_error";
    doc["node"] = "B";
    doc["raw"] = rawPayload;
    emitJson(doc);
    return;
  }

  const int loraRssi = static_cast<int>(radio.getRSSI());
  const float loraSnr = radio.getSNR();
  const bool ackOk = sendAck(packet, packet.seq);

  lockState();
  gLiveState.hasPacket = true;
  gLiveState.packet = packet;
  gLiveState.loraRssi = loraRssi;
  gLiveState.loraSnr = loraSnr;
  gLiveState.lastRxMs = millis();
  gLiveState.rxCount++;
  if (ackOk) {
    gLiveState.ackCount++;
  } else {
    gLiveState.ackFailCount++;
  }
  unlockState();

  updateHistory(packet, loraRssi);

  // Check alert thresholds
  if (gAlertPrefs.alertOnWet && packet.wet) {
    postWebhookAlert("flood_wet", true, false);
  }
  if (gAlertPrefs.alertOnFault && packet.fault) {
    postWebhookAlert("probe_fault", false, true);
  }
  if (loraRssi < gAlertPrefs.rssiAlertThreshold) {
    appendEvent("warn", "rssi", String("LoRa signal weak: ") + String(loraRssi) + " dBm");
  }

  String detail = String("Node A reports ") + linkproto::wetLabel(packet.wet);
  if (packet.fault) {
    detail += " with probe fault";
  }
  if (!packet.bleConnected) {
    detail += " and BLE offline";
  }
  appendEvent(packet.wet ? "warn" : "info", "flood", detail);
  emitPacketMirror(packet, loraRssi, loraSnr, ackOk);
}

void loraTask(void* parameter) {
  (void)parameter;
  for (;;) {
    String rx;
    int state = radio.receive(rx);
    if (state == RADIOLIB_ERR_NONE) {
      processLoRaPayload(rx);
    } else {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

void sendJsonResponse(const JsonDocument& doc) {
  String body;
  serializeJson(doc, body);
  gServer.send(200, "application/json", body);
}

void handleIndex() {
  gServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  gServer.sendHeader("Pragma", "no-cache");
  gServer.sendHeader("Expires", "0");
  if (!LittleFS.exists("/index.html")) {
    gServer.send(503, "text/html", kFallbackHtml);
    return;
  }

  File file = LittleFS.open("/index.html", "r");
  gServer.streamFile(file, "text/html");
  file.close();
}

void handleState() {
  LiveState liveCopy;
  NetworkInfo networkCopy;

  lockState();
  liveCopy = gLiveState;
  networkCopy = gNetworkInfo;
  unlockState();

  updateMetrics();

  const uint32_t nowMs = millis();
  const uint32_t lastRxAgeMs = liveCopy.hasPacket ? nowMs - liveCopy.lastRxMs : 0;

  JsonDocument doc;
  doc["uptime_ms"] = nowMs;
  doc["last_updated_ms"] = nowMs;
  JsonObject flood = doc["flood"].to<JsonObject>();
  flood["wet"] = liveCopy.hasPacket ? (liveCopy.packet.wet ? 1 : 0) : 0;
  flood["fault"] = liveCopy.hasPacket ? (liveCopy.packet.fault ? 1 : 0) : 0;
  flood["seq"] = liveCopy.packet.seq;
  flood["state"] = liveCopy.hasPacket ? linkproto::wetLabel(liveCopy.packet.wet) : "waiting";
  flood["age_ms"] = liveCopy.hasPacket ? liveCopy.packet.ageMs : 0;
  flood["probe_battery"] = liveCopy.hasPacket ? liveCopy.packet.probeBattery : 0;

  JsonObject links = doc["links"].to<JsonObject>();
  JsonObject nodeA = links["node_a"].to<JsonObject>();
  nodeA["healthy"] = liveCopy.hasPacket && lastRxAgeMs < (linkproto::kHeartbeatMs * 2);
  nodeA["last_rx_ago_ms"] = lastRxAgeMs;
  nodeA["rx_count"] = liveCopy.rxCount;
  nodeA["ack_count"] = liveCopy.ackCount;
  nodeA["ack_fail_count"] = liveCopy.ackFailCount;
  nodeA["lora_rssi"] = liveCopy.loraRssi;
  nodeA["lora_snr"] = liveCopy.loraSnr;

  JsonObject sensor = links["sensor_ble"].to<JsonObject>();
  sensor["connected"] = liveCopy.hasPacket ? (liveCopy.packet.bleConnected ? 1 : 0) : 0;
  sensor["rssi"] = liveCopy.hasPacket ? liveCopy.packet.bleRssi : 0;
  sensor["fault"] = liveCopy.hasPacket ? (liveCopy.packet.fault ? 1 : 0) : 0;
  sensor["age_ms"] = liveCopy.hasPacket ? liveCopy.packet.ageMs : 0;

  JsonObject network = doc["network"].to<JsonObject>();
  network["mode"] = networkCopy.mode;
  network["ssid"] = networkCopy.ssid;
  network["ip"] = networkCopy.ip;
  network["ap_ssid"] = networkCopy.apSsid;
  network["sta_saved"] = networkCopy.staSaved;
  network["last_error"] = networkCopy.lastError;

  JsonObject metrics = doc["metrics"].to<JsonObject>();
  metrics["uptime_hours"] = gMetrics.uptimeMs / 3600000.0f;
  metrics["lora_success_rate"] = gMetrics.loraSuccessRate;
  metrics["rssi_alert_threshold"] = gAlertPrefs.rssiAlertThreshold;

  sendJsonResponse(doc);
}

void handleHistory() {
  const uint32_t currentMinute = millis() / 60000;

  gServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  gServer.send(200, "application/json", "");
  gServer.sendContent("{\"current_minute\":");
  gServer.sendContent(String(currentMinute));
  gServer.sendContent(",\"points\":[");

  bool first = true;
  const uint32_t oldestMinute = currentMinute >= (linkproto::kHistoryBuckets - 1)
                                    ? currentMinute - (linkproto::kHistoryBuckets - 1)
                                    : 0;

  for (uint32_t minute = oldestMinute; minute <= currentMinute; ++minute) {
    HistoryBucket bucket;
    lockState();
    bucket = gHistory[minute % linkproto::kHistoryBuckets];
    unlockState();

    if (!bucket.valid || bucket.minuteIndex != minute) {
      continue;
    }

    if (!first) {
      gServer.sendContent(",");
    }
    first = false;

    const int32_t offset = static_cast<int32_t>(minute) - static_cast<int32_t>(currentMinute);
    String chunk = "[";
    chunk += String(offset);
    chunk += ",";
    chunk += String(bucket.wet);
    chunk += ",";
    chunk += String(bucket.loraRssi);
    chunk += ",";
    chunk += String(bucket.bleRssi);
    chunk += ",";
    chunk += String(bucket.bleConnected);
    chunk += ",";
    chunk += String(bucket.fault);
    chunk += "]";
    gServer.sendContent(chunk);
  }

  gServer.sendContent("]}");
}

void handleEvents() {
  JsonDocument doc;
  JsonArray events = doc["events"].to<JsonArray>();

  lockState();
  const size_t start = (gEventCount == linkproto::kEventCapacity) ? gEventWriteIndex : 0;
  for (size_t i = 0; i < gEventCount; ++i) {
    const size_t idx = (start + i) % linkproto::kEventCapacity;
    const EventEntry& entry = gEvents[idx];
    JsonObject obj = events.add<JsonObject>();
    obj["id"] = entry.id;
    obj["ms"] = entry.ms;
    obj["level"] = entry.level;
    obj["topic"] = entry.topic;
    obj["detail"] = entry.detail;
  }
  unlockState();

  sendJsonResponse(doc);
}

void handleNetworkGet() {
  NetworkInfo networkCopy;
  lockState();
  networkCopy = gNetworkInfo;
  unlockState();

  JsonDocument doc;
  doc["mode"] = networkCopy.mode;
  doc["ssid"] = networkCopy.ssid;
  doc["ip"] = networkCopy.ip;
  doc["ap_ssid"] = networkCopy.apSsid;
  doc["sta_saved"] = networkCopy.staSaved;
  doc["last_error"] = networkCopy.lastError;
  sendJsonResponse(doc);
}

void handleNetworkPost() {
  if (!isAuthorizedMutation()) {
    gServer.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
    return;
  }

  JsonDocument body;
  if (deserializeJson(body, gServer.arg("plain"))) {
    gServer.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }

  const String ssid = body["ssid"] | "";
  const String password = body["password"] | "";

  if (ssid.length() == 0) {
    clearStaCredentials();
    appendEvent("info", "network", "Cleared saved Wi-Fi credentials");
  } else {
    saveStaCredentials(ssid, password);
    appendEvent("info", "network", String("Saved Wi-Fi settings for ") + ssid);
  }

  gNetworkReconnectRequested = true;

  JsonDocument doc;
  doc["ok"] = true;
  doc["saved"] = ssid.length() > 0;
  sendJsonResponse(doc);
}

void handleSettingsGet() {
  JsonDocument doc;
  doc["rssi_threshold"] = gAlertPrefs.rssiAlertThreshold;
  doc["webhook_enabled"] = gAlertPrefs.webhookEnabled;
  doc["webhook_url"] = gAlertPrefs.webhookUrl;
  doc["alert_on_wet"] = gAlertPrefs.alertOnWet;
  doc["alert_on_fault"] = gAlertPrefs.alertOnFault;
  sendJsonResponse(doc);
}

void handleSettingsPost() {
  if (!isAuthorizedMutation()) {
    gServer.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
    return;
  }

  JsonDocument body;
  if (deserializeJson(body, gServer.arg("plain"))) {
    gServer.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }

  if (body.containsKey("rssi_threshold")) {
    gAlertPrefs.rssiAlertThreshold = body["rssi_threshold"] | -100;
  }
  if (body.containsKey("webhook_enabled")) {
    gAlertPrefs.webhookEnabled = body["webhook_enabled"] | false;
  }
  if (body.containsKey("webhook_url")) {
    const String url = body["webhook_url"] | "";
    copyText(gAlertPrefs.webhookUrl, sizeof(gAlertPrefs.webhookUrl), url.c_str());
  }
  if (body.containsKey("alert_on_wet")) {
    gAlertPrefs.alertOnWet = body["alert_on_wet"] | true;
  }
  if (body.containsKey("alert_on_fault")) {
    gAlertPrefs.alertOnFault = body["alert_on_fault"] | true;
  }

  if (gPrefs.begin("alerts", false)) {
    gPrefs.putInt("rssi_thresh", gAlertPrefs.rssiAlertThreshold);
    gPrefs.putBool("webhook_en", gAlertPrefs.webhookEnabled);
    gPrefs.putString("webhook_url", gAlertPrefs.webhookUrl);
    gPrefs.putBool("alert_wet", gAlertPrefs.alertOnWet);
    gPrefs.putBool("alert_fault", gAlertPrefs.alertOnFault);
    gPrefs.end();
    appendEvent("info", "settings", "Alert preferences saved");
  }

  JsonDocument doc;
  doc["ok"] = true;
  doc["message"] = "Settings saved";
  sendJsonResponse(doc);
}

void handleExport() {
  if (!isAuthorizedMutation()) {
    gServer.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
    return;
  }

  const int days = gServer.arg("days").toInt();
  const uint32_t ageMs = max(1, days) * 24 * 60 * 60 * 1000;
  const uint32_t nowMs = millis();

  gServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  gServer.send(200, "application/json", "");
  gServer.sendContent("{\"events\":[");

  bool first = true;
  lockState();
  const size_t start = (gEventCount == linkproto::kEventCapacity) ? gEventWriteIndex : 0;
  for (size_t i = 0; i < gEventCount; ++i) {
    const size_t idx = (start + i) % linkproto::kEventCapacity;
    const EventEntry& entry = gEvents[idx];

    if (nowMs - entry.ms > ageMs) {
      continue;
    }

    if (!first) {
      gServer.sendContent(",");
    }
    first = false;

    String chunk = "{\"id\":";
    chunk += String(entry.id);
    chunk += ",\"ms\":";
    chunk += String(entry.ms);
    chunk += ",\"level\":\"";
    chunk += entry.level;
    chunk += "\",\"topic\":\"";
    chunk += entry.topic;
    chunk += "\",\"detail\":\"";
    chunk += entry.detail;
    chunk += "\"}";
    gServer.sendContent(chunk);
  }
  unlockState();

  gServer.sendContent("]}");
}

const char* contentTypeForPath(const String& path) {
  if (path.endsWith(".html")) return "text/html";
  if (path.endsWith(".css")) return "text/css";
  if (path.endsWith(".js")) return "application/javascript";
  if (path.endsWith(".svg")) return "image/svg+xml";
  if (path.endsWith(".png")) return "image/png";
  if (path.endsWith(".jpg") || path.endsWith(".jpeg")) return "image/jpeg";
  if (path.endsWith(".ico")) return "image/x-icon";
  return "application/octet-stream";
}

bool tryServeStaticAsset(const String& uri) {
  String path = uri;
  if (path.length() == 0 || path == "/") {
    return false;
  }

  if (!LittleFS.exists(path)) {
    return false;
  }

  gServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  gServer.sendHeader("Pragma", "no-cache");
  gServer.sendHeader("Expires", "0");

  File file = LittleFS.open(path, "r");
  gServer.streamFile(file, contentTypeForPath(path));
  file.close();
  return true;
}

void handleNotFound() {
  if (tryServeStaticAsset(gServer.uri())) {
    return;
  }

  if (gServer.uri() == "/favicon.ico") {
    gServer.send(204, "text/plain", "");
    return;
  }

  JsonDocument doc;
  doc["ok"] = false;
  doc["error"] = "not_found";
  doc["path"] = gServer.uri();
  String body;
  serializeJson(doc, body);
  gServer.send(404, "application/json", body);
}

void configureRoutes() {
  const char* headers[] = {"X-Api-Key"};
  gServer.collectHeaders(headers, 1);
  gServer.on("/", HTTP_GET, handleIndex);
  gServer.on("/api/state", HTTP_GET, handleState);
  gServer.on("/api/history", HTTP_GET, handleHistory);
  gServer.on("/api/events", HTTP_GET, handleEvents);
  gServer.on("/api/network", HTTP_GET, handleNetworkGet);
  gServer.on("/api/network", HTTP_POST, handleNetworkPost);
  gServer.on("/api/settings", HTTP_GET, handleSettingsGet);
  gServer.on("/api/settings", HTTP_POST, handleSettingsPost);
  gServer.on("/api/export", HTTP_GET, handleExport);
  gServer.onNotFound(handleNotFound);
}

void ackCommand(const char* cmd, bool ok, const char* message) {
  JsonDocument doc;
  doc["type"] = "cmd_ack";
  doc["node"] = "B";
  doc["cmd"] = cmd;
  doc["ok"] = ok;
  doc["message"] = message;
  emitJson(doc);
}

void handleCommandLine(const String& line) {
  JsonDocument cmd;
  if (deserializeJson(cmd, line)) {
    ackCommand("parse", false, "invalid_json");
    return;
  }

  const char* name = cmd["cmd"] | "";
  if (strcmp(name, "status") == 0) {
    emitStatus("command");
    ackCommand(name, true, "ok");
    return;
  }

  if (strcmp(name, "clear_wifi") == 0) {
    clearStaCredentials();
    gNetworkReconnectRequested = true;
    ackCommand(name, true, "queued");
    return;
  }

  if (strcmp(name, "reboot") == 0) {
    ackCommand(name, true, "restarting");
    delay(50);
    ESP.restart();
    return;
  }

  ackCommand(name, false, "unknown_command");
}

void pumpSerialCommands() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (gLine.length() > 0) {
        handleCommandLine(gLine);
        gLine = "";
      }
      continue;
    }
    if (gLine.length() < 512) {
      gLine += c;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);

  gStateMutex = xSemaphoreCreateMutex();
  copyText(gNetworkInfo.apSsid, sizeof(gNetworkInfo.apSsid), linkproto::kAccessPointSsid);

  heltec_setup();

  if (!LittleFS.begin(false)) {
    appendEvent("warn", "fs", "LittleFS mount failed");
  }

  gBootTimeMs = millis();

  if (!gPrefs.begin("alerts", false)) {
    appendEvent("warn", "prefs", "Failed to open alert preferences");
  } else {
    gAlertPrefs.rssiAlertThreshold = gPrefs.getInt("rssi_thresh", -100);
    gAlertPrefs.webhookEnabled = gPrefs.getBool("webhook_en", false);
    gPrefs.getString("webhook_url", gAlertPrefs.webhookUrl, sizeof(gAlertPrefs.webhookUrl));
    gAlertPrefs.alertOnWet = gPrefs.getBool("alert_wet", true);
    gAlertPrefs.alertOnFault = gPrefs.getBool("alert_fault", true);
    gPrefs.end();
  }

  int state = radio.begin();
  if (state != RADIOLIB_ERR_NONE) {
    JsonDocument doc;
    doc["type"] = "fatal";
    doc["node"] = "B";
    doc["where"] = "radio.begin";
    doc["code"] = state;
    emitJson(doc);
    while (true) {
      delay(250);
    }
  }

  if (!applyRadioConfig()) {
    JsonDocument doc;
    doc["type"] = "fatal";
    doc["node"] = "B";
    doc["where"] = "applyRadioConfig";
    doc["code"] = -1;
    emitJson(doc);
    while (true) {
      delay(250);
    }
  }

  connectNetworkFromPrefs();
  configureRoutes();
  gServer.begin();

  xTaskCreatePinnedToCore(loraTask, "loraTask", 8192, nullptr, 1, &gLoRaTaskHandle, 1);

  appendEvent("info", "boot", "Node B dashboard receiver started");
  emitStatus("boot");
}

void loop() {
  pumpSerialCommands();
  gServer.handleClient();

  if (gNetworkReconnectRequested) {
    gNetworkReconnectRequested = false;
    connectNetworkFromPrefs();
    emitStatus("network_reconnect");
  }

  delay(10);
}
