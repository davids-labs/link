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

LiveState gLiveState;
NetworkInfo gNetworkInfo;
bool gNetworkReconnectRequested = false;
String gLine;
static constexpr const char* kDashboardApiKey = "linkadmin";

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
  const String queryKey = gServer.hasArg("key") ? gServer.arg("key") : "";
  return headerKey.equals(kDashboardApiKey) || queryKey.equals(kDashboardApiKey);
}

bool connectStation(const String& ssid, const String& password) {
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), password.c_str());

  const uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < linkproto::kStaConnectWindowMs) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    setNetworkInfo("sta", ssid, WiFi.localIP().toString(), true, "");
    appendEvent("info", "network", String("Connected to Wi-Fi ") + ssid);
    return true;
  }

  setNetworkInfo("fail", ssid, "0.0.0.0", true, "sta_connect_timeout");
  appendEvent("warn", "network", String("Wi-Fi timeout for ") + ssid + ", falling back to AP");
  return false;
}

void connectNetworkFromPrefs() {
  String ssid;
  String password;
  const bool haveCredentials = loadStaCredentials(ssid, password);
  if (haveCredentials && connectStation(ssid, password)) {
    return;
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

void handleNotFound() {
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
