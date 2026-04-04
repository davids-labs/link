#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <WebServer.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <cmath>
#include <string>
#include <heltec_unofficial.h>

#include "link_protocol.h"

namespace {

static float gFreqMhz = linkproto::kDefaultFreqMhz;
static int gSf = linkproto::kDefaultSf;
static float gBwKhz = linkproto::kDefaultBwKhz;
static int gCr = linkproto::kDefaultCr;
static int gTxPower = linkproto::kDefaultTxPower;

static linkproto::SensorReading gSensorState;

static bool gBleConnected = false;
static bool gLoRaLinked = false;
static bool gPendingImmediateTx = true;
static bool gPendingChangedFlag = true;
static uint32_t gLastLoRaTxMs = 0;
static uint32_t gLastStatusMs = 0;
static uint32_t gLastBlePollMs = 0;
static int gBleRssi = 0;
static int gLastTxState = RADIOLIB_ERR_NONE;
static uint32_t gLastAckWaitMs = 0;
static uint32_t gAckSuccessCount = 0;
static uint32_t gAckFailCount = 0;
static uint8_t gConsecutiveAckFails = 0;
static bool gWarnedNoSensor = false;

static String gLine;

static NimBLEClient* gBleClient = nullptr;
static NimBLERemoteCharacteristic* gRemoteCharacteristic = nullptr;
static bool gShouldConnect = false;
static NimBLEAddress gPendingPeerAddress;
static bool gHasPendingPeerAddress = false;
static uint32_t gScanTimeMs = 5000;

SemaphoreHandle_t gStateMutex = nullptr;

static constexpr const char* kApSsid = "LINK-NODE-A-CTRL";
static constexpr const char* kApPassword = "linkfield";
static constexpr const char* kControlApiKey = "linkadmin";
WebServer gServer(80);

struct EventEntry {
  uint32_t id = 0;
  uint32_t ms = 0;
  char type[24] = "";
  char detail[120] = "";
};

struct MirroredNodeBState {
  bool valid = false;
  uint32_t updatedMs = 0;
  uint32_t uptimeMs = 0;
  char networkMode[12] = "";
  char networkIp[24] = "";
  uint32_t rxCount = 0;
  uint32_t ackCount = 0;
  uint32_t ackFailCount = 0;
  int loraRssi = 0;
  float loraSnr = 0.0f;
  bool wet = false;
  bool fault = false;
  bool ble = false;
  int bleRssi = 0;
};

constexpr size_t kEventCapacity = 80;
EventEntry gEvents[kEventCapacity];
size_t gEventWrite = 0;
size_t gEventCount = 0;
uint32_t gNextEventId = 1;
String gApIp = "0.0.0.0";
MirroredNodeBState gNodeBMirror;

struct RadioConfigSnapshot {
  float freqMhz = linkproto::kDefaultFreqMhz;
  int sf = linkproto::kDefaultSf;
  float bwKhz = linkproto::kDefaultBwKhz;
  int cr = linkproto::kDefaultCr;
  int txPower = linkproto::kDefaultTxPower;
};

void pumpSerialCommands();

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

const char* kControlHtml = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width,initial-scale=1" />
  <title>Node A Field Console</title>
  <style>
    :root {
      --bg: #eef1f4;
      --panel: #ffffff;
      --ink: #1a2432;
      --muted: #5d6a79;
      --line: #d4dbe3;
      --ok: #16784f;
      --warn: #9a5b00;
      --bad: #ad2d2d;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 0;
      font-family: "Segoe UI", "Arial", sans-serif;
      background: var(--bg);
      color: var(--ink);
    }
    .shell {
      max-width: 1080px;
      margin: 0 auto;
      padding: 14px;
    }
    .header {
      display: flex;
      justify-content: space-between;
      align-items: baseline;
      gap: 8px;
      margin-bottom: 12px;
    }
    .header h1 {
      margin: 0;
      font-size: 22px;
      letter-spacing: .02em;
    }
    .header .stamp {
      font-size: 12px;
      color: var(--muted);
    }
    .grid {
      display: grid;
      gap: 10px;
      grid-template-columns: repeat(2, minmax(0, 1fr));
    }
    .panel {
      background: var(--panel);
      border: 1px solid var(--line);
      padding: 12px;
    }
    .panel h2 {
      margin: 0 0 10px;
      font-size: 14px;
      text-transform: uppercase;
      letter-spacing: .08em;
      color: var(--muted);
    }
    .metrics {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 8px;
    }
    .metric {
      border: 1px solid var(--line);
      padding: 10px;
      background: #fafbfd;
    }
    .label { font-size: 12px; color: var(--muted); }
    .value { margin-top: 4px; font-size: 18px; font-weight: 600; }
    .ok { color: var(--ok); }
    .warn { color: var(--warn); }
    .bad { color: var(--bad); }
    table {
      width: 100%;
      border-collapse: collapse;
      font-size: 13px;
    }
    th, td {
      text-align: left;
      border-bottom: 1px solid var(--line);
      padding: 6px 4px;
    }
    .events {
      max-height: 280px;
      overflow: auto;
      border: 1px solid var(--line);
      background: #fcfdff;
    }
    .event {
      padding: 8px;
      border-bottom: 1px solid var(--line);
      font-size: 12px;
    }
    .event:last-child { border-bottom: 0; }
    .event .t { color: var(--muted); margin-bottom: 2px; }
    .mono { font-family: Consolas, monospace; }
    @media (max-width: 860px) {
      .grid { grid-template-columns: 1fr; }
      .metrics { grid-template-columns: 1fr; }
      .header { flex-direction: column; align-items: flex-start; }
    }
  </style>
</head>
<body>
  <div class="shell">
    <div class="header">
      <h1>Node A Field Console</h1>
      <div class="stamp" id="stamp">Waiting for data...</div>
    </div>

    <div class="grid">
      <section class="panel">
        <h2>Link Health</h2>
        <div class="metrics" id="health"></div>
      </section>

      <section class="panel">
        <h2>Sensor + Radio Snapshot</h2>
        <table>
          <tbody id="snapshot"></tbody>
        </table>
      </section>

      <section class="panel">
        <h2>RF Profile</h2>
        <table>
          <tbody id="rf"></tbody>
        </table>
      </section>

      <section class="panel">
        <h2>Recent Events</h2>
        <div class="events" id="events"></div>
      </section>
    </div>
  </div>

  <script>
    const el = (id) => document.getElementById(id);
    const row = (k, v) => `<tr><th>${k}</th><td class="mono">${v}</td></tr>`;
    const box = (k, v, cls = "") => `<div class="metric"><div class="label">${k}</div><div class="value ${cls}">${v}</div></div>`;

    function healthClass(v) {
      const s = String(v || "").toLowerCase();
      if (s.includes("healthy") || s.includes("connected") || s.includes("locked")) return "ok";
      if (s.includes("degraded") || s.includes("retry")) return "warn";
      return "bad";
    }

    async function j(path, opts) {
      const r = await fetch(path, opts);
      if (!r.ok) throw new Error(`${path} -> ${r.status}`);
      return r.json();
    }

    function renderState(state) {
      const health = state.health || {};
      const sensor = state.sensor || {};
      const nodeB = state.node_b || {};

      el("health").innerHTML = [
        box("BLE", health.ble || "unknown", healthClass(health.ble)),
        box("LoRa", health.lora || "unknown", healthClass(health.lora)),
        box("Node B", nodeB.health || "unknown", healthClass(nodeB.health)),
        box("AP IP", state.network?.ip || "0.0.0.0")
      ].join("");

      el("snapshot").innerHTML = [
        row("Sensor Seq", sensor.seq ?? 0),
        row("Wet", (sensor.wet ?? 0) ? "YES" : "NO"),
        row("Fault", (sensor.fault ?? 0) ? "YES" : "NO"),
        row("BLE RSSI", `${state.ble_rssi ?? "--"} dBm`),
        row("Ack Wait", `${state.last_ack_wait_ms ?? 0} ms`),
        row("Last TX", `${state.last_tx_age_ms ?? 0} ms ago`),
        row("Ack OK", `${state.ack_success_count ?? 0}`),
        row("Ack Fail", `${state.ack_fail_count ?? 0}`),
        row("Node B Mode", `${nodeB.network_mode ?? "--"}`),
        row("Node B IP", `${nodeB.network_ip ?? "--"}`),
        row("Node B RX", `${nodeB.rx_count ?? 0}`),
        row("Node B BLE", (nodeB.ble ?? 0) ? "ONLINE" : "OFFLINE"),
      ].join("");

      const rf = state.rf || {};
      el("rf").innerHTML = [
        row("Frequency", `${rf.freq_mhz ?? "--"} MHz`),
        row("Spreading Factor", rf.sf ?? "--"),
        row("Bandwidth", `${rf.bw_khz ?? "--"} kHz`),
        row("Coding Rate", rf.cr ?? "--"),
        row("TX Power", `${rf.tx_power ?? "--"} dBm`),
      ].join("");

      el("stamp").textContent = `Updated ${new Date().toLocaleTimeString()}`;
    }

    function renderEvents(events) {
      const list = (events || []).slice().reverse();
      if (!list.length) {
        el("events").innerHTML = '<div class="event">No events yet.</div>';
        return;
      }
      el("events").innerHTML = list.map((e) =>
        `<div class="event"><div class="t">#${e.id} · +${Math.round((e.ms || 0)/1000)}s</div><div><strong>${e.type}</strong> ${e.detail || ""}</div></div>`
      ).join("");
    }

    async function refresh() {
      const [state, events] = await Promise.all([
        j('/api/state'),
        j('/api/events')
      ]);
      renderState(state);
      renderEvents(events.events || []);
    }

    refresh().catch((e) => { el("stamp").textContent = `Error: ${e.message}`; });
    setInterval(() => refresh().catch((e) => { el("stamp").textContent = `Error: ${e.message}`; }), 1500);
  </script>
</body>
</html>
)HTML";

void copyText(char* dst, size_t size, const char* src) {
  if (!src) {
    src = "";
  }
  snprintf(dst, size, "%s", src);
}

void appendEvent(const char* type, const String& detail) {
  EventEntry entry;
  entry.ms = millis();
  copyText(entry.type, sizeof(entry.type), type);
  copyText(entry.detail, sizeof(entry.detail), detail.c_str());

  lockState();
  entry.id = gNextEventId++;
  gEvents[gEventWrite] = entry;
  gEventWrite = (gEventWrite + 1) % kEventCapacity;
  if (gEventCount < kEventCapacity) {
    gEventCount++;
  }
  unlockState();
}

void emitJson(const JsonDocument& doc) {
  serializeJson(doc, Serial);
  Serial.println();
}

const char* inferNodeBHealth() {
  MirroredNodeBState mirrorCopy;
  bool loraLinked = false;
  uint32_t lastTxMs = 0;
  uint8_t ackFailBurst = 0;

  lockState();
  mirrorCopy = gNodeBMirror;
  loraLinked = gLoRaLinked;
  lastTxMs = gLastLoRaTxMs;
  ackFailBurst = gConsecutiveAckFails;
  unlockState();

  if (mirrorCopy.valid) {
    const uint32_t mirrorAge = millis() - mirrorCopy.updatedMs;
    if (mirrorAge < (2 * linkproto::kHeartbeatMs)) {
      return "healthy";
    }
    if (mirrorAge < (4 * linkproto::kHeartbeatMs)) {
      return "degraded";
    }
    return "offline";
  }

  const uint32_t age = millis() - lastTxMs;
  if (loraLinked && age < (2 * linkproto::kHeartbeatMs)) {
    return "healthy";
  }
  if (ackFailBurst < 2) {
    return "degraded";
  }
  return "offline";
}

void emitStatus(const char* reason) {
  linkproto::SensorReading sensorCopy;
  bool bleConnected = false;
  int bleRssi = 0;
  bool loraLinked = false;
  int lastTxState = RADIOLIB_ERR_NONE;
  uint32_t lastAckWaitMs = 0;
  uint32_t lastTxMs = 0;

  lockState();
  sensorCopy = gSensorState;
  bleConnected = gBleConnected;
  bleRssi = gBleRssi;
  loraLinked = gLoRaLinked;
  lastTxState = gLastTxState;
  lastAckWaitMs = gLastAckWaitMs;
  lastTxMs = gLastLoRaTxMs;
  unlockState();

  JsonDocument doc;
  doc["type"] = "status";
  doc["node"] = "A";
  doc["reason"] = reason;
  doc["uptime_ms"] = millis();
  doc["ble_connected"] = bleConnected;
  doc["ble_rssi"] = bleRssi;
  doc["lora_linked"] = loraLinked;
  doc["last_tx_state"] = lastTxState;
  doc["last_ack_wait_ms"] = lastAckWaitMs;
  doc["last_tx_ms"] = lastTxMs;
  JsonObject sensor = doc["sensor"].to<JsonObject>();
  linkproto::fillSensorJson(sensor, sensorCopy);
  JsonObject rf = doc["rf"].to<JsonObject>();
  rf["freq_mhz"] = gFreqMhz;
  rf["sf"] = gSf;
  rf["bw_khz"] = gBwKhz;
  rf["cr"] = gCr;
  rf["tx_power"] = gTxPower;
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

RadioConfigSnapshot captureRadioConfig() {
  RadioConfigSnapshot snapshot;
  snapshot.freqMhz = gFreqMhz;
  snapshot.sf = gSf;
  snapshot.bwKhz = gBwKhz;
  snapshot.cr = gCr;
  snapshot.txPower = gTxPower;
  return snapshot;
}

void restoreRadioConfig(const RadioConfigSnapshot& snapshot) {
  gFreqMhz = snapshot.freqMhz;
  gSf = snapshot.sf;
  gBwKhz = snapshot.bwKhz;
  gCr = snapshot.cr;
  gTxPower = snapshot.txPower;
}

float nearestBandwidthKhz(float requested) {
  static const float supported[] = {7.8f, 10.4f, 15.6f, 20.8f, 31.25f, 41.7f, 62.5f, 125.0f, 250.0f, 500.0f};
  float best = supported[0];
  float bestDiff = fabsf(requested - best);
  for (size_t i = 1; i < sizeof(supported) / sizeof(supported[0]); ++i) {
    const float diff = fabsf(requested - supported[i]);
    if (diff < bestDiff) {
      best = supported[i];
      bestDiff = diff;
    }
  }
  return best;
}

void sanitizeRadioConfig(float& freqMhz, int& sf, float& bwKhz, int& cr, int& txPower) {
  freqMhz = constrain(freqMhz, 860.0f, 930.0f);
  sf = constrain(sf, 5, 12);
  bwKhz = nearestBandwidthKhz(bwKhz);
  cr = constrain(cr, 5, 8);
  txPower = constrain(txPower, 2, 22);
}

bool isAuthorizedMutation() {
  const String headerKey = gServer.header("X-Api-Key");
  return headerKey.equals(kControlApiKey);
}

bool waitForAck(uint32_t expectedSeq, uint32_t timeoutMs) {
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    gServer.handleClient();
    pumpSerialCommands();

    String rx;
    int state = radio.receive(rx);
    if (state != RADIOLIB_ERR_NONE) {
      delay(2);
      continue;
    }

    JsonDocument ack;
    if (deserializeJson(ack, rx)) {
      continue;
    }

    const char* type = ack["type"] | "";
    const char* token = ack["token"] | "";
    int seq = ack["seq"] | -1;
    if (strcmp(type, "ack") == 0 && strcmp(token, linkproto::kAckToken) == 0 && seq == static_cast<int>(expectedSeq)) {
      lockState();
      gLastAckWaitMs = millis() - start;

      JsonObject nodeB = ack["node_b"].as<JsonObject>();
      if (!nodeB.isNull()) {
        gNodeBMirror.valid = true;
        gNodeBMirror.updatedMs = millis();
        gNodeBMirror.uptimeMs = nodeB["uptime_ms"] | 0;
        copyText(gNodeBMirror.networkMode, sizeof(gNodeBMirror.networkMode), nodeB["network_mode"] | "");
        copyText(gNodeBMirror.networkIp, sizeof(gNodeBMirror.networkIp), nodeB["network_ip"] | "");
        gNodeBMirror.rxCount = nodeB["rx_count"] | 0;
        gNodeBMirror.ackCount = nodeB["ack_count"] | 0;
        gNodeBMirror.ackFailCount = nodeB["ack_fail_count"] | 0;
        gNodeBMirror.loraRssi = nodeB["lora_rssi"] | 0;
        gNodeBMirror.loraSnr = nodeB["lora_snr"] | 0.0f;
        gNodeBMirror.wet = (nodeB["wet"] | 0) == 1;
        gNodeBMirror.fault = (nodeB["fault"] | 0) == 1;
        gNodeBMirror.ble = (nodeB["ble"] | 0) == 1;
        gNodeBMirror.bleRssi = nodeB["ble_rssi"] | 0;
      }
      unlockState();

      return true;
    }
  }

  lockState();
  gLastAckWaitMs = timeoutMs;
  unlockState();
  return false;
}

void handleSensorPayload(const String& payload, const char* source) {
  linkproto::SensorReading incoming;
  if (!linkproto::parseSensorPayload(payload, incoming)) {
    JsonDocument doc;
    doc["type"] = "sensor_parse_error";
    doc["node"] = "A";
    doc["source"] = source;
    doc["raw"] = payload;
    emitJson(doc);
    appendEvent("sensor_parse_error", source);
    return;
  }

  bool changed = false;
  bool bleConnected = false;
  int bleRssi = 0;
  linkproto::SensorReading sensorCopy;

  lockState();
  if (gSensorState.valid && incoming.seq < gSensorState.seq) {
    unlockState();
    appendEvent("sensor", String("discard stale seq from ") + source);
    return;
  }

  changed = !gSensorState.valid ||
            gSensorState.wet != incoming.wet ||
            gSensorState.fault != incoming.fault ||
            gSensorState.seq != incoming.seq;

  gSensorState = incoming;
  gWarnedNoSensor = false;
  if (gBleClient && gBleClient->isConnected()) {
    gBleRssi = gBleClient->getRssi();
  }
  bleConnected = gBleConnected;
  bleRssi = gBleRssi;

  if (changed) {
    gPendingImmediateTx = true;
    gPendingChangedFlag = true;
  }
  sensorCopy = gSensorState;
  unlockState();

  if (changed) {
    appendEvent("sensor_change", String("source=") + source + " wet=" + (incoming.wet ? "1" : "0") + " fault=" + (incoming.fault ? "1" : "0"));
  }

  JsonDocument doc;
  doc["type"] = "sensor";
  doc["node"] = "A";
  doc["source"] = source;
  doc["ble_connected"] = bleConnected;
  doc["ble_rssi"] = bleRssi;
  JsonObject sensor = doc["sensor"].to<JsonObject>();
  linkproto::fillSensorJson(sensor, sensorCopy);
  emitJson(doc);
}

void notifyCb(NimBLERemoteCharacteristic* remoteCharacteristic, uint8_t* data, size_t length, bool isNotify) {
  (void)remoteCharacteristic;
  String payload;
  payload.reserve(length);
  for (size_t i = 0; i < length; ++i) {
    payload += static_cast<char>(data[i]);
  }
  handleSensorPayload(payload, isNotify ? "notify" : "indicate");
}

class FloodClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* client) override {
    lockState();
    gBleConnected = true;
    gBleRssi = client->getRssi();
    gPendingImmediateTx = true;
    gPendingChangedFlag = true;
    unlockState();
    appendEvent("ble", "sensor connected");
    emitStatus("ble_connected");
  }

  void onDisconnect(NimBLEClient* client, int reason) override {
    (void)client;

    JsonDocument doc;
    doc["type"] = "ble_disconnect";
    doc["node"] = "A";
    doc["reason_code"] = reason;
    doc["uptime_ms"] = millis();
    emitJson(doc);

    lockState();
    gBleConnected = false;
    gRemoteCharacteristic = nullptr;
    gPendingImmediateTx = true;
    gPendingChangedFlag = true;
    unlockState();
    appendEvent("ble", String("sensor disconnected reason=") + reason);
    NimBLEDevice::getScan()->start(gScanTimeMs, false, true);
  }
};

FloodClientCallbacks gClientCallbacks;

class FloodScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    if (!advertisedDevice->isAdvertisingService(NimBLEUUID(linkproto::kBleServiceUuid))) {
      return;
    }

    NimBLEDevice::getScan()->stop();
    lockState();
    gPendingPeerAddress = advertisedDevice->getAddress();
    gHasPendingPeerAddress = true;
    gShouldConnect = true;
    unlockState();
  }

  void onScanEnd(const NimBLEScanResults& results, int reason) override {
    (void)results;
    (void)reason;

    lockState();
    const bool shouldRescan = !gBleConnected && !gShouldConnect;
    unlockState();
    if (shouldRescan) {
      NimBLEDevice::getScan()->start(gScanTimeMs, false, true);
    }
  }
};

FloodScanCallbacks gScanCallbacks;

bool connectToSensor() {
  NimBLEAddress peerAddress;
  lockState();
  if (!gHasPendingPeerAddress) {
    unlockState();
    return false;
  }
  peerAddress = gPendingPeerAddress;
  unlockState();

  NimBLEClient* client = nullptr;

  if (NimBLEDevice::getCreatedClientCount()) {
    client = NimBLEDevice::getClientByPeerAddress(peerAddress);
    if (client) {
      if (!client->connect(peerAddress, false)) {
        return false;
      }
    } else {
      client = NimBLEDevice::getDisconnectedClient();
    }
  }

  if (!client) {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&gClientCallbacks, false);
    client->setConnectionParams(12, 12, 0, 150);
    client->setConnectTimeout(5000);

    if (!client->connect(peerAddress)) {
      NimBLEDevice::deleteClient(client);
      return false;
    }
  }

  if (!client->isConnected() && !client->connect(peerAddress)) {
    return false;
  }

  NimBLERemoteService* service = client->getService(linkproto::kBleServiceUuid);
  if (!service) {
    client->disconnect();
    return false;
  }

  NimBLERemoteCharacteristic* characteristic = service->getCharacteristic(linkproto::kBleCharacteristicUuid);
  if (!characteristic) {
    client->disconnect();
    return false;
  }

  if (characteristic->canNotify()) {
    if (!characteristic->subscribe(true, notifyCb)) {
      client->disconnect();
      return false;
    }
  }

  lockState();
  gBleClient = client;
  gRemoteCharacteristic = characteristic;
  gBleConnected = true;
  gBleRssi = client->getRssi();
  gHasPendingPeerAddress = false;
  unlockState();

  if (characteristic->canRead()) {
    std::string value = characteristic->readValue();
    if (!value.empty()) {
      handleSensorPayload(String(value.c_str()), "read");
    }
  }

  emitStatus("ble_ready");
  return true;
}

void pollBleSensor() {
  NimBLERemoteCharacteristic* characteristic = nullptr;
  lockState();
  const bool shouldPoll = gBleConnected && gRemoteCharacteristic && (millis() - gLastBlePollMs >= linkproto::kBlePollMs);
  if (shouldPoll) {
    gLastBlePollMs = millis();
    characteristic = gRemoteCharacteristic;
    gBleRssi = gBleClient ? gBleClient->getRssi() : gBleRssi;
  }
  unlockState();

  if (!shouldPoll || !characteristic) {
    return;
  }

  if (!characteristic->canRead()) {
    return;
  }

  std::string value = characteristic->readValue();
  if (!value.empty()) {
    handleSensorPayload(String(value.c_str()), "poll");
  }
}

void sendFloodPacket(bool changedFlag) {
  linkproto::FloodPacket packet;
  bool bleConnected = false;
  int bleRssi = 0;
  uint32_t sensorUpdatedAtMs = 0;
  bool sensorValid = false;

  lockState();
  sensorValid = gSensorState.valid;
  packet.seq = gSensorState.seq;
  packet.wet = gSensorState.wet;
  packet.changed = changedFlag;
  packet.fault = gSensorState.fault;
  bleConnected = gBleConnected;
  bleRssi = gBleRssi;
  sensorUpdatedAtMs = gSensorState.updatedAtMs;
  packet.bleConnected = bleConnected;
  packet.ageMs = gSensorState.valid ? (millis() - sensorUpdatedAtMs) : millis();
  packet.bleRssi = bleConnected ? bleRssi : 0;
  packet.probeBattery = gSensorState.battery;
  unlockState();

  if (!sensorValid) {
    bool shouldWarn = false;
    lockState();
    if (!gWarnedNoSensor) {
      gWarnedNoSensor = true;
      shouldWarn = true;
    }
    unlockState();

    if (shouldWarn) {
      appendEvent("lora", "skip tx: sensor not initialized");
      emitStatus("skip_tx_no_sensor");
    }
    return;
  }

  packet.uptimeMs = millis();

  String payload = linkproto::renderFloodPayload(packet);
  bool acked = false;
  int state = RADIOLIB_ERR_NONE;

  for (uint8_t attempt = 0; attempt < linkproto::kAckAttempts; ++attempt) {
    uint32_t txStart = millis();
    state = radio.transmit(payload);
    const uint32_t txDuration = millis() - txStart;

    if (state == RADIOLIB_ERR_NONE) {
      acked = waitForAck(packet.seq, linkproto::kAckTimeoutMs);
      if (acked) {
        JsonDocument doc;
        doc["type"] = "telemetry";
        doc["node"] = "A";
        doc["attempt"] = attempt + 1;
        doc["tx_ok"] = true;
        doc["linked"] = true;
        doc["tx_ms"] = txDuration;
        doc["ack_wait_ms"] = gLastAckWaitMs;
        doc["lora_rssi"] = radio.getRSSI();
        doc["lora_snr"] = radio.getSNR();
        JsonObject flood = doc["payload"].to<JsonObject>();
        linkproto::fillFloodJson(flood, packet);
        emitJson(doc);
        break;
      }
    }

    delay(40);
  }

  lockState();
  gLastTxState = state;
  gLoRaLinked = acked;
  gLastLoRaTxMs = millis();
  gPendingImmediateTx = false;
  gPendingChangedFlag = false;

  if (acked) {
    gAckSuccessCount++;
    gConsecutiveAckFails = 0;
  } else {
    gAckFailCount++;
    if (gConsecutiveAckFails < 255) {
      gConsecutiveAckFails++;
    }
  }
  const uint32_t ackWaitMs = gLastAckWaitMs;
  unlockState();

  if (acked) {
    appendEvent("lora", String("acked seq=") + packet.seq + " wait=" + ackWaitMs + "ms");
  } else {
    appendEvent("lora", String("ack_fail seq=") + packet.seq + " state=" + state);
    JsonDocument doc;
    doc["type"] = "telemetry";
    doc["node"] = "A";
    doc["tx_ok"] = (state == RADIOLIB_ERR_NONE);
    doc["linked"] = false;
    doc["ack_wait_ms"] = gLastAckWaitMs;
    doc["lora_rssi"] = radio.getRSSI();
    doc["lora_snr"] = radio.getSNR();
    JsonObject flood = doc["payload"].to<JsonObject>();
    linkproto::fillFloodJson(flood, packet);
    emitJson(doc);
  }
}

void ackCommand(const char* cmd, bool ok, const char* message) {
  JsonDocument doc;
  doc["type"] = "cmd_ack";
  doc["node"] = "A";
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

  if (strcmp(name, "send_now") == 0) {
    gPendingImmediateTx = true;
    gPendingChangedFlag = false;
    ackCommand(name, true, "queued");
    return;
  }

  if (strcmp(name, "rf_set") == 0) {
    RadioConfigSnapshot previous = captureRadioConfig();
    float nextFreqMhz = gFreqMhz;
    int nextSf = gSf;
    float nextBwKhz = gBwKhz;
    int nextCr = gCr;
    int nextTxPower = gTxPower;

    if (!cmd["freq_mhz"].isNull()) {
      nextFreqMhz = cmd["freq_mhz"].as<float>();
    }
    if (!cmd["sf"].isNull()) {
      nextSf = cmd["sf"].as<int>();
    }
    if (!cmd["bw_khz"].isNull()) {
      nextBwKhz = cmd["bw_khz"].as<float>();
    }
    if (!cmd["cr"].isNull()) {
      nextCr = cmd["cr"].as<int>();
    }
    if (!cmd["tx_power"].isNull()) {
      nextTxPower = cmd["tx_power"].as<int>();
    }

    sanitizeRadioConfig(nextFreqMhz, nextSf, nextBwKhz, nextCr, nextTxPower);
    gFreqMhz = nextFreqMhz;
    gSf = nextSf;
    gBwKhz = nextBwKhz;
    gCr = nextCr;
    gTxPower = nextTxPower;

    bool ok = applyRadioConfig();
    if (!ok) {
      restoreRadioConfig(previous);
      ok = applyRadioConfig();
    }
    ackCommand(name, ok, ok ? "ok" : "rf_apply_failed");
    emitStatus("rf_set");
    appendEvent("rf", ok ? "updated via serial command" : "rf apply failed");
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

void handleIndex() {
  gServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  gServer.sendHeader("Pragma", "no-cache");
  gServer.sendHeader("Expires", "0");
  gServer.send_P(200, "text/html", kControlHtml);
}

void handleApiState() {
  linkproto::SensorReading sensorCopy;
  MirroredNodeBState mirrorCopy;
  bool bleConnected = false;
  int bleRssi = 0;
  bool loraLinked = false;
  int lastTxState = RADIOLIB_ERR_NONE;
  uint32_t lastAckWaitMs = 0;
  uint32_t lastTxMs = 0;
  uint32_t ackSuccessCount = 0;
  uint32_t ackFailCount = 0;
  uint8_t ackBurst = 0;

  lockState();
  sensorCopy = gSensorState;
  mirrorCopy = gNodeBMirror;
  bleConnected = gBleConnected;
  bleRssi = gBleRssi;
  loraLinked = gLoRaLinked;
  lastTxState = gLastTxState;
  lastAckWaitMs = gLastAckWaitMs;
  lastTxMs = gLastLoRaTxMs;
  ackSuccessCount = gAckSuccessCount;
  ackFailCount = gAckFailCount;
  ackBurst = gConsecutiveAckFails;
  unlockState();

  JsonDocument doc;
  doc["node"] = "A";
  doc["uptime_ms"] = millis();
  doc["ble_connected"] = bleConnected;
  doc["ble_rssi"] = bleRssi;
  doc["lora_linked"] = loraLinked;
  doc["last_tx_state"] = lastTxState;
  doc["last_ack_wait_ms"] = lastAckWaitMs;
  doc["last_tx_age_ms"] = millis() - lastTxMs;
  doc["ack_success_count"] = ackSuccessCount;
  doc["ack_fail_count"] = ackFailCount;
  doc["consecutive_ack_failures"] = ackBurst;

  JsonObject network = doc["network"].to<JsonObject>();
  network["mode"] = "ap";
  network["ssid"] = kApSsid;
  network["ip"] = gApIp;

  JsonObject health = doc["health"].to<JsonObject>();
  health["ble"] = bleConnected ? "locked" : "searching";
  health["lora"] = loraLinked ? "healthy" : "degraded";

  JsonObject nodeB = doc["node_b"].to<JsonObject>();
  nodeB["health"] = inferNodeBHealth();
  nodeB["mirrored"] = mirrorCopy.valid;
  nodeB["last_seen_ms_ago"] = mirrorCopy.valid ? (millis() - mirrorCopy.updatedMs) : (millis() - lastTxMs);
  nodeB["network_mode"] = mirrorCopy.valid ? mirrorCopy.networkMode : "";
  nodeB["network_ip"] = mirrorCopy.valid ? mirrorCopy.networkIp : "";
  nodeB["rx_count"] = mirrorCopy.valid ? mirrorCopy.rxCount : 0;
  nodeB["ack_count"] = mirrorCopy.valid ? mirrorCopy.ackCount : 0;
  nodeB["ack_fail_count"] = mirrorCopy.valid ? mirrorCopy.ackFailCount : 0;
  nodeB["lora_rssi"] = mirrorCopy.valid ? mirrorCopy.loraRssi : 0;
  nodeB["lora_snr"] = mirrorCopy.valid ? mirrorCopy.loraSnr : 0.0f;
  nodeB["wet"] = mirrorCopy.valid ? (mirrorCopy.wet ? 1 : 0) : 0;
  nodeB["fault"] = mirrorCopy.valid ? (mirrorCopy.fault ? 1 : 0) : 0;
  nodeB["ble"] = mirrorCopy.valid ? (mirrorCopy.ble ? 1 : 0) : 0;
  nodeB["ble_rssi"] = mirrorCopy.valid ? mirrorCopy.bleRssi : 0;

  JsonObject sensor = doc["sensor"].to<JsonObject>();
  linkproto::fillSensorJson(sensor, sensorCopy);

  JsonObject rf = doc["rf"].to<JsonObject>();
  rf["freq_mhz"] = gFreqMhz;
  rf["sf"] = gSf;
  rf["bw_khz"] = gBwKhz;
  rf["cr"] = gCr;
  rf["tx_power"] = gTxPower;

  String out;
  serializeJson(doc, out);
  gServer.send(200, "application/json", out);
}

void handleApiEvents() {
  JsonDocument doc;
  JsonArray arr = doc["events"].to<JsonArray>();

  lockState();
  const size_t count = gEventCount;
  for (size_t i = 0; i < count; ++i) {
    const size_t idx = (gEventWrite + kEventCapacity - count + i) % kEventCapacity;
    const EventEntry& e = gEvents[idx];
    JsonObject obj = arr.add<JsonObject>();
    obj["id"] = e.id;
    obj["ms"] = e.ms;
    obj["type"] = e.type;
    obj["detail"] = e.detail;
  }
  unlockState();

  String out;
  serializeJson(doc, out);
  gServer.send(200, "application/json", out);
}

void handleApiRfGet() {
  JsonDocument doc;
  doc["freq_mhz"] = gFreqMhz;
  doc["sf"] = gSf;
  doc["bw_khz"] = gBwKhz;
  doc["cr"] = gCr;
  doc["tx_power"] = gTxPower;

  String out;
  serializeJson(doc, out);
  gServer.send(200, "application/json", out);
}

void handleApiRfPost() {
  if (!isAuthorizedMutation()) {
    gServer.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
    return;
  }

  const String body = gServer.arg("plain");
  if (body.length() == 0) {
    gServer.send(400, "application/json", "{\"ok\":false,\"error\":\"missing_body\"}");
    return;
  }

  JsonDocument cmd;
  if (deserializeJson(cmd, body)) {
    gServer.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }

  RadioConfigSnapshot previous = captureRadioConfig();
  float nextFreqMhz = gFreqMhz;
  int nextSf = gSf;
  float nextBwKhz = gBwKhz;
  int nextCr = gCr;
  int nextTxPower = gTxPower;

  if (!cmd["freq_mhz"].isNull()) {
    nextFreqMhz = cmd["freq_mhz"].as<float>();
  }
  if (!cmd["sf"].isNull()) {
    nextSf = cmd["sf"].as<int>();
  }
  if (!cmd["bw_khz"].isNull()) {
    nextBwKhz = cmd["bw_khz"].as<float>();
  }
  if (!cmd["cr"].isNull()) {
    nextCr = cmd["cr"].as<int>();
  }
  if (!cmd["tx_power"].isNull()) {
    nextTxPower = cmd["tx_power"].as<int>();
  }

  sanitizeRadioConfig(nextFreqMhz, nextSf, nextBwKhz, nextCr, nextTxPower);
  gFreqMhz = nextFreqMhz;
  gSf = nextSf;
  gBwKhz = nextBwKhz;
  gCr = nextCr;
  gTxPower = nextTxPower;

  bool ok = applyRadioConfig();
  if (!ok) {
    restoreRadioConfig(previous);
    ok = applyRadioConfig();
  }
  appendEvent("rf", ok ? "updated via web api" : "web rf apply failed");
  emitStatus("rf_web");

  JsonDocument outDoc;
  outDoc["ok"] = ok;
  outDoc["freq_mhz"] = gFreqMhz;
  outDoc["sf"] = gSf;
  outDoc["bw_khz"] = gBwKhz;
  outDoc["cr"] = gCr;
  outDoc["tx_power"] = gTxPower;
  String out;
  serializeJson(outDoc, out);
  gServer.send(ok ? 200 : 500, "application/json", out);
}

void setupControlCenter() {
  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(kApSsid, kApPassword)) {
    gApIp = WiFi.softAPIP().toString();
    appendEvent("network", String("AP ready ") + gApIp + " ssid=" + kApSsid);
  } else {
    appendEvent("network", "AP start failed");
  }

  gServer.on("/", HTTP_GET, handleIndex);
  gServer.on("/api/state", HTTP_GET, handleApiState);
  gServer.on("/api/events", HTTP_GET, handleApiEvents);
  gServer.on("/api/rf", HTTP_GET, handleApiRfGet);
  gServer.on("/api/rf", HTTP_POST, handleApiRfPost);
  const char* headers[] = {"X-Api-Key"};
  gServer.collectHeaders(headers, 1);
  gServer.onNotFound([]() {
    gServer.send(404, "application/json", "{\"error\":\"not_found\"}");
  });
  gServer.begin();
}

void setupBle() {
  NimBLEDevice::init("LINK-NODE-A");
  NimBLEDevice::setPower(3);

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&gScanCallbacks, false);
  scan->setInterval(100);
  scan->setWindow(100);
  scan->setActiveScan(true);
  scan->start(gScanTimeMs);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);

  gStateMutex = xSemaphoreCreateMutex();

  heltec_setup();

  int state = radio.begin();
  if (state != RADIOLIB_ERR_NONE) {
    JsonDocument doc;
    doc["type"] = "fatal";
    doc["node"] = "A";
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
    doc["node"] = "A";
    doc["where"] = "applyRadioConfig";
    doc["code"] = -1;
    emitJson(doc);
    while (true) {
      delay(250);
    }
  }

  setupBle();
  setupControlCenter();
  appendEvent("boot", "Node A control center started");
  emitStatus("boot");
}

void loop() {
  gServer.handleClient();
  pumpSerialCommands();

  bool shouldConnect = false;
  lockState();
  shouldConnect = gShouldConnect;
  if (gShouldConnect) {
    gShouldConnect = false;
  }
  unlockState();

  if (shouldConnect) {
    if (!connectToSensor()) {
      JsonDocument doc;
      doc["type"] = "ble_connect_error";
      doc["node"] = "A";
      doc["uptime_ms"] = millis();
      emitJson(doc);
      appendEvent("ble", "connect error; restarting scan");
      NimBLEDevice::getScan()->start(gScanTimeMs, false, true);
    }
  }

  pollBleSensor();

  bool shouldSend = false;
  bool changedFlag = false;
  uint32_t lastTxMs = 0;
  lockState();
  shouldSend = gPendingImmediateTx;
  changedFlag = gPendingChangedFlag;
  lastTxMs = gLastLoRaTxMs;
  unlockState();

  if (shouldSend || millis() - lastTxMs >= linkproto::kHeartbeatMs) {
    sendFloodPacket(changedFlag);
  }

  if (millis() - gLastStatusMs >= linkproto::kHeartbeatMs) {
    gLastStatusMs = millis();
    emitStatus("heartbeat");
  }

  delay(10);
}
