#include <Arduino.h>
#include <heltec_unofficial.h>
#include <ArduinoJson.h>

#define BTN_PIN 2

static float gFreqMhz = 868.1;
static int gSf = 7;
static float gBwKhz = 125.0;
static int gCr = 5;
static int gTxPower = 14;

static uint32_t gPacketCount = 0;
static uint32_t gTxIntervalMs = 1000;
static bool gTxEnabled = true;
static bool gLastLinked = false;
static int gLastTxState = RADIOLIB_ERR_NONE;
static uint32_t gLastAckWaitMs = 0;
static uint32_t gLastTxMs = 0;
static int gLastButton = 0;

static String gLine;

static void emitJson(const JsonDocument& doc) {
  serializeJson(doc, Serial);
  Serial.println();
}

static void emitStatus(const char* reason) {
  JsonDocument out;
  out["type"] = "status";
  out["node"] = "A";
  out["reason"] = reason;
  out["uptime_ms"] = millis();
  out["tx_enabled"] = gTxEnabled;
  out["tx_interval_ms"] = gTxIntervalMs;
  out["cnt"] = gPacketCount;
  out["btn"] = gLastButton;
  out["last_linked"] = gLastLinked;
  out["last_tx_state"] = gLastTxState;
  out["last_ack_wait_ms"] = gLastAckWaitMs;
  out["rf"]["freq_mhz"] = gFreqMhz;
  out["rf"]["sf"] = gSf;
  out["rf"]["bw_khz"] = gBwKhz;
  out["rf"]["cr"] = gCr;
  out["rf"]["tx_power"] = gTxPower;
  emitJson(out);
}

static bool applyRadioConfig() {
  int state = radio.setFrequency(gFreqMhz);
  if (state != RADIOLIB_ERR_NONE) return false;
  state = radio.setSpreadingFactor(gSf);
  if (state != RADIOLIB_ERR_NONE) return false;
  state = radio.setBandwidth(gBwKhz);
  if (state != RADIOLIB_ERR_NONE) return false;
  state = radio.setCodingRate(gCr);
  if (state != RADIOLIB_ERR_NONE) return false;
  state = radio.setOutputPower(gTxPower);
  if (state != RADIOLIB_ERR_NONE) return false;
  return true;
}

static bool waitForAck(uint32_t expectedCnt, uint32_t timeoutMs) {
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    String rx;
    int state = radio.receive(rx);
    if (state == RADIOLIB_ERR_NONE) {
      JsonDocument ack;
      if (!deserializeJson(ack, rx)) {
        const char* type = ack["type"] | "";
        int ackCnt = ack["cnt"] | -1;
        if (strcmp(type, "ack") == 0 && ackCnt == (int)expectedCnt) {
          gLastAckWaitMs = millis() - start;
          return true;
        }
      }
    }
    delay(10);
  }
  gLastAckWaitMs = timeoutMs;
  return false;
}

static void sendPacket() {
  gLastButton = digitalRead(BTN_PIN) == LOW ? 1 : 0;
  gPacketCount++;

  JsonDocument packet;
  packet["id"] = "LTD10-A";
  packet["cnt"] = gPacketCount;
  packet["btn"] = gLastButton;
  packet["msg"] = gLastButton ? "BTN_PRESSED" : "BTN_RELEASED";

  String payload;
  serializeJson(packet, payload);

  uint32_t txStart = millis();
  gLastTxState = radio.transmit(payload);
  uint32_t txDuration = millis() - txStart;

  gLastLinked = false;
  if (gLastTxState == RADIOLIB_ERR_NONE) {
    gLastLinked = waitForAck(gPacketCount, 1200);
  }

  JsonDocument out;
  out["type"] = "telemetry";
  out["node"] = "A";
  out["cnt"] = gPacketCount;
  out["btn"] = gLastButton;
  out["tx_ok"] = (gLastTxState == RADIOLIB_ERR_NONE);
  out["linked"] = gLastLinked;
  out["tx_ms"] = txDuration;
  out["ack_wait_ms"] = gLastAckWaitMs;
  out["rssi"] = radio.getRSSI();
  out["snr"] = radio.getSNR();
  emitJson(out);

  gLastTxMs = millis();
}

static void ackCommand(const char* cmd, bool ok, const char* message) {
  JsonDocument out;
  out["type"] = "cmd_ack";
  out["node"] = "A";
  out["cmd"] = cmd;
  out["ok"] = ok;
  out["message"] = message;
  emitJson(out);
}

static void handleCommandLine(const String& line) {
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

  if (strcmp(name, "tx_enable") == 0) {
    gTxEnabled = cmd["value"] | gTxEnabled;
    ackCommand(name, true, "ok");
    emitStatus("tx_enable");
    return;
  }

  if (strcmp(name, "tx_interval") == 0) {
    uint32_t value = cmd["ms"] | gTxIntervalMs;
    if (value < 100) value = 100;
    if (value > 60000) value = 60000;
    gTxIntervalMs = value;
    ackCommand(name, true, "ok");
    emitStatus("tx_interval");
    return;
  }

  if (strcmp(name, "rf_set") == 0) {
    if (!cmd["freq_mhz"].isNull()) gFreqMhz = cmd["freq_mhz"].as<float>();
    if (!cmd["sf"].isNull()) gSf = cmd["sf"].as<int>();
    if (!cmd["bw_khz"].isNull()) gBwKhz = cmd["bw_khz"].as<float>();
    if (!cmd["cr"].isNull()) gCr = cmd["cr"].as<int>();
    if (!cmd["tx_power"].isNull()) gTxPower = cmd["tx_power"].as<int>();
    bool ok = applyRadioConfig();
    ackCommand(name, ok, ok ? "ok" : "rf_apply_failed");
    emitStatus("rf_set");
    return;
  }

  if (strcmp(name, "send_now") == 0) {
    sendPacket();
    ackCommand(name, true, "ok");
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

static void pumpSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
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

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(BTN_PIN, INPUT_PULLUP);
  heltec_setup();

  int state = radio.begin();
  if (state != RADIOLIB_ERR_NONE) {
    JsonDocument out;
    out["type"] = "fatal";
    out["node"] = "A";
    out["where"] = "radio.begin";
    out["code"] = state;
    emitJson(out);
    while (true) {
      delay(250);
    }
  }

  if (!applyRadioConfig()) {
    JsonDocument out;
    out["type"] = "fatal";
    out["node"] = "A";
    out["where"] = "applyRadioConfig";
    out["code"] = -1;
    emitJson(out);
    while (true) {
      delay(250);
    }
  }

  emitStatus("boot");
}

void loop() {
  pumpSerialCommands();

  if (gTxEnabled && (millis() - gLastTxMs >= gTxIntervalMs)) {
    sendPacket();
  }
}