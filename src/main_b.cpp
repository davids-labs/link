#include <Arduino.h>
#include <heltec_unofficial.h>
#include <ArduinoJson.h>

static float gFreqMhz = 868.1;
static int gSf = 7;
static float gBwKhz = 125.0;
static int gCr = 5;
static int gTxPower = 14;

static uint32_t gRxCount = 0;
static uint32_t gLastCntFromA = 0;
static int gLastBtn = 0;
static int gLastAckState = RADIOLIB_ERR_NONE;
static bool gAckEnabled = true;

static String gLine;

static void emitJson(const JsonDocument& doc) {
	serializeJson(doc, Serial);
	Serial.println();
}

static void emitStatus(const char* reason) {
	JsonDocument out;
	out["type"] = "status";
	out["node"] = "B";
	out["reason"] = reason;
	out["uptime_ms"] = millis();
	out["rx_count"] = gRxCount;
	out["last_cnt"] = gLastCntFromA;
	out["last_btn"] = gLastBtn;
	out["ack_enabled"] = gAckEnabled;
	out["last_ack_state"] = gLastAckState;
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

static void ackCommand(const char* cmd, bool ok, const char* message) {
	JsonDocument out;
	out["type"] = "cmd_ack";
	out["node"] = "B";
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

	if (strcmp(name, "ack_enable") == 0) {
		gAckEnabled = cmd["value"] | gAckEnabled;
		ackCommand(name, true, "ok");
		emitStatus("ack_enable");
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

	heltec_setup();

	int state = radio.begin();
	if (state != RADIOLIB_ERR_NONE) {
		JsonDocument out;
		out["type"] = "fatal";
		out["node"] = "B";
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
		out["node"] = "B";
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

	String rx;
	int state = radio.receive(rx);
	if (state != RADIOLIB_ERR_NONE) {
		return;
	}

	JsonDocument packet;
	DeserializationError err = deserializeJson(packet, rx);
	if (err) {
		JsonDocument out;
		out["type"] = "rx_error";
		out["node"] = "B";
		out["error"] = err.c_str();
		out["raw"] = rx;
		emitJson(out);
		return;
	}

	gRxCount++;
	gLastCntFromA = packet["cnt"] | 0;
	gLastBtn = packet["btn"] | 0;

	if (gAckEnabled) {
		JsonDocument ack;
		ack["type"] = "ack";
		ack["from"] = "LTD10-B";
		ack["cnt"] = gLastCntFromA;
		String ackPayload;
		serializeJson(ack, ackPayload);
		gLastAckState = radio.transmit(ackPayload);
	}

	JsonDocument out;
	out["type"] = "rx";
	out["node"] = "B";
	out["rx_count"] = gRxCount;
	out["cnt"] = gLastCntFromA;
	out["btn"] = gLastBtn;
	out["msg"] = packet["msg"] | "";
	out["rssi"] = radio.getRSSI();
	out["snr"] = radio.getSNR();
	out["ack_sent"] = gAckEnabled;
	out["ack_ok"] = (gLastAckState == RADIOLIB_ERR_NONE);
	emitJson(out);
}
