import json
import threading
import time
from collections import deque

from flask import Flask, jsonify, render_template, request
import serial
import serial.tools.list_ports


class EventBus:
    def __init__(self, maxlen=500):
        self._events = deque(maxlen=maxlen)
        self._next_id = 1
        self._lock = threading.Lock()

    def add(self, node, payload):
        with self._lock:
            event = {
                "id": self._next_id,
                "ts": time.time(),
                "node": node,
                "payload": payload,
            }
            self._next_id += 1
            self._events.append(event)
            return event

    def since(self, last_id):
        with self._lock:
            return [e for e in self._events if e["id"] > last_id]


class NodeConnection:
    def __init__(self, name, event_bus):
        self.name = name
        self.event_bus = event_bus
        self.ser = None
        self.thread = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.port = None

        self.last_status = {
            "connected": False,
            "node": name,
            "port": None,
            "last": None,
            "updated_at": 0,
        }

    def connect(self, port, baud=115200):
        self.disconnect()
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.2)
        self.port = port
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        with self.lock:
            self.last_status["connected"] = True
            self.last_status["port"] = port
            self.last_status["updated_at"] = time.time()

    def disconnect(self):
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=0.5)
        self.thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        with self.lock:
            self.last_status["connected"] = False
            self.last_status["port"] = None
            self.last_status["updated_at"] = time.time()

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def send(self, payload):
        if not self.is_connected():
            return False, "not_connected"
        try:
            line = json.dumps(payload, separators=(",", ":")) + "\n"
            self.ser.write(line.encode("utf-8"))
            return True, "ok"
        except Exception as e:
            return False, str(e)

    def _reader(self):
        while not self.stop_event.is_set() and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="replace").strip()
            except Exception as e:
                self.event_bus.add(self.name, {"type": "port_error", "error": str(e)})
                break

            if not line:
                continue

            try:
                msg = json.loads(line)
                if not isinstance(msg, dict):
                    msg = {"type": "text", "raw": line}
            except json.JSONDecodeError:
                msg = {"type": "text", "raw": line}

            with self.lock:
                self.last_status["last"] = msg
                self.last_status["updated_at"] = time.time()

            self.event_bus.add(self.name, msg)


app = Flask(__name__)
events = EventBus(maxlen=1500)
node_a = NodeConnection("A", events)
node_b = NodeConnection("B", events)


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/ports")
def api_ports():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    return jsonify({"ports": ports})


@app.post("/api/connect")
def api_connect():
    body = request.get_json(force=True)
    node = body.get("node")
    port = body.get("port")
    if node not in ("A", "B"):
        return jsonify({"ok": False, "error": "invalid_node"}), 400
    if not port:
        return jsonify({"ok": False, "error": "missing_port"}), 400

    target = node_a if node == "A" else node_b
    try:
        target.connect(port)
    except Exception as e:
        return jsonify({"ok": False, "error": str(e)}), 500

    return jsonify({"ok": True})


@app.post("/api/disconnect")
def api_disconnect():
    body = request.get_json(silent=True) or {}
    node = body.get("node")
    if node == "A":
        node_a.disconnect()
    elif node == "B":
        node_b.disconnect()
    else:
        node_a.disconnect()
        node_b.disconnect()
    return jsonify({"ok": True})


@app.post("/api/cmd")
def api_cmd():
    body = request.get_json(force=True)
    node = body.get("node")
    payload = body.get("payload")
    if node not in ("A", "B"):
        return jsonify({"ok": False, "error": "invalid_node"}), 400
    if not isinstance(payload, dict):
        return jsonify({"ok": False, "error": "invalid_payload"}), 400

    target = node_a if node == "A" else node_b
    ok, message = target.send(payload)
    return jsonify({"ok": ok, "message": message})


@app.get("/api/state")
def api_state():
    return jsonify({
        "nodeA": node_a.last_status,
        "nodeB": node_b.last_status,
    })


@app.get("/api/events")
def api_events():
    try:
        last_id = int(request.args.get("last_id", "0"))
    except ValueError:
        last_id = 0
    return jsonify({"events": events.since(last_id)})


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=8080, debug=False)
