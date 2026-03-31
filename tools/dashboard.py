import json
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports


class NodeConnection:
    def __init__(self, name, on_message):
        self.name = name
        self.on_message = on_message
        self.ser = None
        self.thread = None
        self.stop_event = threading.Event()

    def connect(self, port, baud=115200):
        self.disconnect()
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.2)
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def disconnect(self):
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=0.4)
        self.thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def send(self, payload):
        if not self.is_connected():
            return False
        line = json.dumps(payload, separators=(",", ":")) + "\n"
        self.ser.write(line.encode("utf-8"))
        return True

    def _reader(self):
        while not self.stop_event.is_set() and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="replace").strip()
            except Exception as e:
                self.on_message(self.name, {"type": "port_error", "error": str(e)})
                break
            if not line:
                continue
            try:
                obj = json.loads(line)
                if isinstance(obj, dict):
                    self.on_message(self.name, obj)
                else:
                    self.on_message(self.name, {"type": "text", "raw": line})
            except json.JSONDecodeError:
                self.on_message(self.name, {"type": "text", "raw": line})


class DashboardApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Heltec LoRa Dashboard")
        self.msg_queue = queue.Queue()

        self.node_a = NodeConnection("A", self._queue_message)
        self.node_b = NodeConnection("B", self._queue_message)

        self._build_ui()
        self._refresh_ports()
        self._tick()

    def _build_ui(self):
        frame_top = ttk.Frame(self.root, padding=8)
        frame_top.pack(fill=tk.X)

        ttk.Label(frame_top, text="Node A Port:").grid(row=0, column=0, sticky=tk.W)
        self.port_a = ttk.Combobox(frame_top, width=16, state="readonly")
        self.port_a.grid(row=0, column=1, padx=6)

        ttk.Label(frame_top, text="Node B Port:").grid(row=0, column=2, sticky=tk.W)
        self.port_b = ttk.Combobox(frame_top, width=16, state="readonly")
        self.port_b.grid(row=0, column=3, padx=6)

        ttk.Button(frame_top, text="Refresh Ports", command=self._refresh_ports).grid(row=0, column=4, padx=4)
        ttk.Button(frame_top, text="Connect", command=self._connect).grid(row=0, column=5, padx=4)
        ttk.Button(frame_top, text="Disconnect", command=self._disconnect).grid(row=0, column=6, padx=4)

        frame_controls = ttk.LabelFrame(self.root, text="Controls", padding=8)
        frame_controls.pack(fill=tk.X, padx=8, pady=4)

        self.tx_enabled = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame_controls, text="Node A TX Enabled", variable=self.tx_enabled,
                        command=self._set_tx_enable).grid(row=0, column=0, sticky=tk.W)

        ttk.Label(frame_controls, text="TX Interval (ms):").grid(row=0, column=1, sticky=tk.E)
        self.tx_interval = tk.StringVar(value="1000")
        ttk.Entry(frame_controls, textvariable=self.tx_interval, width=8).grid(row=0, column=2, padx=4)
        ttk.Button(frame_controls, text="Apply Interval", command=self._set_tx_interval).grid(row=0, column=3, padx=4)

        ttk.Button(frame_controls, text="Send Now", command=self._send_now).grid(row=0, column=4, padx=4)
        ttk.Button(frame_controls, text="Request Status", command=self._request_status).grid(row=0, column=5, padx=4)

        frame_rf = ttk.LabelFrame(self.root, text="RF Settings", padding=8)
        frame_rf.pack(fill=tk.X, padx=8, pady=4)

        self.rf_freq = tk.StringVar(value="868.1")
        self.rf_sf = tk.StringVar(value="7")
        self.rf_bw = tk.StringVar(value="125.0")
        self.rf_cr = tk.StringVar(value="5")
        self.rf_power = tk.StringVar(value="14")

        ttk.Label(frame_rf, text="Freq MHz").grid(row=0, column=0)
        ttk.Entry(frame_rf, textvariable=self.rf_freq, width=8).grid(row=0, column=1, padx=4)
        ttk.Label(frame_rf, text="SF").grid(row=0, column=2)
        ttk.Entry(frame_rf, textvariable=self.rf_sf, width=5).grid(row=0, column=3, padx=4)
        ttk.Label(frame_rf, text="BW kHz").grid(row=0, column=4)
        ttk.Entry(frame_rf, textvariable=self.rf_bw, width=8).grid(row=0, column=5, padx=4)
        ttk.Label(frame_rf, text="CR").grid(row=0, column=6)
        ttk.Entry(frame_rf, textvariable=self.rf_cr, width=5).grid(row=0, column=7, padx=4)
        ttk.Label(frame_rf, text="TX dBm").grid(row=0, column=8)
        ttk.Entry(frame_rf, textvariable=self.rf_power, width=6).grid(row=0, column=9, padx=4)

        ttk.Button(frame_rf, text="Apply RF to A+B", command=self._apply_rf).grid(row=0, column=10, padx=6)

        frame_status = ttk.LabelFrame(self.root, text="Live Status", padding=8)
        frame_status.pack(fill=tk.X, padx=8, pady=4)

        self.status_a = tk.StringVar(value="Node A: disconnected")
        self.status_b = tk.StringVar(value="Node B: disconnected")
        ttk.Label(frame_status, textvariable=self.status_a).pack(anchor=tk.W)
        ttk.Label(frame_status, textvariable=self.status_b).pack(anchor=tk.W)

        frame_log = ttk.LabelFrame(self.root, text="Event Log", padding=8)
        frame_log.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

        self.log = tk.Text(frame_log, height=18, wrap=tk.NONE)
        self.log.pack(fill=tk.BOTH, expand=True)

    def _queue_message(self, node, msg):
        self.msg_queue.put((node, msg))

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_a["values"] = ports
        self.port_b["values"] = ports
        if ports:
            if not self.port_a.get():
                self.port_a.set(ports[0])
            if not self.port_b.get():
                self.port_b.set(ports[min(1, len(ports) - 1)])

    def _connect(self):
        try:
            self.node_a.connect(self.port_a.get())
            self._log("SYS", f"Connected Node A on {self.port_a.get()}")
        except Exception as e:
            self._log("ERR", f"Node A connect failed: {e}")

        try:
            self.node_b.connect(self.port_b.get())
            self._log("SYS", f"Connected Node B on {self.port_b.get()}")
        except Exception as e:
            self._log("ERR", f"Node B connect failed: {e}")

        self._request_status()

    def _disconnect(self):
        self.node_a.disconnect()
        self.node_b.disconnect()
        self.status_a.set("Node A: disconnected")
        self.status_b.set("Node B: disconnected")
        self._log("SYS", "Disconnected both ports")

    def _set_tx_enable(self):
        self.node_a.send({"cmd": "tx_enable", "value": bool(self.tx_enabled.get())})

    def _set_tx_interval(self):
        try:
            ms = int(self.tx_interval.get())
        except ValueError:
            self._log("ERR", "Invalid TX interval")
            return
        self.node_a.send({"cmd": "tx_interval", "ms": ms})

    def _send_now(self):
        self.node_a.send({"cmd": "send_now"})

    def _request_status(self):
        self.node_a.send({"cmd": "status"})
        self.node_b.send({"cmd": "status"})

    def _apply_rf(self):
        try:
            payload = {
                "cmd": "rf_set",
                "freq_mhz": float(self.rf_freq.get()),
                "sf": int(self.rf_sf.get()),
                "bw_khz": float(self.rf_bw.get()),
                "cr": int(self.rf_cr.get()),
                "tx_power": int(self.rf_power.get()),
            }
        except ValueError:
            self._log("ERR", "Invalid RF setting values")
            return

        self.node_a.send(payload)
        self.node_b.send(payload)

    def _tick(self):
        try:
            while True:
                node, msg = self.msg_queue.get_nowait()
                self._handle_message(node, msg)
        except queue.Empty:
            pass

        self.root.after(50, self._tick)

    def _handle_message(self, node, msg):
        msg_type = msg.get("type", "unknown")
        self._log(node, json.dumps(msg, separators=(",", ":")))

        if msg_type == "status":
            if node == "A":
                self.status_a.set(
                    f"Node A: cnt={msg.get('cnt', 0)} btn={msg.get('btn', 0)} "
                    f"linked={msg.get('last_linked', False)} txInt={msg.get('tx_interval_ms', 0)}ms"
                )
            if node == "B":
                self.status_b.set(
                    f"Node B: rx={msg.get('rx_count', 0)} lastCnt={msg.get('last_cnt', 0)} "
                    f"btn={msg.get('last_btn', 0)} ack={msg.get('ack_enabled', False)}"
                )

        if msg_type == "telemetry" and node == "A":
            self.status_a.set(
                f"Node A: cnt={msg.get('cnt', 0)} btn={msg.get('btn', 0)} "
                f"tx_ok={msg.get('tx_ok', False)} linked={msg.get('linked', False)} "
                f"rssi={msg.get('rssi', 0):.1f}"
            )

        if msg_type == "rx" and node == "B":
            self.status_b.set(
                f"Node B: rx={msg.get('rx_count', 0)} cnt={msg.get('cnt', 0)} "
                f"btn={msg.get('btn', 0)} rssi={msg.get('rssi', 0):.1f}"
            )

    def _log(self, who, text):
        timestamp = time.strftime("%H:%M:%S")
        self.log.insert(tk.END, f"[{timestamp}] [{who}] {text}\n")
        self.log.see(tk.END)


if __name__ == "__main__":
    root = tk.Tk()
    root.geometry("1100x720")
    app = DashboardApp(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app._disconnect(), root.destroy()))
    root.mainloop()
