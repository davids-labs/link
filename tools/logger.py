from __future__ import annotations

import argparse
import datetime as dt
import json
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
except ModuleNotFoundError:
    serial = None


def _serial_errors():
    if serial is None:
        return (OSError,)
    return (serial.SerialException, OSError)


def list_ports() -> list[str]:
    if serial is None:
        raise SystemExit("pyserial is not installed. Run `py -3 -m pip install -r requirements.txt` first.")
    return [port.device for port in serial.tools.list_ports.comports()]


def choose_port(explicit: str | None) -> str:
    if explicit:
        ports = list_ports()
        if explicit not in ports:
            joined = ", ".join(ports) if ports else "none"
            raise SystemExit(f"Requested port {explicit} not found. Available ports: {joined}")
        return explicit

    ports = list_ports()
    if len(ports) == 1:
        return ports[0]

    if not ports:
        raise SystemExit("No serial ports found. Pass --port once Node B is connected.")

    joined = ", ".join(ports)
    raise SystemExit(f"Multiple serial ports found ({joined}). Pass --port to choose Node B.")


def rotate_file(base_dir: Path, current_day: str | None, handle):
    today = dt.date.today().isoformat()
    if current_day == today and handle is not None:
        return current_day, handle

    if handle is not None:
        handle.close()

    base_dir.mkdir(parents=True, exist_ok=True)
    path = base_dir / f"{today}.jsonl"
    return today, path.open("a", encoding="utf-8")


def normalize_record(raw_line: str, port: str) -> dict:
    try:
        payload = json.loads(raw_line)
    except json.JSONDecodeError:
        payload = {"type": "text", "raw": raw_line}

    if not isinstance(payload, dict):
        payload = {"type": "text", "raw": raw_line}

    payload["_logger_ts"] = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    payload["_port"] = port
    return payload


def run_logger(port: str, baud: int, logs_dir: Path) -> int:
    if serial is None:
        raise SystemExit("pyserial is not installed. Run `py -3 -m pip install -r requirements.txt` first.")

    current_day = None
    log_handle = None

    try:
        with serial.Serial(port=port, baudrate=baud, timeout=0.5) as ser:
            print(f"Listening to Node B on {port} at {baud} baud")
            while True:
                current_day, log_handle = rotate_file(logs_dir, current_day, log_handle)
                line = ser.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                record = normalize_record(line, port)
                log_handle.write(json.dumps(record, separators=(",", ":")) + "\n")
                log_handle.flush()
                print(json.dumps(record, separators=(",", ":")))
    except _serial_errors() as exc:
        raise SystemExit(f"Serial error on {port}: {exc}")
    except KeyboardInterrupt:
        print("Logger stopped")
        return 0
    finally:
        if log_handle is not None:
            log_handle.close()

    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Append Node B serial JSON events to daily JSONL files.")
    parser.add_argument("--port", help="Serial port for the USB-connected Node B Heltec")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--logs-dir", default="logs", help="Directory for daily JSONL archives")
    parser.add_argument("--list-ports", action="store_true", help="List serial ports and exit")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list_ports:
        ports = list_ports()
        if not ports:
            print("No serial ports found")
            return 0
        for port in ports:
            print(port)
        return 0

    port = choose_port(args.port)
    logs_dir = Path(args.logs_dir)
    return run_logger(port, args.baud, logs_dir)


if __name__ == "__main__":
    raise SystemExit(main())
