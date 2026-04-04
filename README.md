# LINK Flood Monitor

Three-device flood monitor for:

- `sensor_s3`: nearby ESP32-S3 flood probe using a two-wire wet/dry sensor over BLE GATT
- `node_a`: remote Heltec LoRa bridge that reads the BLE probe and forwards state over LoRa
- `node_b`: USB-connected Heltec receiver that hosts the dashboard over Wi-Fi or fallback AP

## PlatformIO environments

- `node_a`
- `node_b`
- `sensor_s3`

## Node B dashboard

`node_b` serves the dashboard itself. Flash the firmware, then upload the filesystem image for the `data/node_b` assets.

## PC-side logging

The PC helper is now a serial JSONL logger, not a web dashboard.

Examples:

```bash
python tools/dashboard.py --list-ports
python tools/dashboard.py --port COM7
```

Logs are written to `logs/YYYY-MM-DD.jsonl`.
