# Python Modbus Telemetry Logger

A resilient, zero-Modbus-library **Python 3.9+** utility for polling **Modbus RTU** (RS485) and **Modbus TCP** devices and storing time-series data in **daily rotating CSV files**—designed for HVAC chillers, boilers, VFDs, energy meters, and industrial gateways running on Windows or Linux.

Rather than relying on high-level Modbus wrappers whose APIs shift across major releases, this logger builds and verifies raw Function Code `0x03` (Read Holding Registers) frames directly. A built-in plant-room simulator (`--mode sim`) lets you test the full encoding, decoding, retry, and CSV logging pipeline immediately without physical RS485 hardware.

---

## Key Features

- **Zero external Modbus dependencies:** Pure Python standard library for `--mode sim` and `--mode tcp`; only **`pyserial`** is needed for serial RS485 (`--mode rtu`).
- **Config-driven register map (`JSON`):** Define hex or decimal PDU addresses, scaling factors, units, signed/unsigned 16-bit and 32-bit types, and `float32` word order (`big` = ABCD, `little` = CDAB).
- **Fault-tolerant polling:** Handles CRC-16 mismatches, partial reads, USB-RS485 latency gaps, TCP auto-reconnect, bounded retries with backoff, and exception-aware skips (`0x83` replies are not needlessly retried).
- **No silent row loss:** Logs `OK`, `PARTIAL`, or `ERROR` status per cycle, flushes each CSV row immediately, rotates telemetry daily (`telemetry_YYYY-MM-DD.csv`), and rotates diagnostic logs via `RotatingFileHandler`.
- **Clean shutdown & burst protection:** Handles `SIGINT`/`SIGTERM` gracefully and avoids catch-up polling bursts after slow timeouts.

---

## Quick Start

### 1. Run Immediately with the Built-In Simulator (No Hardware Required)

```bash
python modbus_logger.py --cycles 5 --interval 1.0
```

This creates `logs/telemetry_YYYY-MM-DD.csv` and `logs/logger.log` using the sample chiller register map (`registers.example.json`).

### 2. Poll an RS485 Modbus RTU Device

Install `pyserial` first:

```bash
pip install -r requirements.txt
```

Then run against your USB-to-RS485 adapter:

```bash
# Windows
python modbus_logger.py --mode rtu --port COM3 --baud 9600 --parity N --stopbits 1 --unit-id 1 --interval 5

# Linux
python modbus_logger.py --mode rtu --port /dev/ttyUSB0 --baud 9600 --parity E --stopbits 1 --unit-id 4 --interval 5
```

### 3. Poll a Modbus TCP Device or Gateway

```bash
python modbus_logger.py --mode tcp --host 192.168.1.50 --tcp-port 502 --unit-id 1 --interval 5
```

---

## CLI Options

| Flag | Default | Description |
| --- | --- | --- |
| `--mode` | `sim` | Transport mode: `sim`, `rtu`, or `tcp` |
| `--config` | `registers.example.json` | Path to JSON holding-register map |
| `--output-dir` | `logs` | Directory for daily CSV telemetry files |
| `--log-file` | `logs/logger.log` | Path to rotating diagnostic log (2 MB × 3 backups) |
| `--unit-id` | `1` | Slave/unit ID (`1..247` RTU, `0..255` TCP/sim) |
| `--interval` | `2.0` | Poll interval in seconds (`>= 0.2`) |
| `--timeout` | `0.5` | Per-register response timeout in seconds |
| `--retries` | `2` | Extra retry attempts on timeout/CRC/TCP error |
| `--cycles` | `0` | Number of cycles to run (`0` = run until `Ctrl+C`) |
| `--port` / `--baud` / `--parity` / `--stopbits` | `""` / `9600` / `N` / `1` | Serial settings for `--mode rtu` |
| `--host` / `--tcp-port` | `127.0.0.1` / `502` | Endpoint settings for `--mode tcp` |
| `--verbose` | `False` | Enable per-retry debug logging |

---

## Register Map Format

Each entry in `registers.example.json` describes one holding register (0-based PDU address):

```json
{
  "name": "active_power",
  "address": "0x0010",
  "data_type": "float32",
  "word_order": "big",
  "scale": 1.0,
  "unit": "kW"
}
```

- Supported `data_type` values: `uint16`, `int16`, `uint32`, `int32`, `float32`.
- Use `"word_order": "little"` (CDAB) if a 32-bit value from a meter or VFD reads as nonsense when using `"big"` (ABCD).

---

## Example Output *(Illustrative)*

Terminal log from `--mode sim --cycles 3 --interval 1.0`:

```text
2026-12-17 18:10:00 | INFO    | Started Modbus logger | mode=sim | unit_id=1 | registers=8 | interval=1.0s | output=logs
2026-12-17 18:10:00 | INFO    | Cycle #1 | OK | 112 ms | errors=0 | chilled_water_supply_temp=7.1C, chilled_water_return_temp=12.6C, ambient_temp=32.7C, compressor_current=50.4A -> telemetry_2026-12-17.csv
2026-12-17 18:10:01 | INFO    | Cycle #2 | OK | 104 ms | errors=0 | chilled_water_supply_temp=7.2C, chilled_water_return_temp=12.5C, ambient_temp=32.6C, compressor_current=50.1A -> telemetry_2026-12-17.csv
2026-12-17 18:10:02 | INFO    | Cycle #3 | OK | 108 ms | errors=0 | chilled_water_supply_temp=7.2C, chilled_water_return_temp=12.4C, ambient_temp=32.5C, compressor_current=49.8A -> telemetry_2026-12-17.csv
2026-12-17 18:10:02 | INFO    | Stopped | cycles=3 | reads=24 | ok=24 (100.0%) | exceptions=0 | comm_errors=0
```

---

## Field Notes: Reliable RS485 Logging

- Use an **isolated USB-to-RS485 converter** when connecting a PC or gateway to plant-room panels with differing ground potentials.
- Keep `120 Ω` termination resistors at the **two physical ends** of the bus only and verify fail-safe biasing if idle CRC errors appear.
- Prefer polling slower non-critical meters at `5–60 s` intervals so other BMS masters or local HMIs are not starved on a half-duplex bus.

---

## Companion Hardware Repository

- [esp32-modbus-rtu-scanner](https://github.com/zayerhadi/esp32-modbus-rtu-scanner) — Zero-dependency ESP32 / ESP32-S3 C++ bus scanner for discovering active Modbus RTU slave IDs in the field.

---

## Safety & License

- Performs **read-only FC `0x03`** polling; verify site safety interlocks and commissioning schedules before connecting to live equipment.
- Released under the **MIT License**.

---

## Author

**Hadi Zayer** — Industrial IoT & Modbus Developer (14+ years field experience in commercial HVAC chillers, plant rooms, and industrial electrical controls)
- GitHub: [github.com/zayerhadi](https://github.com/zayerhadi)
- LinkedIn: [linkedin.com/in/hadi-zayer](https://www.linkedin.com/in/hadi-zayer)
