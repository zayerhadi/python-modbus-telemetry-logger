#!/usr/bin/env python3
"""
Industrial Python Modbus RTU/TCP Telemetry Logger.

Polls Modbus holding registers (Function Code 0x03) over RS485 RTU, Modbus TCP,
or a built-in HVAC plant-room simulator, writing daily rotating CSV files with
retry handling, CRC-16 validation, configurable word order, and clean shutdown.

Author: Hadi Zayer (https://github.com/zayerhadi)
License: MIT
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import logging
from logging.handlers import RotatingFileHandler
import math
from pathlib import Path
import random
import signal
import socket
import struct
import sys
import time
from typing import Any, Protocol

FC_READ_HOLDING = 0x03
REG_SIZES: dict[str, int] = {
    "uint16": 1,
    "int16": 1,
    "uint32": 2,
    "int32": 2,
    "float32": 2,
}

EXCEPTION_TEXT: dict[int, str] = {
    0x01: "Illegal Function",
    0x02: "Illegal Data Address",
    0x03: "Illegal Data Value",
    0x04: "Slave Device Failure",
    0x06: "Slave Device Busy",
}


class ModbusCommError(Exception):
    """Raised on timeout, framing error, CRC mismatch, or transport failure."""


class ModbusExceptionError(ModbusCommError):
    """Raised when a live Modbus device returns an exception frame."""

    def __init__(self, code: int) -> None:
        self.code = code
        desc = EXCEPTION_TEXT.get(code, "Other Exception")
        super().__init__(f"Modbus Exception 0x{code:02X} ({desc})")


@dataclass(frozen=True)
class RegisterDef:
    name: str
    address: int
    data_type: str = "uint16"
    scale: float = 1.0
    unit: str = ""
    word_order: str = "big"  # "big" = ABCD, "little" = CDAB (word-swapped)

    @property
    def count(self) -> int:
        return REG_SIZES[self.data_type]

    @property
    def csv_column(self) -> str:
        return f"{self.name} ({self.unit})" if self.unit else self.name


class ModbusClient(Protocol):
    def read_holding_registers(self, unit_id: int, address: int, count: int) -> list[int]: ...
    def close(self) -> None: ...


def modbus_crc16(data: bytes) -> int:
    """Compute standard Modbus RTU CRC-16 (polynomial 0xA001)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def parse_int(value: Any, field: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"Field '{field}' must be an integer, not boolean.")
    if isinstance(value, int):
        return value
    if isinstance(value, str):
        return int(value.strip(), 0)
    raise ValueError(f"Field '{field}' must be an int or hex string (e.g. '0x0010').")


def load_register_map(config_path: Path) -> list[RegisterDef]:
    raw = json.loads(config_path.read_text(encoding="utf-8"))
    items = raw.get("registers", raw) if isinstance(raw, dict) else raw
    if not isinstance(items, list) or not items:
        raise ValueError("Register map must contain a non-empty 'registers' list.")

    regs: list[RegisterDef] = []
    seen_names: set[str] = set()
    for idx, entry in enumerate(items):
        if not isinstance(entry, dict):
            raise ValueError(f"Register entry #{idx} must be a JSON object.")

        name = str(entry.get("name", "")).strip()
        if not name:
            raise ValueError(f"Register entry #{idx} is missing a non-empty 'name'.")
        if name in seen_names:
            raise ValueError(f"Duplicate register name: '{name}'.")
        seen_names.add(name)

        address = parse_int(entry.get("address"), f"{name}.address")
        if not (0 <= address <= 0xFFFF):
            raise ValueError(f"Register '{name}' address out of range (0..65535): {address}")

        data_type = str(entry.get("data_type", "uint16")).lower().strip()
        if data_type not in REG_SIZES:
            raise ValueError(f"Unsupported data_type '{data_type}' for '{name}'.")

        word_order = str(entry.get("word_order", "big")).lower().strip()
        if word_order not in ("big", "little"):
            raise ValueError(f"Invalid word_order '{word_order}' for '{name}' (use 'big' or 'little').")

        scale = float(entry.get("scale", 1.0))
        if not math.isfinite(scale) or scale == 0.0:
            raise ValueError(f"Scale for '{name}' must be a non-zero finite number.")

        unit = str(entry.get("unit", "")).strip()
        regs.append(RegisterDef(name, address, data_type, scale, unit, word_order))

    return regs


def decode_registers(regs: list[int], reg_def: RegisterDef) -> int | float | None:
    if reg_def.data_type == "uint16":
        raw_val: int | float = regs[0]
    elif reg_def.data_type == "int16":
        raw_val = struct.unpack(">h", struct.pack(">H", regs[0]))[0]
    else:
        pair = (regs[0], regs[1]) if reg_def.word_order == "big" else (regs[1], regs[0])
        raw_bytes = struct.pack(">HH", pair[0], pair[1])
        if reg_def.data_type == "uint32":
            raw_val = struct.unpack(">I", raw_bytes)[0]
        elif reg_def.data_type == "int32":
            raw_val = struct.unpack(">i", raw_bytes)[0]
        else:
            raw_val = struct.unpack(">f", raw_bytes)[0]

    scaled = raw_val * reg_def.scale
    if not math.isfinite(scaled):
        return None
    if reg_def.scale == 1.0 and isinstance(raw_val, int):
        return raw_val
    return round(float(scaled), 3)


def encode_for_sim(eng_value: float, reg_def: RegisterDef) -> list[int]:
    raw_val = eng_value / reg_def.scale
    if reg_def.data_type == "uint16":
        return [max(0, min(65535, int(round(raw_val))))]
    if reg_def.data_type == "int16":
        clamped = max(-32768, min(32767, int(round(raw_val))))
        return [struct.unpack(">H", struct.pack(">h", clamped))[0]]
    if reg_def.data_type == "uint32":
        raw_bytes = struct.pack(">I", max(0, min(0xFFFFFFFF, int(round(raw_val)))))
    elif reg_def.data_type == "int32":
        raw_bytes = struct.pack(">i", max(-0x80000000, min(0x7FFFFFFF, int(round(raw_val)))))
    else:
        raw_bytes = struct.pack(">f", float(raw_val))

    hi, lo = struct.unpack(">HH", raw_bytes)
    return [hi, lo] if reg_def.word_order == "big" else [lo, hi]


class ModbusRTUClient:
    """Minimal RS485 Modbus RTU master using pyserial with spec-aware t3.5 gaps."""

    def __init__(self, port: str, baudrate: int, parity: str, stopbits: int, timeout: float) -> None:
        try:
            import serial  # type: ignore[import-untyped]
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is required for --mode rtu. Install it with: pip install -r requirements.txt"
            ) from exc

        parity_map = {
            "N": serial.PARITY_NONE,
            "E": serial.PARITY_EVEN,
            "O": serial.PARITY_ODD,
        }
        stop_map = {1: serial.STOPBITS_ONE, 2: serial.STOPBITS_TWO}

        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=parity_map[parity],
            stopbits=stop_map[stopbits],
            timeout=0.02,
            write_timeout=timeout,
        )
        self._timeout = timeout
        self._silent_s = 0.00175 if baudrate > 19200 else (11.0 / baudrate) * 3.5
        # Guard window accommodates USB-RS485 adapter latency timers
        self._inter_frame_gap_s = max(self._silent_s * 2.0, 0.03)
        self._last_activity = time.monotonic()

    def _wait_silent(self) -> None:
        elapsed = time.monotonic() - self._last_activity
        if elapsed < self._silent_s:
            time.sleep(self._silent_s - elapsed)

    def read_holding_registers(self, unit_id: int, address: int, count: int) -> list[int]:
        if not (1 <= count <= 125):
            raise ValueError("Register count must be between 1 and 125.")

        body = struct.pack(">BBHH", unit_id, FC_READ_HOLDING, address, count)
        frame = body + struct.pack("<H", modbus_crc16(body))
        normal_len = 5 + (2 * count)

        self._wait_silent()
        self._ser.reset_input_buffer()
        self._ser.write(frame)
        self._ser.flush()

        buf = bytearray()
        deadline = time.monotonic() + self._timeout
        last_rx = 0.0
        expected_len: int | None = None

        try:
            while time.monotonic() < deadline:
                waiting = self._ser.in_waiting
                chunk = self._ser.read(max(1, waiting))
                if chunk:
                    buf.extend(chunk)
                    last_rx = time.monotonic()
                    if expected_len is None and len(buf) >= 2:
                        if buf[1] == (FC_READ_HOLDING | 0x80):
                            expected_len = 5
                        elif buf[1] == FC_READ_HOLDING:
                            expected_len = normal_len
                    if expected_len is not None and len(buf) >= expected_len:
                        break
                elif buf and (time.monotonic() - last_rx) >= self._inter_frame_gap_s:
                    break
        finally:
            self._last_activity = last_rx if buf else time.monotonic()

        if not buf:
            raise ModbusCommError("RTU timeout (no response bytes).")
        if len(buf) < 5:
            raise ModbusCommError(f"Short RTU frame ({len(buf)} bytes).")

        recv_crc = struct.unpack("<H", buf[-2:])[0]
        calc_crc = modbus_crc16(bytes(buf[:-2]))
        if recv_crc != calc_crc:
            raise ModbusCommError(f"CRC mismatch (got 0x{recv_crc:04X}, expected 0x{calc_crc:04X}).")

        if buf[0] != unit_id:
            raise ModbusCommError(f"Unexpected unit ID {buf[0]} (expected {unit_id}).")

        if buf[1] == (FC_READ_HOLDING | 0x80) and len(buf) == 5:
            raise ModbusExceptionError(buf[2])

        if buf[1] == FC_READ_HOLDING and len(buf) == normal_len and buf[2] == 2 * count:
            return list(struct.unpack(f">{count}H", buf[3 : 3 + 2 * count]))

        raise ModbusCommError(f"Unexpected RTU frame format (len={len(buf)}, fc=0x{buf[1]:02X}).")

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()


class ModbusTCPClient:
    """Pure-stdlib Modbus TCP client with automatic reconnect on socket errors."""

    def __init__(self, host: str, port: int, timeout: float) -> None:
        self._host = host
        self._port = port
        self._timeout = timeout
        self._sock: socket.socket | None = None
        self._tx_id = 0

    def _connect(self) -> socket.socket:
        if self._sock is None:
            self._sock = socket.create_connection((self._host, self._port), timeout=self._timeout)
            self._sock.settimeout(self._timeout)
        return self._sock

    def _recv_exact(self, sock: socket.socket, size: int) -> bytes:
        buf = bytearray()
        while len(buf) < size:
            chunk = sock.recv(size - len(buf))
            if not chunk:
                raise ModbusCommError("TCP connection closed by peer.")
            buf.extend(chunk)
        return bytes(buf)

    def read_holding_registers(self, unit_id: int, address: int, count: int) -> list[int]:
        if not (1 <= count <= 125):
            raise ValueError("Register count must be between 1 and 125.")

        self._tx_id = (self._tx_id + 1) & 0xFFFF
        tx_id = self._tx_id
        pdu = struct.pack(">BHH", FC_READ_HOLDING, address, count)
        mbap = struct.pack(">HHHB", tx_id, 0, len(pdu) + 1, unit_id)

        try:
            sock = self._connect()
            sock.sendall(mbap + pdu)

            header = self._recv_exact(sock, 7)
            resp_tx, proto, length, resp_uid = struct.unpack(">HHHB", header)
            if resp_tx != tx_id or proto != 0 or resp_uid != unit_id:
                raise ModbusCommError("TCP MBAP header mismatch.")
            if not (2 <= length <= 254):
                raise ModbusCommError(f"Invalid TCP MBAP length: {length}.")

            resp_pdu = self._recv_exact(sock, length - 1)
        except OSError as exc:
            self.close()
            raise ModbusCommError(f"TCP I/O error: {exc}") from exc
        except ModbusCommError:
            self.close()
            raise

        if resp_pdu[0] == (FC_READ_HOLDING | 0x80) and len(resp_pdu) == 2:
            raise ModbusExceptionError(resp_pdu[1])

        expected_pdu_len = 2 + (2 * count)
        if resp_pdu[0] == FC_READ_HOLDING and len(resp_pdu) == expected_pdu_len and resp_pdu[1] == 2 * count:
            return list(struct.unpack(f">{count}H", resp_pdu[2:]))

        raise ModbusCommError(f"Unexpected TCP PDU format (len={len(resp_pdu)}, fc=0x{resp_pdu[0]:02X}).")

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None


class SimulatedModbusClient:
    """In-memory HVAC plant-room simulator exercising the full encode/decode pipeline."""

    def __init__(self, registers: list[RegisterDef]) -> None:
        self._by_addr = {reg.address: reg for reg in registers}
        self._t0 = time.monotonic()

    def _sample_value(self, reg: RegisterDef) -> float:
        t = time.monotonic() - self._t0
        wave = math.sin(t / 18.0 + (reg.address * 0.7))
        name_l = reg.name.lower()
        unit = reg.unit

        if unit == "C":
            if "return" in name_l:
                return 12.4 + 0.6 * wave + random.uniform(-0.1, 0.1)
            if "ambient" in name_l or "outdoor" in name_l:
                return 31.5 + 1.2 * wave + random.uniform(-0.15, 0.15)
            return 7.1 + 0.4 * wave + random.uniform(-0.08, 0.08)
        if unit == "A":
            return 48.0 + 3.5 * wave + random.uniform(-0.4, 0.4)
        if unit == "bar":
            return 8.2 + 0.35 * wave + random.uniform(-0.04, 0.04)
        if unit == "Hz":
            return 46.5 + 2.5 * wave + random.uniform(-0.1, 0.1)
        if unit == "kW":
            return 24.8 + 2.2 * wave + random.uniform(-0.2, 0.2)
        if unit == "V":
            return 400.0 + 4.0 * wave + random.uniform(-0.5, 0.5)
        if unit == "%":
            return 68.0 + 8.0 * wave + random.uniform(-0.5, 0.5)
        if "status" in name_l:
            return 1.0
        return 50.0 + 5.0 * wave

    def read_holding_registers(self, unit_id: int, address: int, count: int) -> list[int]:
        time.sleep(random.uniform(0.008, 0.02))
        reg = self._by_addr.get(address)
        if reg is None or reg.count != count:
            raise ModbusExceptionError(0x02)
        return encode_for_sim(self._sample_value(reg), reg)

    def close(self) -> None:
        return None


def setup_logging(log_file: Path, verbose: bool) -> logging.Logger:
    log_file.parent.mkdir(parents=True, exist_ok=True)
    logger = logging.getLogger("modbus_logger")
    logger.setLevel(logging.DEBUG if verbose else logging.INFO)
    logger.handlers.clear()

    fmt = logging.Formatter("%(asctime)s | %(levelname)-7s | %(message)s", "%Y-%m-%d %H:%M:%S")
    console = logging.StreamHandler(sys.stdout)
    console.setFormatter(fmt)
    logger.addHandler(console)

    file_handler = RotatingFileHandler(
        log_file, maxBytes=2 * 1024 * 1024, backupCount=3, encoding="utf-8"
    )
    file_handler.setFormatter(fmt)
    logger.addHandler(file_handler)
    return logger


def append_csv_row(
    output_dir: Path,
    dt_utc: datetime,
    headers: list[str],
    row: list[Any],
) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / f"telemetry_{dt_utc.strftime('%Y-%m-%d')}.csv"
    needs_header = not csv_path.exists() or csv_path.stat().st_size == 0

    with csv_path.open("a", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        if needs_header:
            writer.writerow(headers)
        writer.writerow(row)
        fh.flush()
    return csv_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Log Modbus RTU/TCP holding registers to daily rotating CSV files."
    )
    parser.add_argument("--mode", choices=("sim", "rtu", "tcp"), default="sim")
    parser.add_argument("--config", type=Path, default=Path("registers.example.json"))
    parser.add_argument("--output-dir", type=Path, default=Path("logs"))
    parser.add_argument("--log-file", type=Path, default=Path("logs/logger.log"))
    parser.add_argument("--unit-id", type=int, default=1)
    parser.add_argument("--interval", type=float, default=2.0, help="Poll interval in seconds.")
    parser.add_argument("--timeout", type=float, default=0.5, help="Per-request timeout in seconds.")
    parser.add_argument("--retries", type=int, default=2, help="Extra retries on comm errors.")
    parser.add_argument("--cycles", type=int, default=0, help="0 = run until Ctrl+C.")

    # RTU options
    parser.add_argument("--port", type=str, default="", help="Serial port (e.g. COM3 or /dev/ttyUSB0).")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--parity", choices=("N", "E", "O"), default="N")
    parser.add_argument("--stopbits", type=int, choices=(1, 2), default=1)

    # TCP options
    parser.add_argument("--host", type=str, default="127.0.0.1")
    parser.add_argument("--tcp-port", type=int, default=502)

    parser.add_argument("--verbose", action="store_true")
    return parser.parse_args()


def build_client(args: argparse.Namespace, registers: list[RegisterDef]) -> ModbusClient:
    if args.mode == "sim":
        return SimulatedModbusClient(registers)
    if args.mode == "tcp":
        return ModbusTCPClient(args.host, args.tcp_port, args.timeout)
    if not args.port:
        raise ValueError("--port is required when --mode rtu is selected.")
    return ModbusRTUClient(args.port, args.baud, args.parity, args.stopbits, args.timeout)


def main() -> int:
    args = parse_args()

    if args.interval < 0.2:
        print("Error: --interval must be >= 0.2 seconds.", file=sys.stderr)
        return 2
    if args.timeout <= 0:
        print("Error: --timeout must be > 0 seconds.", file=sys.stderr)
        return 2
    if args.retries < 0:
        print("Error: --retries must be >= 0.", file=sys.stderr)
        return 2
    if args.mode == "rtu" and not (1 <= args.unit_id <= 247):
        print("Error: --unit-id must be between 1 and 247 for RTU mode.", file=sys.stderr)
        return 2
    if args.mode != "rtu" and not (0 <= args.unit_id <= 255):
        print("Error: --unit-id must be between 0 and 255.", file=sys.stderr)
        return 2

    logger = setup_logging(args.log_file, args.verbose)
    try:
        registers = load_register_map(args.config)
        client = build_client(args, registers)
    except Exception as exc:
        logger.error("Startup failed: %s", exc)
        return 1

    stop_requested = False

    def _handle_stop(signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True
        logger.info("Stop signal (%s) received; finishing current cycle.", signum)

    signal.signal(signal.SIGINT, _handle_stop)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_stop)

    headers = ["timestamp_utc", "unit_id", "status", "rtt_ms_total", "errors"] + [
        r.csv_column for r in registers
    ]

    logger.info(
        "Started Modbus logger | mode=%s | unit_id=%d | registers=%d | interval=%.1fs | output=%s",
        args.mode,
        args.unit_id,
        len(registers),
        args.interval,
        args.output_dir,
    )

    total_reads = 0
    ok_reads = 0
    exc_reads = 0
    comm_errors = 0
    cycle_idx = 0
    next_tick = time.monotonic()

    try:
        while not stop_requested:
            cycle_idx += 1
            cycle_start = time.monotonic()
            dt_utc = datetime.now(timezone.utc)
            values: list[Any] = []
            cycle_errors = 0

            for reg in registers:
                total_reads += 1
                value: Any = ""
                last_err: Exception | None = None

                for attempt in range(args.retries + 1):
                    try:
                        raw_regs = client.read_holding_registers(args.unit_id, reg.address, reg.count)
                        decoded = decode_registers(raw_regs, reg)
                        value = "" if decoded is None else decoded
                        ok_reads += 1
                        last_err = None
                        break
                    except ModbusExceptionError as exc:
                        # Live slave rejected the address/function; skip retries
                        exc_reads += 1
                        last_err = exc
                        break
                    except ModbusCommError as exc:
                        last_err = exc
                        if attempt < args.retries and not stop_requested:
                            backoff = min(0.05 * (2**attempt), 0.3)
                            logger.debug(
                                "Retry %d/%d for %s (0x%04X): %s",
                                attempt + 1,
                                args.retries,
                                reg.name,
                                reg.address,
                                exc,
                            )
                            time.sleep(backoff)

                if last_err is not None:
                    comm_errors += 1 if not isinstance(last_err, ModbusExceptionError) else 0
                    cycle_errors += 1
                    logger.warning("Read failed for %s (0x%04X): %s", reg.name, reg.address, last_err)

                values.append(value)

            rtt_ms = int((time.monotonic() - cycle_start) * 1000)
            if cycle_errors == 0:
                status = "OK"
            elif cycle_errors == len(registers):
                status = "ERROR"
            else:
                status = "PARTIAL"

            row = [
                dt_utc.isoformat(timespec="seconds").replace("+00:00", "Z"),
                args.unit_id,
                status,
                rtt_ms,
                cycle_errors,
            ] + values
            csv_path = append_csv_row(args.output_dir, dt_utc, headers, row)

            preview = ", ".join(
                f"{reg.name}={val}{reg.unit}"
                for reg, val in list(zip(registers, values))[:4]
                if val != ""
            )
            logger.info(
                "Cycle #%d | %s | %d ms | errors=%d | %s -> %s",
                cycle_idx,
                status,
                rtt_ms,
                cycle_errors,
                preview or "no valid readings",
                csv_path.name,
            )

            if args.cycles > 0 and cycle_idx >= args.cycles:
                break

            next_tick += args.interval
            now = time.monotonic()
            if next_tick < now:
                # Prevent catch-up bursts after slow bus timeouts
                next_tick = now
                continue

            while not stop_requested:
                remaining = next_tick - time.monotonic()
                if remaining <= 0:
                    break
                time.sleep(min(0.1, remaining))
    finally:
        client.close()
        success_pct = (ok_reads / total_reads * 100.0) if total_reads else 0.0
        logger.info(
            "Stopped | cycles=%d | reads=%d | ok=%d (%.1f%%) | exceptions=%d | comm_errors=%d",
            cycle_idx,
            total_reads,
            ok_reads,
            success_pct,
            exc_reads,
            comm_errors,
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
