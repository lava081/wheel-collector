#!/usr/bin/env python3
"""Host active-query client for `/dev/wheel_collector` (`HELLO`, `WHEEL_SAMPLE`, `POWER_SAMPLE`).

Pure Python 3 stdlib (`termios` + COBS + CRC-32C + wire_v2 Protobuf codec).
Run `--self-test` for offline wire_v2 round-trip verification in CI.
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import struct
import sys
import time
from typing import Any

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from wheel_boot_cli import DEFAULT_PORT, RawCdcPort, cobs_decode, cobs_encode, crc32c  # noqa: E402

WIRE_VERSION = 2
KIND_HELLO = 1
KIND_POWER_SAMPLE_REQ = 20
KIND_POWER_SAMPLE = 21
KIND_WHEEL_SAMPLE_REQ = 22
KIND_WHEEL_SAMPLE = 23
KIND_HELLO_REQ = 24
KIND_ULTRASONIC_CTRL_REQ = 25
KIND_ULTRASONIC_CTRL_ACK = 26
KIND_ULTRASONIC_SAMPLE = 27

WHEEL_FLAG_LEFT_VALID = 0x01
WHEEL_FLAG_RIGHT_VALID = 0x02
WHEEL_FLAG_DIRECTION_MISMATCH = 0x04

US_FLAG_LEFT_VALID = 0x01
US_FLAG_RIGHT_VALID = 0x02
US_FLAG_LEFT_DETECTED = 0x04
US_FLAG_RIGHT_DETECTED = 0x08
US_FLAG_INIT_DONE = 0x10
US_FLAG_ENABLED = 0x20


def read_varint(buf: bytes, pos: int) -> tuple[int, int]:
    val = 0
    for i in range(10):
        if pos >= len(buf):
            raise ValueError("truncated varint")
        b = buf[pos]
        pos += 1
        val |= (b & 0x7F) << (7 * i)
        if b < 0x80:
            return val, pos
    raise ValueError("varint overflow")


def decode_pb_fields(payload: bytes) -> dict[int, tuple[int, Any]]:
    pos = 0
    fields: dict[int, tuple[int, Any]] = {}
    while pos < len(payload):
        key, pos = read_varint(payload, pos)
        tag, wire = key >> 3, key & 7
        if wire == 0:
            v, pos = read_varint(payload, pos)
            fields[tag] = (wire, v)
        elif wire == 5:
            if pos + 4 > len(payload):
                raise ValueError("truncated fixed32")
            fields[tag] = (wire, payload[pos : pos + 4])
            pos += 4
        elif wire == 1:
            if pos + 8 > len(payload):
                raise ValueError("truncated fixed64")
            fields[tag] = (wire, payload[pos : pos + 8])
            pos += 8
        elif wire == 2:
            ln, pos = read_varint(payload, pos)
            if pos + ln > len(payload):
                raise ValueError("truncated bytes")
            fields[tag] = (wire, payload[pos : pos + ln])
            pos += ln
        else:
            raise ValueError(f"unsupported wire type {wire}")
    return fields


def decode_hello(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    version = bytes(f[1][1]).decode("ascii", errors="replace")
    return {
        "version": version,
        "capabilities": int(f[2][1]),
    }


def decode_power_sample(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    voltage = struct.unpack("<f", f[3][1])[0]
    return {
        "status": int(f[1][1]),
        "sample_tick_us": int(f[2][1]),
        "input_voltage_v": None if math.isnan(voltage) else round(voltage, 4),
        "vdda_mv": int(f[4][1]),
        "resolution_bits": int(f[5][1]),
    }


def decode_wheel_sample(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    left_mps = struct.unpack("<f", f[3][1])[0]
    right_mps = struct.unpack("<f", f[4][1])[0]
    flags = int(f[9][1])
    return {
        "status": int(f[1][1]),
        "sample_tick_us": int(f[2][1]),
        "left_mps": None if math.isnan(left_mps) else round(left_mps, 5),
        "right_mps": None if math.isnan(right_mps) else round(right_mps, 5),
        "left_pulse_count": int(f[5][1]),
        "right_pulse_count": int(f[6][1]),
        "left_age_ms": int(f[7][1]),
        "right_age_ms": int(f[8][1]),
        "flags": flags,
        "left_valid": bool(flags & WHEEL_FLAG_LEFT_VALID),
        "right_valid": bool(flags & WHEEL_FLAG_RIGHT_VALID),
        "direction_mismatch": bool(flags & WHEEL_FLAG_DIRECTION_MISMATCH),
    }


def encode_varint(val: int) -> bytes:
    out = bytearray()
    while True:
        b = val & 0x7F
        val >>= 7
        if val:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def encode_req(kind: int, seq: int, payload: bytes = b"") -> bytes:
    hdr = struct.pack("<BBH", WIRE_VERSION, kind, seq & 0xFFFF) + payload
    return cobs_encode(hdr + struct.pack("<I", crc32c(hdr)))


def encode_ultrasonic_ctrl_req(seq: int, enabled: bool, period_ms: int = 0) -> bytes:
    payload = b"\x08" + encode_varint(1 if enabled else 0) + b"\x10" + encode_varint(period_ms)
    return encode_req(KIND_ULTRASONIC_CTRL_REQ, seq, payload)


def decode_ultrasonic_ctrl_ack(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    flags = int(f[3][1])
    return {
        "enabled": bool(f[1][1]),
        "period_ms": int(f[2][1]),
        "flags": flags,
        "init_done": bool(flags & 0x01),
        "left_detected": bool(flags & 0x02),
        "right_detected": bool(flags & 0x04),
    }


def decode_ultrasonic_sample(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    flags = int(f[7][1])
    return {
        "status": int(f[1][1]),
        "sample_tick_us": int(f[2][1]),
        "left_mm": int(f[3][1]),
        "right_mm": int(f[4][1]),
        "left_age_ms": int(f[5][1]),
        "right_age_ms": int(f[6][1]),
        "flags": flags,
        "left_valid": bool(flags & US_FLAG_LEFT_VALID),
        "right_valid": bool(flags & US_FLAG_RIGHT_VALID),
        "left_detected": bool(flags & US_FLAG_LEFT_DETECTED),
        "right_detected": bool(flags & US_FLAG_RIGHT_DETECTED),
        "init_done": bool(flags & US_FLAG_INIT_DONE),
        "enabled": bool(flags & US_FLAG_ENABLED),
    }


def decode_frame(enc: bytes) -> tuple[int, int, bytes] | None:
    try:
        raw = cobs_decode(enc)
    except ValueError:
        return None
    if len(raw) < 8 or raw[0] != WIRE_VERSION:
        return None
    if crc32c(raw[:-4]) != struct.unpack_from("<I", raw, len(raw) - 4)[0]:
        return None
    _ver, kind, seq = struct.unpack_from("<BBH", raw, 0)
    return kind, seq, raw[4:-4]


def run_self_test() -> int:
    for req_kind, seq in (
        (KIND_HELLO_REQ, 1),
        (KIND_POWER_SAMPLE_REQ, 2),
        (KIND_WHEEL_SAMPLE_REQ, 65535),
    ):
        frame = encode_req(req_kind, seq)
        assert len(frame) == 10 and frame.endswith(b"\x00") and b"\x00" not in frame[:-1]
        parsed = decode_frame(frame[:-1])
        assert parsed == (req_kind, seq, b"")
    hello_pb = b"\x0a\x052.5.0\x10\x3f"
    hello = decode_hello(hello_pb)
    assert hello == {"version": "2.5.0", "capabilities": 0x3F}
    ctrl_frame = encode_ultrasonic_ctrl_req(9, True, 160)
    assert len(ctrl_frame) <= 64 and ctrl_frame.endswith(b"\x00")
    parsed_ctrl = decode_frame(ctrl_frame[:-1])
    assert parsed_ctrl is not None and parsed_ctrl[0] == KIND_ULTRASONIC_CTRL_REQ and parsed_ctrl[1] == 9
    print("[wheel_query_cli:self-test] OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument(
        "--mode",
        choices=("stream", "both", "wheel", "power", "hello", "version"),
        default="both",
    )
    parser.add_argument("--count", type=int, default=1, help="Number of query cycles (0 = infinite)")
    parser.add_argument("--hz", type=float, default=10.0, help="Polling frequency when count != 1")
    parser.add_argument("--self-test", action="store_true", help="Run offline codec self-test")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    rx_buf = bytearray()
    seq = 1

    with RawCdcPort(args.port) as port:
        if args.mode == "stream":
            received = 0
            while args.count == 0 or received < args.count:
                rx_buf.extend(port.read_some(0.2))
                while 0 in rx_buf:
                    idx = rx_buf.index(0)
                    enc = bytes(rx_buf[:idx])
                    del rx_buf[: idx + 1]
                    parsed = decode_frame(enc) if enc else None
                    if not parsed or parsed[0] != KIND_WHEEL_SAMPLE:
                        continue
                    print(
                        json.dumps(
                            {"seq": parsed[1], "wheel": decode_wheel_sample(parsed[2])},
                            ensure_ascii=False,
                        )
                    )
                    sys.stdout.flush()
                    received += 1
                    if args.count != 0 and received >= args.count:
                        break
            return 0

        if args.mode in ("hello", "version"):
            req_seq = seq
            port.write_all(encode_req(KIND_HELLO_REQ, req_seq), timeout=0.5)
            seq = (seq + 1) & 0xFFFF
            hello_info: dict[str, Any] | None = None
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and hello_info is None:
                rx_buf.extend(port.read_some(0.05))
                while 0 in rx_buf:
                    idx = rx_buf.index(0)
                    enc = bytes(rx_buf[:idx])
                    del rx_buf[: idx + 1]
                    parsed = decode_frame(enc) if enc else None
                    if parsed and parsed[0] == KIND_HELLO and parsed[1] == req_seq:
                        hello_info = decode_hello(parsed[2])
                        break
            if hello_info is None:
                raise SystemExit(f"Did not receive HELLO reply to HELLO_REQ on {args.port}")
            if args.mode == "hello":
                print(json.dumps({"hello": hello_info}, ensure_ascii=False))
            else:
                print(json.dumps({"version": hello_info["version"]}, ensure_ascii=False))
            return 0

        cycles = 0
        period = 1.0 / max(0.2, args.hz)
        while args.count == 0 or cycles < args.count:
            t0 = time.monotonic()
            record: dict[str, Any] = {}
            targets: list[tuple[int, int, str]] = []
            if args.mode in ("both", "wheel"):
                targets.append((KIND_WHEEL_SAMPLE_REQ, KIND_WHEEL_SAMPLE, "wheel"))
            if args.mode in ("both", "power"):
                targets.append((KIND_POWER_SAMPLE_REQ, KIND_POWER_SAMPLE, "power"))

            for req_kind, rsp_kind, key in targets:
                req_seq = seq
                port.write_all(encode_req(req_kind, req_seq), timeout=0.5)
                seq = (seq + 1) & 0xFFFF
                q_deadline = time.monotonic() + 0.5
                while time.monotonic() < q_deadline:
                    rx_buf.extend(port.read_some(0.05))
                    found = False
                    while 0 in rx_buf:
                        idx = rx_buf.index(0)
                        enc = bytes(rx_buf[:idx])
                        del rx_buf[: idx + 1]
                        parsed = decode_frame(enc) if enc else None
                        if not parsed or parsed[0] != rsp_kind or parsed[1] != req_seq:
                            continue
                        record[key] = (
                            decode_wheel_sample(parsed[2])
                            if rsp_kind == KIND_WHEEL_SAMPLE
                            else decode_power_sample(parsed[2])
                        )
                        found = True
                        break
                    if found:
                        break
            print(json.dumps(record, ensure_ascii=False))
            sys.stdout.flush()
            cycles += 1
            if args.count != 1:
                rem = period - (time.monotonic() - t0)
                if rem > 0:
                    time.sleep(rem)

    return 0


if __name__ == "__main__":
    sys.exit(main())
