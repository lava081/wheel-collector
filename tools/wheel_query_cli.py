#!/usr/bin/env python3
"""Host active-query client for `/dev/wheel_collector` (`HELLO`, `WHEEL_SAMPLE`, `POWER_SAMPLE`).

Pure Python 3 stdlib (`termios` + COBS + CRC-32C + wire_v3 Protobuf codec).
Run `--self-test` for offline wire_v3 round-trip verification in CI.
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import secrets
import struct
import sys
import time
from typing import Any

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from wheel_boot_cli import DEFAULT_PORT, RawCdcPort, cobs_decode, cobs_encode, crc32c  # noqa: E402

WIRE_VERSION = 3
KIND_HELLO = 1
KIND_POWER_SAMPLE_REQ = 20
KIND_POWER_SAMPLE = 21
KIND_WHEEL_SAMPLE_REQ = 22
KIND_WHEEL_SAMPLE = 23
KIND_HELLO_REQ = 24
ZERO_BOOT_ID = b"\x00" * 16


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


def parse_build_version(build: str) -> tuple[str | None, str | None]:
    parts = build.removeprefix("wheel-collector-").split("-", 1)
    if parts and parts[0].count(".") == 2 and all(seg.isdigit() for seg in parts[0].split(".")):
        return parts[0], (parts[1] if len(parts) > 1 and parts[1] else None)
    return None, None


def decode_hello(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    build = bytes(f[3][1]).decode("ascii", errors="replace")
    fw_ver, git_sha = parse_build_version(build)
    return {
        "boot_valid": bool(f[1][1]),
        "device_uid_hex": bytes(f[2][1]).hex(),
        "build": build,
        "firmware_version": fw_ver,
        "git_sha": git_sha,
        "uart_baud": int(f[4][1]),
        "tick_hz": int(f[5][1]),
        "capabilities": int(f[6][1]),
        "clock_provenance": int(f[7][1]),
        "init_status": int(f[8][1]),
    }


def decode_power_sample(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    return {
        "echo_nonce": bytes(f[1][1]).hex(),
        "status": int(f[2][1]),
        "sample_tick_us": int(f[3][1]),
        "input_voltage_v": round(struct.unpack("<f", f[4][1])[0], 4),
        "raw_pc1": int(f[5][1]),
        "raw_ref": int(f[6][1]),
        "vdda_mv": int(f[7][1]),
        "resolution_bits": int(f[8][1]),
    }


def decode_wheel_sample(payload: bytes) -> dict[str, Any]:
    f = decode_pb_fields(payload)
    left_mps = struct.unpack("<f", f[11][1])[0]
    right_mps = struct.unpack("<f", f[12][1])[0]
    return {
        "echo_nonce": bytes(f[1][1]).hex(),
        "status": int(f[2][1]),
        "counter_epoch": int(f[3][1]),
        "source_epoch": int(f[4][1]),
        "sample_tick_us": int(f[5][1]),
        "window_start_tick_us": int(f[6][1]),
        "window_end_tick_us": int(f[7][1]),
        "window_span_us": int(f[8][1]),
        "left_window_pulses": int(f[9][1]),
        "right_window_pulses": int(f[10][1]),
        "left_mps": None if math.isnan(left_mps) else round(left_mps, 5),
        "right_mps": None if math.isnan(right_mps) else round(right_mps, 5),
        "left_pulse_count": int(f[13][1]),
        "right_pulse_count": int(f[14][1]),
        "left_age_ms": int(f[15][1]),
        "right_age_ms": int(f[16][1]),
        "left_valid": bool(f[17][1]),
        "right_valid": bool(f[18][1]),
        "direction_mismatch": bool(f[19][1]),
        "event_time_valid": bool(f[20][1]),
    }


def encode_normal_req(kind: int, boot_id: bytes, seq: int, nonce: bytes) -> bytes:
    pb_payload = b"\x0a\x10" + nonce
    hdr = struct.pack("<BB16sIQ", WIRE_VERSION, kind, boot_id, seq, 0)
    body = hdr + pb_payload
    return cobs_encode(body + struct.pack("<I", crc32c(body)))


def decode_normal_frame(enc: bytes) -> tuple[int, bytes, int, int, bytes] | None:
    try:
        raw = cobs_decode(enc)
    except ValueError:
        return None
    if len(raw) < 34 or raw[0] != WIRE_VERSION:
        return None
    if crc32c(raw[:-4]) != struct.unpack_from("<I", raw, len(raw) - 4)[0]:
        return None
    _ver, kind, boot_id, seq, tx_tick = struct.unpack_from("<BB16sIQ", raw, 0)
    return kind, boot_id, seq, tx_tick, raw[30:-4]


def run_self_test() -> int:
    boot_id = bytes(range(1, 17))
    nonce = bytes(range(17, 33))
    frame = encode_normal_req(KIND_WHEEL_SAMPLE_REQ, boot_id, 7, nonce)
    assert frame.endswith(b"\x00") and b"\x00" not in frame[:-1]
    parsed = decode_normal_frame(frame[:-1])
    assert parsed is not None
    kind, bid, seq, _, pl = parsed
    assert kind == KIND_WHEEL_SAMPLE_REQ and bid == boot_id and seq == 7
    assert decode_pb_fields(pl)[1][1] == nonce
    hframe = encode_normal_req(KIND_HELLO_REQ, ZERO_BOOT_ID, 1, nonce)
    hparsed = decode_normal_frame(hframe[:-1])
    assert hparsed is not None and hparsed[0] == KIND_HELLO_REQ and hparsed[1] == ZERO_BOOT_ID
    assert parse_build_version("wheel-collector-2.2.0-abc1234") == ("2.2.0", "abc1234")
    assert parse_build_version("wheel-collector-2.2.0") == ("2.2.0", None)
    print("[wheel_query_cli:self-test] OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--mode", choices=("both", "wheel", "power", "hello", "version"), default="both")
    parser.add_argument("--count", type=int, default=1, help="Number of query cycles (0 = infinite)")
    parser.add_argument("--hz", type=float, default=10.0, help="Polling frequency when count != 1")
    parser.add_argument("--self-test", action="store_true", help="Run offline codec self-test")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    rx_buf = bytearray()
    boot_id = ZERO_BOOT_ID
    seq = 1

    with RawCdcPort(args.port) as port:
        if args.mode in ("hello", "version"):
            nonce = secrets.token_bytes(15) + b"\x01"
            port.write_all(encode_normal_req(KIND_HELLO_REQ, boot_id, seq, nonce), timeout=0.5)
            seq += 1
            hello_info: dict[str, Any] | None = None
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and hello_info is None:
                rx_buf.extend(port.read_some(0.05))
                while 0 in rx_buf:
                    idx = rx_buf.index(0)
                    enc = bytes(rx_buf[:idx])
                    del rx_buf[: idx + 1]
                    parsed = decode_normal_frame(enc) if enc else None
                    if parsed and parsed[0] == KIND_HELLO:
                        hello_info = decode_hello(parsed[4])
                        break
            if hello_info is None:
                raise SystemExit(f"Did not receive HELLO reply to HELLO_REQ on {args.port}")
            if args.mode == "hello":
                print(json.dumps({"hello": hello_info}, ensure_ascii=False))
            else:
                print(
                    json.dumps(
                        {
                            "firmware_version": hello_info["firmware_version"],
                            "git_sha": hello_info["git_sha"],
                            "build": hello_info["build"],
                            "device_uid_hex": hello_info["device_uid_hex"],
                        },
                        ensure_ascii=False,
                    )
                )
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
                nonce = secrets.token_bytes(15) + b"\x01"
                nonce_hex = nonce.hex()
                port.write_all(encode_normal_req(req_kind, boot_id, seq, nonce), timeout=0.5)
                seq += 1
                q_deadline = time.monotonic() + 0.5
                while time.monotonic() < q_deadline:
                    rx_buf.extend(port.read_some(0.05))
                    found = False
                    while 0 in rx_buf:
                        idx = rx_buf.index(0)
                        enc = bytes(rx_buf[:idx])
                        del rx_buf[: idx + 1]
                        parsed = decode_normal_frame(enc) if enc else None
                        if not parsed:
                            continue
                        if parsed[0] == KIND_HELLO:
                            h = decode_hello(parsed[4])
                            if h["boot_valid"]:
                                boot_id = parsed[1]
                        elif parsed[0] == rsp_kind:
                            msg = (
                                decode_wheel_sample(parsed[4])
                                if rsp_kind == KIND_WHEEL_SAMPLE
                                else decode_power_sample(parsed[4])
                            )
                            if msg["echo_nonce"] == nonce_hex:
                                record[key] = msg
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
