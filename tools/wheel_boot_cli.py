#!/usr/bin/env python3
"""Pure Python 3 stdlib USB CDC updater for STM32F103 wheel-collector APP_A.

Supports:
  - `plan --slot A --image wheel-app-a.elf`: offline ELF32 PT_LOAD & vector validation
  - `info --port /dev/wheel_collector`: query H7BL Bootloader session/layout info
  - `enter-boot --port /dev/wheel_collector`: send wire_v3 BOOT_ENTER_REQ (249) to APP_A
  - `flash --slot A --image wheel-app-a.elf --port /dev/wheel_collector`: automatic APP_A -> Boot
    handoff (if running APP_A), erase/program/commit APP_A, and jump into the new APP_A image.
"""
from __future__ import annotations

import argparse
import errno
import fcntl
import os
import pathlib
import select
import secrets
import struct
import sys
import termios
import time

DEFAULT_PORT = "/dev/wheel_collector"
SLOT_A_ID = 1
SLOT_A_ORIGIN = 0x0800_6000
SLOT_A_CAPACITY = 39 * 1024  # 39,936 B (Pages 24..62); Page 63 (0x0800FC00) is dedicated ENV partition
ENV_ORIGIN = 0x0800_FC00
SRAM_ORIGIN = 0x2000_0000
SRAM_END = 0x2000_5000
DATA_CHUNK = 224

# H7BL opcodes
OP_INFO = 1
OP_BEGIN = 2
OP_DATA = 3
OP_COMMIT = 4
OP_RUN = 5
OP_ABORT = 6

# wire_v3 kinds for automatic APP_A -> Boot transition
WIRE_VERSION = 3
KIND_HELLO = 1
KIND_BOOT_ENTER_REQ = 249
KIND_BOOT_ENTER_ACK = 250


def crc32c(data: bytes) -> int:
    crc = 0xFFFF_FFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F6_3B78 if (crc & 1) else 0)
    return (~crc) & 0xFFFF_FFFF


def cobs_encode(raw: bytes) -> bytes:
    out = bytearray([0])
    code_idx = 0
    code = 1
    for b in raw:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    out.append(0)
    return bytes(out)


def cobs_decode(frame: bytes) -> bytes:
    out = bytearray()
    i = 0
    n = len(frame)
    while i < n:
        code = frame[i]
        if code == 0:
            raise ValueError("zero byte inside COBS body")
        i += 1
        end = i + code - 1
        if end > n:
            raise ValueError("truncated COBS block")
        out.extend(frame[i:end])
        i = end
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


def parse_elf_or_bin(path: pathlib.Path) -> bytes:
    blob = path.read_bytes()
    if blob[:4] != b"\x7fELF":
        image = blob
    else:
        if len(blob) < 52 or blob[4] != 1 or blob[5] != 1:
            raise SystemExit(f"{path}: expected 32-bit little-endian ARM ELF")
        (
            _e_type,
            e_machine,
            _e_version,
            e_entry,
            e_phoff,
            _e_shoff,
            _e_flags,
            _e_ehsize,
            e_phentsize,
            e_phnum,
        ) = struct.unpack_from("<HHIIIIIHHH", blob, 16)
        if e_machine != 40:
            raise SystemExit(f"{path}: ELF e_machine={e_machine} != EM_ARM (40)")
        if (e_entry & 1) == 0:
            raise SystemExit(f"{path}: entry 0x{e_entry:08x} lacks Thumb bit")

        segments: list[tuple[int, bytes]] = []
        max_end = SLOT_A_ORIGIN
        for idx in range(e_phnum):
            off = e_phoff + idx * e_phentsize
            p_type, p_offset, _p_vaddr, p_paddr, p_filesz, p_memsz, _p_flags, _p_align = (
                struct.unpack_from("<8I", blob, off)
            )
            if p_type != 1 or p_filesz == 0:
                continue
            if p_filesz > p_memsz:
                raise SystemExit(f"{path}: PT_LOAD filesz > memsz at 0x{p_paddr:08x}")
            if not (SLOT_A_ORIGIN <= p_paddr and p_paddr + p_filesz <= SLOT_A_ORIGIN + SLOT_A_CAPACITY):
                raise SystemExit(
                    f"{path}: PT_LOAD LMA [0x{p_paddr:08x}, 0x{p_paddr + p_filesz:08x}) "
                    f"outside APP_A [0x{SLOT_A_ORIGIN:08x}, 0x{SLOT_A_ORIGIN + SLOT_A_CAPACITY:08x})"
                )
            seg_bytes = blob[p_offset : p_offset + p_filesz]
            segments.append((p_paddr, seg_bytes))
            max_end = max(max_end, p_paddr + p_filesz)

        if not segments:
            raise SystemExit(f"{path}: no non-empty Flash PT_LOAD segments found")

        buf = bytearray(b"\xff" * (max_end - SLOT_A_ORIGIN))
        occupied = bytearray(len(buf))
        for paddr, seg_bytes in segments:
            rel = paddr - SLOT_A_ORIGIN
            for j, val in enumerate(seg_bytes):
                if occupied[rel + j]:
                    raise SystemExit(f"{path}: overlapping PT_LOAD at 0x{paddr + j:08x}")
                occupied[rel + j] = 1
                buf[rel + j] = val
        image = bytes(buf)

    if len(image) < 8 or len(image) > SLOT_A_CAPACITY:
        raise SystemExit(f"{path}: image size {len(image)}B outside 8..={SLOT_A_CAPACITY}B")

    sp, reset = struct.unpack_from("<2I", image, 0)
    pc = reset & ~1
    if (sp & 7) != 0 or not (SRAM_ORIGIN < sp <= SRAM_END):
        raise SystemExit(f"{path}: invalid initial MSP 0x{sp:08x}")
    if (reset & 1) == 0 or not (SLOT_A_ORIGIN + 8 <= pc < SLOT_A_ORIGIN + len(image)):
        raise SystemExit(f"{path}: invalid Thumb Reset vector 0x{reset:08x}")
    return image


class RawCdcPort:
    def __init__(self, path: str) -> None:
        self.path = path
        self.fd: int | None = None

    def open(self) -> None:
        fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        try:
            bits = struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS)
            fcntl.ioctl(fd, termios.TIOCMBIS, bits)
        except OSError:
            pass
        self.fd = fd

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def __enter__(self) -> RawCdcPort:
        self.open()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def write_all(self, data: bytes, timeout: float = 2.0) -> None:
        assert self.fd is not None
        deadline = time.monotonic() + timeout
        view = memoryview(data)
        sent = 0
        while sent < len(data):
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError("serial write timed out")
            _, wlist, _ = select.select([], [self.fd], [], min(0.1, rem))
            if not wlist:
                continue
            try:
                n = os.write(self.fd, view[sent:])
                sent += n
            except BlockingIOError:
                continue

    def read_some(self, timeout: float = 0.2) -> bytes:
        assert self.fd is not None
        rlist, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not rlist:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""


def encode_h7bl(opcode: int, slot: int, sequence: int, session: int, payload: bytes = b"") -> bytes:
    hdr = struct.pack(
        "<4sBBBBIIHI",
        b"H7BL",
        1,
        opcode,
        slot,
        0,
        sequence,
        len(payload) & 0xFFFF,
        0,
        session,
    )
    # Exact 20-byte header matching contract::Packet::encode:
    # 0..4="H7BL", 4=1, 5=opcode, 6=slot, 7=status(0), 8..12=sequence, 12..14=len(u16), 14..16=0, 16..20=session
    hdr = (
        b"H7BL"
        + bytes([1, opcode, slot, 0])
        + struct.pack("<IH2xI", sequence, len(payload), session)
    )
    body = hdr + payload
    return body + struct.pack("<I", crc32c(body))


def transact_h7bl(
    port: RawCdcPort,
    opcode: int,
    slot: int = 0,
    sequence: int = 0,
    session: int = 0,
    payload: bytes = b"",
    timeout: float = 2.0,
) -> tuple[int, int, int, int, bytes]:
    req = encode_h7bl(opcode, slot, sequence, session, payload)
    port.write_all(req, timeout=timeout)
    buf = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        chunk = port.read_some(min(0.1, max(0.01, deadline - time.monotonic())))
        if not chunk:
            continue
        buf.extend(chunk)
        while True:
            idx = buf.find(b"H7BL\x01")
            if idx < 0:
                if len(buf) > 4:
                    del buf[:-4]
                break
            if idx > 0:
                del buf[:idx]
            if len(buf) < 20:
                break
            plen = struct.unpack_from("<H", buf, 12)[0]
            rsv = struct.unpack_from("<H", buf, 14)[0]
            if rsv != 0 or plen > 256:
                del buf[:1]
                continue
            total = 24 + plen
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            del buf[:total]
            if crc32c(frame[:-4]) != struct.unpack_from("<I", frame, total - 4)[0]:
                continue
            rsp_op = frame[5]
            rsp_slot = frame[6]
            rsp_status = frame[7]
            rsp_seq, _, rsp_sess = struct.unpack_from("<IHI", frame, 8)[0], 0, struct.unpack_from("<I", frame, 16)[0]
            if rsp_op == (opcode | 0x80) and rsp_seq == sequence:
                return rsp_status, rsp_slot, rsp_seq, rsp_sess, frame[20 : 20 + plen]
    raise TimeoutError(f"H7BL opcode {opcode} timed out")


def probe_h7bl_info(port: RawCdcPort, timeout: float = 0.45) -> dict[str, int] | None:
    try:
        status, _, _, session, pl = transact_h7bl(port, OP_INFO, timeout=timeout)
    except (TimeoutError, OSError):
        return None
    if status != 0 or len(pl) != 44:
        return None
    vals = struct.unpack("<11I", pl)
    return {
        "layout": vals[0],
        "session": session,
        "slot_a_origin": vals[2],
        "slot_a_capacity": vals[3],
        "data_bytes": vals[6],
        "next_sequence": vals[7],
        "flags": vals[8],
        "selected_slot": vals[9],
        "offset": vals[10],
    }


def encode_boot_enter_req(boot_id: bytes, attempt_seq: int, nonce: bytes) -> bytes:
    # Protobuf BootEnterReq { required bytes request_nonce = 1; } -> tag (1<<3)|2 = 0x0A, len 16
    pb_payload = b"\x0a\x10" + nonce
    hdr = struct.pack("<BB16sI", WIRE_VERSION, KIND_BOOT_ENTER_REQ, boot_id, attempt_seq)
    raw = hdr + pb_payload + struct.pack("<I", crc32c(hdr + pb_payload))
    return cobs_encode(raw)


def try_enter_boot_from_app(port: RawCdcPort, timeout: float = 3.0) -> bool:
    buf = bytearray()
    deadline = time.monotonic() + timeout
    boot_id: bytes | None = None
    nonce = secrets.token_bytes(15) + b"\x01"
    attempt_seq = 1
    next_send = 0.0

    while time.monotonic() < deadline:
        chunk = port.read_some(0.1)
        if chunk:
            buf.extend(chunk)
            while 0 in buf:
                nul = buf.index(0)
                enc = bytes(buf[:nul])
                del buf[: nul + 1]
                if not enc:
                    continue
                try:
                    raw = cobs_decode(enc)
                except ValueError:
                    continue
                if len(raw) < 26 or raw[0] != WIRE_VERSION:
                    continue
                if crc32c(raw[:-4]) != struct.unpack_from("<I", raw, len(raw) - 4)[0]:
                    continue
                kind = raw[1]
                if kind == KIND_HELLO and len(raw) >= 34:
                    candidate_boot = raw[2:18]
                    if candidate_boot != b"\x00" * 16:
                        boot_id = candidate_boot
                elif kind == KIND_BOOT_ENTER_ACK and len(raw) >= 26:
                    return True

        now = time.monotonic()
        if boot_id is not None and now >= next_send:
            try:
                port.write_all(encode_boot_enter_req(boot_id, attempt_seq, nonce), timeout=0.5)
            except OSError:
                return True
            attempt_seq += 1
            next_send = now + 0.25
    return False


def wait_for_bootloader(port_path: str, timeout: float = 8.0) -> tuple[RawCdcPort, dict[str, int]]:
    deadline = time.monotonic() + timeout
    requested_app_transition = False
    while time.monotonic() < deadline:
        if not os.path.exists(port_path):
            time.sleep(0.1)
            continue
        port = RawCdcPort(port_path)
        try:
            port.open()
        except OSError as exc:
            if exc.errno in (errno.ENOENT, errno.EACCES, errno.EBUSY, errno.ENODEV):
                time.sleep(0.1)
                continue
            raise
        try:
            info = probe_h7bl_info(port, timeout=0.45)
            if info is not None:
                return port, info
            if not requested_app_transition:
                if try_enter_boot_from_app(port, timeout=2.2):
                    requested_app_transition = True
                    port.close()
                    # Wait briefly for PA12 20 ms D+ pull-down USB re-enumeration
                    time.sleep(0.35)
                    continue
        except OSError:
            pass
        port.close()
        time.sleep(0.15)
    raise SystemExit(f"Timed out waiting for H7BL bootloader on {port_path}")


def cmd_plan(args: argparse.Namespace) -> int:
    if args.slot != "A":
        raise SystemExit("STM32F103 wheel-collector supports --slot A only")
    image = parse_elf_or_bin(args.image)
    crc = crc32c(image)
    chunks = (len(image) + DATA_CHUNK - 1) // DATA_CHUNK
    pages = (len(image) + 1023) // 1024
    print(
        f"[wheel_boot_cli:plan] OK slot=A origin=0x{SLOT_A_ORIGIN:08x} "
        f"bytes={len(image)}/{SLOT_A_CAPACITY} ({100.0 * len(image) / SLOT_A_CAPACITY:.1f}%) "
        f"pages_1k={pages}/39 env=0x{ENV_ORIGIN:08x}(1KiB) chunks={chunks} crc32c=0x{crc:08x}"
    )
    return 0


def cmd_info(args: argparse.Namespace) -> int:
    port, info = wait_for_bootloader(args.port, timeout=args.timeout)
    with port:
        for k, v in info.items():
            print(f"{k}: 0x{v:x}" if "origin" in k or k == "session" else f"{k}: {v}")
    return 0


def cmd_enter_boot(args: argparse.Namespace) -> int:
    port, info = wait_for_bootloader(args.port, timeout=args.timeout)
    with port:
        print(
            f"[wheel_boot_cli:enter-boot] OK session=0x{info['session']:08x} "
            f"slot_a_origin=0x{info['slot_a_origin']:08x} capacity={info['slot_a_capacity']}B"
        )
    return 0


def cmd_flash(args: argparse.Namespace) -> int:
    if args.slot != "A":
        raise SystemExit("STM32F103 wheel-collector supports --slot A only")
    image = parse_elf_or_bin(args.image)
    crc = crc32c(image)

    port, info = wait_for_bootloader(args.port, timeout=args.timeout)
    with port:
        if info["slot_a_origin"] != SLOT_A_ORIGIN or len(image) > info["slot_a_capacity"]:
            raise SystemExit(
                f"Target layout mismatch: device origin=0x{info['slot_a_origin']:08x} "
                f"cap={info['slot_a_capacity']}B vs image {len(image)}B"
            )
        session = info["session"]
        seq = info["next_sequence"]
        chunk_max = min(DATA_CHUNK, info["data_bytes"])

        if info["flags"] != 0:
            st, *_ = transact_h7bl(port, OP_ABORT, slot=0, sequence=seq, session=session, timeout=2.0)
            if st != 0:
                raise SystemExit(f"ABORT failed with status {st}")
            seq += 1

        begin_pl = struct.pack("<II", len(image), crc)
        st, *_ = transact_h7bl(
            port, OP_BEGIN, slot=SLOT_A_ID, sequence=seq, session=session, payload=begin_pl, timeout=5.0
        )
        if st != 0:
            raise SystemExit(f"BEGIN failed with status {st}")
        seq += 1

        offset = 0
        while offset < len(image):
            part = image[offset : offset + chunk_max]
            pl = struct.pack("<I", offset) + part
            st, *_ = transact_h7bl(
                port, OP_DATA, slot=SLOT_A_ID, sequence=seq, session=session, payload=pl, timeout=2.5
            )
            if st != 0:
                raise SystemExit(f"DATA at offset {offset} failed with status {st}")
            offset += len(part)
            seq += 1

        st, *_ = transact_h7bl(
            port, OP_COMMIT, slot=SLOT_A_ID, sequence=seq, session=session, timeout=3.0
        )
        if st != 0:
            raise SystemExit(f"COMMIT failed with status {st}")
        seq += 1

        if not args.no_run:
            st, *_ = transact_h7bl(
                port, OP_RUN, slot=SLOT_A_ID, sequence=seq, session=session, timeout=2.0
            )
            if st != 0:
                raise SystemExit(f"RUN failed with status {st}")

    print(
        f"[wheel_boot_cli:flash] OK slot=A bytes={len(image)} crc32c=0x{crc:08x} "
        f"run={'no' if args.no_run else 'yes'}"
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_plan = sub.add_parser("plan", help="Offline ELF32/binary validation for APP_A")
    p_plan.add_argument("--slot", default="A")
    p_plan.add_argument("--image", type=pathlib.Path, required=True)
    p_plan.set_defaults(func=cmd_plan)

    p_info = sub.add_parser("info", help="Query H7BL bootloader layout & session")
    p_info.add_argument("--port", default=DEFAULT_PORT)
    p_info.add_argument("--timeout", type=float, default=6.0)
    p_info.set_defaults(func=cmd_info)

    p_enter = sub.add_parser("enter-boot", help="Transition APP_A -> Boot and verify H7BL session")
    p_enter.add_argument("--port", default=DEFAULT_PORT)
    p_enter.add_argument("--timeout", type=float, default=8.0)
    p_enter.set_defaults(func=cmd_enter_boot)

    p_flash = sub.add_parser("flash", help="Flash APP_A over Type-C USB CDC (/dev/wheel_collector)")
    p_flash.add_argument("--slot", default="A")
    p_flash.add_argument("--image", type=pathlib.Path, required=True)
    p_flash.add_argument("--port", default=DEFAULT_PORT)
    p_flash.add_argument("--timeout", type=float, default=8.0)
    p_flash.add_argument("--no-run", action="store_true")
    p_flash.set_defaults(func=cmd_flash)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
