#!/usr/bin/env python3
"""Factory blank-board image generator and SWD flasher for STM32F103C8T6.

Supports:
  1. Validating `wheel-boot.elf` strictly within Boot `[0x0800_0000, 0x0800_6000)` (24 KiB).
  2. Generating and round-trip verifying a unified blank-board Intel HEX (`wheel-factory.hex`)
     combining `Boot` (`0x0800_0000`), `APP_A` (`0x0800_6000`), and the matching 32 B `ENV`
     commit manifest (`0x0800_FC00`) so blank boards can be flashed in a single step with any
     standard SWD programmer (STM32CubeProgrammer / J-Flash / OpenOCD / probe-rs).
  3. Executing SWD flashing via official prebuilt `probe-rs` when `--flash` is passed.
"""
from __future__ import annotations

import argparse
import pathlib
import shutil
import struct
import subprocess
import sys

BOOT_ORIGIN = 0x0800_0000
BOOT_LIMIT = 0x0800_6000  # 24 KiB (Pages 0..23)
APP_A_ORIGIN = 0x0800_6000
APP_A_LIMIT = 0x0800_FC00  # 39 KiB (Pages 24..62)
ENV_ORIGIN = 0x0800_FC00
ENV_LIMIT = 0x0801_0000  # 1 KiB (Page 63)
SRAM_ORIGIN = 0x2000_0000
SRAM_END = 0x2000_5000
MANIFEST_MAGIC = 0x314D_3748  # "H7M1"
SLOT_A_ID = 1
CHIP_NAME = "STM32F103C8Tx"


def crc32c(data: bytes) -> int:
    crc = 0xFFFF_FFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F6_3B78 if (crc & 1) else 0)
    return (~crc) & 0xFFFF_FFFF


def extract_elf_region(
    path: pathlib.Path,
    origin: int,
    limit: int,
    label: str,
    *,
    require_exact_sram_end: bool,
) -> tuple[bytes, int, int]:
    if not path.is_file():
        raise SystemExit(f"{label} ELF not found: {path}")
    blob = path.read_bytes()
    if len(blob) < 52 or blob[:4] != b"\x7fELF" or blob[4] != 1 or blob[5] != 1:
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
        raise SystemExit(f"{path}: e_machine={e_machine} != EM_ARM (40)")
    if (e_entry & 1) == 0 or not (origin <= (e_entry & ~1) < limit):
        raise SystemExit(f"{path}: invalid Thumb entry 0x{e_entry:08x}")

    segments: list[tuple[int, bytes]] = []
    hi = origin
    for idx in range(e_phnum):
        off = e_phoff + idx * e_phentsize
        p_type, p_offset, _p_vaddr, p_paddr, p_filesz, p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<8I", blob, off)
        )
        if p_type != 1 or p_filesz == 0:
            continue
        if p_filesz > p_memsz:
            raise SystemExit(f"{path}: PT_LOAD filesz > memsz at 0x{p_paddr:08x}")
        if not (origin <= p_paddr and p_paddr + p_filesz <= limit):
            raise SystemExit(
                f"{path}: PT_LOAD [0x{p_paddr:08x}, 0x{p_paddr + p_filesz:08x}) "
                f"escapes {label} [0x{origin:08x}, 0x{limit:08x})"
            )
        segments.append((p_paddr, blob[p_offset : p_offset + p_filesz]))
        hi = max(hi, p_paddr + p_filesz)

    if not segments:
        raise SystemExit(f"{path}: no non-empty Flash PT_LOAD segments found")

    buf = bytearray(b"\xff" * (hi - origin))
    occupied = bytearray(len(buf))
    for paddr, seg_bytes in segments:
        rel = paddr - origin
        for j, val in enumerate(seg_bytes):
            if occupied[rel + j]:
                raise SystemExit(f"{path}: overlapping PT_LOAD at 0x{paddr + j:08x}")
            occupied[rel + j] = 1
            buf[rel + j] = val

    image = bytes(buf)
    if len(image) < 8 or not occupied[0]:
        raise SystemExit(f"{path}: missing vector table at 0x{origin:08x}")
    msp, reset = struct.unpack_from("<2I", image, 0)
    if require_exact_sram_end:
        if msp != SRAM_END:
            raise SystemExit(f"{path}: initial MSP 0x{msp:08x} != 0x{SRAM_END:08x}")
    elif (msp & 7) != 0 or not (SRAM_ORIGIN < msp <= SRAM_END):
        raise SystemExit(f"{path}: invalid initial MSP 0x{msp:08x}")
    if reset != e_entry:
        raise SystemExit(f"{path}: Reset vector 0x{reset:08x} != e_entry 0x{e_entry:08x}")
    pc = reset & ~1
    if not (origin + 8 <= pc < origin + len(image)):
        raise SystemExit(f"{path}: Reset vector 0x{reset:08x} outside image [0x{origin + 8:08x}, 0x{origin + len(image):08x})")
    return image, msp, reset


def build_env_manifest(app_bytes: bytes) -> bytes:
    length = len(app_bytes)
    if not (8 <= length <= APP_A_LIMIT - APP_A_ORIGIN):
        raise SystemExit(f"APP_A image size {length}B outside 8..={APP_A_LIMIT - APP_A_ORIGIN}B")
    app_crc = crc32c(app_bytes)
    header = struct.pack(
        "<7I",
        MANIFEST_MAGIC,
        1,
        SLOT_A_ID,
        APP_A_ORIGIN,
        length,
        app_crc,
        (~length) & 0xFFFF_FFFF,
    )
    check = crc32c(header)
    return header + struct.pack("<I", check)


def _ihex_record(addr16: int, rec_type: int, payload: bytes) -> str:
    raw = bytes([len(payload), (addr16 >> 8) & 0xFF, addr16 & 0xFF, rec_type]) + payload
    ck = (-sum(raw)) & 0xFF
    return f":{raw.hex().upper()}{ck:02X}"


def encode_ihex(regions: list[tuple[int, bytes]], record_bytes: int = 16) -> str:
    lines: list[str] = []
    cur_upper: int | None = None
    for base_addr, data in sorted(regions, key=lambda item: item[0]):
        off = 0
        total = len(data)
        while off < total:
            addr = base_addr + off
            upper = (addr >> 16) & 0xFFFF
            if upper != cur_upper:
                lines.append(_ihex_record(0, 0x04, struct.pack(">H", upper)))
                cur_upper = upper
            chunk_len = min(record_bytes, total - off, 0x10000 - (addr & 0xFFFF))
            lines.append(_ihex_record(addr & 0xFFFF, 0x00, data[off : off + chunk_len]))
            off += chunk_len
    lines.append(":00000001FF")
    return "\n".join(lines) + "\n"


def verify_ihex(text: str, expected_regions: list[tuple[int, bytes]]) -> None:
    upper = 0
    seen_eof = False
    mem: dict[int, int] = {}
    for lineno, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise SystemExit(f"HEX line {lineno}: missing ':' prefix")
        raw = bytes.fromhex(line[1:])
        if len(raw) < 5 or (sum(raw) & 0xFF) != 0:
            raise SystemExit(f"HEX line {lineno}: invalid checksum")
        byte_count = raw[0]
        addr16 = (raw[1] << 8) | raw[2]
        rec_type = raw[3]
        payload = raw[4:-1]
        if len(payload) != byte_count:
            raise SystemExit(f"HEX line {lineno}: payload length mismatch")
        if rec_type == 0x00:
            base = (upper << 16) | addr16
            for i, val in enumerate(payload):
                addr = base + i
                if addr in mem:
                    raise SystemExit(f"HEX line {lineno}: duplicate address 0x{addr:08x}")
                mem[addr] = val
        elif rec_type == 0x01:
            seen_eof = True
        elif rec_type == 0x04:
            if byte_count != 2:
                raise SystemExit(f"HEX line {lineno}: invalid ELA record length")
            upper = (payload[0] << 8) | payload[1]
        else:
            raise SystemExit(f"HEX line {lineno}: unexpected record type 0x{rec_type:02x}")

    if not seen_eof:
        raise SystemExit("HEX verification failed: missing EOF record")

    expected_count = 0
    for base_addr, data in expected_regions:
        expected_count += len(data)
        for i, val in enumerate(data):
            addr = base_addr + i
            if mem.get(addr) != val:
                raise SystemExit(f"HEX verification mismatch at 0x{addr:08x}")
    if len(mem) != expected_count:
        raise SystemExit(f"HEX byte count mismatch: got {len(mem)}, expected {expected_count}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--boot", type=pathlib.Path, help="Path to wheel-boot.elf")
    parser.add_argument("--app-a", type=pathlib.Path, help="Path to wheel-app-a.elf (for factory HEX)")
    parser.add_argument("--hex-out", type=pathlib.Path, help="Output path for unified wheel-factory.hex")
    parser.add_argument(
        "--factory-hex",
        type=pathlib.Path,
        help="Existing wheel-factory.hex to flash directly with --flash",
    )
    parser.add_argument("--probe-rs", default="probe-rs", help="probe-rs executable path")
    parser.add_argument("--probe", help="Optional probe selector (VID:PID[:SERIAL])")
    parser.add_argument(
        "--flash",
        action="store_true",
        help="Execute SWD download via probe-rs (default: dry-run validation / HEX generation only)",
    )
    args = parser.parse_args()

    flash_target: pathlib.Path | None = None
    flash_format = "elf"

    if args.factory_hex is not None:
        if not args.factory_hex.is_file():
            raise SystemExit(f"Factory HEX not found: {args.factory_hex}")
        flash_target = args.factory_hex
        flash_format = "hex"
        print(f"[wheel_flash_factory] OK factory_hex={args.factory_hex.name} bytes={args.factory_hex.stat().st_size}")
    else:
        if args.boot is None:
            raise SystemExit("Provide --boot <wheel-boot.elf> (or --factory-hex <wheel-factory.hex>)")
        boot_bytes, boot_msp, boot_reset = extract_elf_region(
            args.boot,
            BOOT_ORIGIN,
            BOOT_LIMIT,
            "Boot",
            require_exact_sram_end=True,
        )
        boot_pages = (len(boot_bytes) + 1023) // 1024
        print(
            f"[wheel_flash_factory] OK image={args.boot.name} bytes={len(boot_bytes)}/{BOOT_LIMIT - BOOT_ORIGIN} "
            f"pages_1k={boot_pages}/24 msp=0x{boot_msp:08x} reset=0x{boot_reset:08x}"
        )
        flash_target = args.boot
        flash_format = "elf"

        if args.hex_out is not None or args.app_a is not None:
            if args.app_a is None or args.hex_out is None:
                raise SystemExit("--app-a and --hex-out must be provided together")
            app_bytes, app_msp, app_reset = extract_elf_region(
                args.app_a,
                APP_A_ORIGIN,
                APP_A_LIMIT,
                "APP_A",
                require_exact_sram_end=False,
            )
            env_manifest = build_env_manifest(app_bytes)
            regions = [
                (BOOT_ORIGIN, boot_bytes),
                (APP_A_ORIGIN, app_bytes),
                (ENV_ORIGIN, env_manifest),
            ]
            hex_text = encode_ihex(regions)
            verify_ihex(hex_text, regions)
            args.hex_out.parent.mkdir(parents=True, exist_ok=True)
            args.hex_out.write_text(hex_text, encoding="ascii")
            app_crc = crc32c(app_bytes)
            print(
                f"[wheel_flash_factory] OK factory_hex={args.hex_out.name} "
                f"boot={len(boot_bytes)}B app_a={len(app_bytes)}B(crc32c=0x{app_crc:08x},msp=0x{app_msp:08x},reset=0x{app_reset:08x}) "
                f"env_manifest={len(env_manifest)}B@0x{ENV_ORIGIN:08x}"
            )
            flash_target = args.hex_out
            flash_format = "hex"

    if not args.flash:
        return 0

    exe = shutil.which(args.probe_rs)
    if exe is None:
        raise SystemExit(
            f"probe-rs executable '{args.probe_rs}' not found. Install the official prebuilt binary "
            "from https://github.com/probe-rs/probe-rs/releases/latest"
        )

    common = [exe]
    if args.probe:
        common += ["--probe", args.probe]
    download_cmd = [
        *common,
        "download",
        "--chip",
        CHIP_NAME,
        "--binary-format",
        flash_format,
        "--verify",
        str(flash_target),
    ]
    reset_cmd = [*common, "reset", "--chip", CHIP_NAME]
    subprocess.run(download_cmd, check=True)
    subprocess.run(reset_cmd, check=True)
    print(f"[wheel_flash_factory] Flashed {flash_target.name} ({flash_format}) and reset MCU.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
