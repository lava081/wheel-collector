#!/usr/bin/env python3
"""Initial blank-board SWD Bootloader flasher for STM32F103C8T6 (`wheel-boot.elf`).

Validates ELF32 PT_LOAD segments strictly within Boot `[0x0800_0000, 0x0800_6000)` (24 KiB)
in pure Python 3 stdlib. Without `--flash`, prints the verified flash plan and exits 0 (safe for CI).
With `--flash`, flashes ONLY the Boot sector range via official prebuilt `probe-rs` (never `--chip-erase`).
"""
from __future__ import annotations

import argparse
import pathlib
import shutil
import struct
import subprocess
import sys

BOOT_ORIGIN = 0x0800_0000
BOOT_LIMIT = 0x0800_6000  # 24 KiB (24 x 1 KiB pages)
SRAM_ORIGIN = 0x2000_0000
SRAM_END = 0x2000_5000
CHIP_NAME = "STM32F103C8Tx"


def validate_boot_elf(path: pathlib.Path) -> tuple[int, int, int]:
    if not path.is_file():
        raise SystemExit(f"Boot ELF not found: {path}")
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
    if (e_entry & 1) == 0 or not (BOOT_ORIGIN <= (e_entry & ~1) < BOOT_LIMIT):
        raise SystemExit(f"{path}: invalid Thumb entry 0x{e_entry:08x}")

    vec_bytes: bytes | None = None
    hi = BOOT_ORIGIN
    for idx in range(e_phnum):
        off = e_phoff + idx * e_phentsize
        p_type, p_offset, _p_vaddr, p_paddr, p_filesz, p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<8I", blob, off)
        )
        if p_type != 1 or p_filesz == 0:
            continue
        if p_filesz > p_memsz:
            raise SystemExit(f"{path}: PT_LOAD filesz > memsz at 0x{p_paddr:08x}")
        if not (BOOT_ORIGIN <= p_paddr and p_paddr + p_filesz <= BOOT_LIMIT):
            raise SystemExit(
                f"{path}: PT_LOAD [0x{p_paddr:08x}, 0x{p_paddr + p_filesz:08x}) escapes Boot [0x{BOOT_ORIGIN:08x}, 0x{BOOT_LIMIT:08x})"
            )
        if p_paddr == BOOT_ORIGIN and p_filesz >= 8:
            vec_bytes = blob[p_offset : p_offset + 8]
        hi = max(hi, p_paddr + p_filesz)

    if vec_bytes is None:
        raise SystemExit(f"{path}: missing vector table at 0x{BOOT_ORIGIN:08x}")
    msp, reset = struct.unpack("<2I", vec_bytes)
    if msp != SRAM_END:
        raise SystemExit(f"{path}: initial MSP 0x{msp:08x} != 0x{SRAM_END:08x}")
    if reset != e_entry:
        raise SystemExit(f"{path}: Reset vector 0x{reset:08x} != e_entry 0x{e_entry:08x}")
    return hi - BOOT_ORIGIN, msp, reset


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--boot", type=pathlib.Path, required=True, help="Path to wheel-boot.elf")
    parser.add_argument("--probe-rs", default="probe-rs", help="probe-rs executable path")
    parser.add_argument("--probe", help="Optional probe selector (VID:PID[:SERIAL])")
    parser.add_argument(
        "--flash",
        action="store_true",
        help="Execute SWD download via probe-rs (default: dry-run ELF validation only)",
    )
    args = parser.parse_args()

    used_bytes, msp, reset = validate_boot_elf(args.boot)
    pages = (used_bytes + 1023) // 1024
    print(
        f"[wheel_flash_factory] OK image={args.boot.name} bytes={used_bytes}/{BOOT_LIMIT - BOOT_ORIGIN} "
        f"pages_1k={pages}/24 msp=0x{msp:08x} reset=0x{reset:08x}"
    )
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
        "elf",
        "--verify",
        str(args.boot),
    ]
    reset_cmd = [*common, "reset", "--chip", CHIP_NAME]
    subprocess.run(download_cmd, check=True)
    subprocess.run(reset_cmd, check=True)
    print("[wheel_flash_factory] Bootloader flashed and MCU reset.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
