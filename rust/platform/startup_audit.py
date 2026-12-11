#!/usr/bin/env python3
"""Emulate STM32F103C8T6 Cortex-M3 Reset -> main startup in Unicorn for Boot & APP_A."""
from __future__ import annotations

import argparse
import pathlib
import struct
import sys
from elftools.elf.elffile import ELFFile
from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_MEM_INVALID,
    UC_MEM_FETCH_UNMAPPED,
    UC_MEM_READ_UNMAPPED,
    UC_MEM_WRITE_UNMAPPED,
    UC_MODE_MCLASS,
    UC_MODE_THUMB,
    UC_PROT_ALL,
    UC_PROT_READ,
     UC_PROT_EXEC,
    Uc,
    UcError,
)
from unicorn.arm_const import UC_ARM_REG_MSP, UC_ARM_REG_PC, UC_ARM_REG_SP

FLASH_BASE = 0x0800_0000
FLASH_MAP_BYTES = 0x0001_0000  # 64 KiB physical STM32F103C8T6 Flash
SRAM_BASE = 0x2000_0000
SRAM_BYTES = 0x0000_5000  # 20 KiB physical STM32F103C8T6 SRAM
SCS_BASE = 0xE000_E000
SCS_BYTES = 0x0000_1000

TARGETS = {
    "boot": ("wheel-boot", 0x0800_0000),
    "app-a": ("wheel-app-a", 0x0800_6000),
}


def fail(image: str, msg: str) -> None:
    raise SystemExit(f"[startup_audit:{image}] FAIL: {msg}")


def emulate_reset_to_main(image: str, elf_path: pathlib.Path) -> None:
    bin_name, origin = TARGETS[image]
    if not elf_path.is_file():
        fail(image, f"missing ELF: {elf_path}")

    with elf_path.open("rb") as fp:
        elf = ELFFile(fp)
        symtab = elf.get_section_by_name(".symtab")
        if symtab is None:
            fail(image, "missing .symtab")

        syms: dict[str, int] = {}
        for s in symtab.iter_symbols():
            if s.name and s.name not in syms:
                syms[s.name] = s["st_value"]

        for req in ("Reset", "main", "__sbss", "__ebss", "__sdata", "__edata", "__sidata"):
            if req not in syms:
                fail(image, f"missing required startup symbol {req}")

        uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.mem_map(FLASH_BASE, FLASH_MAP_BYTES, UC_PROT_READ | UC_PROT_EXEC)
        uc.mem_map(SRAM_BASE, SRAM_BYTES, UC_PROT_ALL)
        uc.mem_map(SCS_BASE, SCS_BYTES, UC_PROT_ALL)

        # Pre-fill Flash with erased 0xFF and poison SRAM with 0xA5 to verify .bss zeroing & .data copy
        uc.mem_write(FLASH_BASE, b"\xff" * FLASH_MAP_BYTES)
        uc.mem_write(SRAM_BASE, b"\xa5" * SRAM_BYTES)

        for seg in elf.iter_segments():
            if seg["p_type"] != "PT_LOAD" or seg["p_filesz"] == 0:
                continue
            paddr = seg["p_paddr"]
            data = seg.data()[: seg["p_filesz"]]
            uc.mem_write(paddr, data)

        vec = uc.mem_read(origin, 8)
        initial_msp, reset_vec = struct.unpack("<2I", vec)
        if initial_msp != SRAM_BASE + SRAM_BYTES:
            fail(image, f"vector MSP 0x{initial_msp:08x} != 0x{SRAM_BASE + SRAM_BYTES:08x}")

        invalid_access: list[str] = []

        def on_mem_invalid(_uc, access, address, size, value, _user):
            kinds = {
                UC_MEM_READ_UNMAPPED: "READ_UNMAPPED",
                UC_MEM_WRITE_UNMAPPED: "WRITE_UNMAPPED",
                UC_MEM_FETCH_UNMAPPED: "FETCH_UNMAPPED",
            }
            invalid_access.append(
                f"{kinds.get(access, str(access))} addr=0x{address:08x} size={size} val=0x{value:x}"
            )
            return False

        uc.hook_add(UC_HOOK_MEM_INVALID, on_mem_invalid)
        uc.reg_write(UC_ARM_REG_MSP, initial_msp)
        uc.reg_write(UC_ARM_REG_SP, initial_msp)
        uc.mem_write(0xE000_ED08, struct.pack("<I", origin))  # SCB->VTOR

        main_addr = syms["main"] & ~1
        try:
            uc.emu_start(reset_vec, main_addr, count=200_000)
        except UcError as exc:
            detail = "; ".join(invalid_access) if invalid_access else str(exc)
            fail(image, f"Unicorn fault before main (0x{main_addr:08x}): {detail}")

        if invalid_access:
            fail(image, f"invalid memory access: {'; '.join(invalid_access)}")

        pc = uc.reg_read(UC_ARM_REG_PC) & ~1
        sp = uc.reg_read(UC_ARM_REG_SP)
        if pc != main_addr:
            fail(image, f"stopped at PC=0x{pc:08x} instead of main=0x{main_addr:08x}")
        if not (SRAM_BASE + 0x1000 <= sp <= SRAM_BASE + SRAM_BYTES):
            fail(image, f"unexpected SP=0x{sp:08x} at main entry")

        sbss, ebss = syms["__sbss"], syms["__ebss"]
        if ebss > sbss:
            bss_bytes = bytes(uc.mem_read(sbss, ebss - sbss))
            if any(b != 0 for b in bss_bytes):
                fail(image, f".bss [0x{sbss:08x}, 0x{ebss:08x}) was not completely zeroed")

        sdata, edata, sidata = syms["__sdata"], syms["__edata"], syms["__sidata"]
        if edata > sdata:
            ram_data = bytes(uc.mem_read(sdata, edata - sdata))
            rom_data = bytes(uc.mem_read(sidata, edata - sdata))
            if ram_data != rom_data:
                fail(image, f".data [0x{sdata:08x}, 0x{edata:08x}) did not match Flash LMA 0x{sidata:08x}")

        print(
            f"[startup_audit:{image}] OK ({bin_name}) reset=0x{reset_vec:08x} -> main=0x{main_addr:08x} "
            f"sp=0x{sp:08x} bss_zeroed={ebss - sbss}B data_copied={edata - sdata}B"
        )


def main() -> int:
    repo = pathlib.Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--image",
        action="append",
        choices=sorted(TARGETS),
        help="Image(s) to emulate (defaults to boot and app-a)",
    )
    parser.add_argument(
        "--elf-dir",
        type=pathlib.Path,
        default=repo / "build/rust-target/thumbv7m-none-eabi/release",
        help="Directory containing compiled firmware ELFs",
    )
    args = parser.parse_args()
    for img in args.image or ["boot", "app-a"]:
        bin_name, _ = TARGETS[img]
        candidate = args.elf_dir / f"{bin_name}.elf"
        if not candidate.exists():
            candidate = args.elf_dir / bin_name
        emulate_reset_to_main(img, candidate)
    return 0


if __name__ == "__main__":
    sys.exit(main())
