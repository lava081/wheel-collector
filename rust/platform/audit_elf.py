#!/usr/bin/env python3
"""Audit STM32F103C8T6 Cortex-M3 dual-partition firmware ELFs (Boot & APP_A)."""
from __future__ import annotations

import argparse
import pathlib
import struct
import sys
from elftools.elf.constants import P_FLAGS, SH_FLAGS
from elftools.elf.elffile import ELFFile

SRAM_START = 0x2000_0000
SRAM_END = 0x2000_5000  # 20 KiB SRAM

TARGETS = {
    "boot": {
        "bin": "wheel-boot",
        "flash_origin": 0x0800_0000,
        "flash_limit": 0x0800_6000,  # 24 KiB
        "vtor_align": 0x100,
        "irqs": {
            30: "TIM4",
        },
    },
    "app-a": {
        "bin": "wheel-app-a",
        "flash_origin": 0x0800_6000,
        "flash_limit": 0x0800_FC00,  # 39 KiB (Pages 24..62); Page 63 is dedicated ENV partition
        "vtor_align": 0x200,
        "irqs": {
            28: "TIM2",
            29: "TIM3",
            30: "TIM4",
        },
    },
}


def fail(image: str, msg: str) -> None:
    raise SystemExit(f"[audit_elf:{image}] FAIL: {msg}")


def read_flash_bytes(elf: ELFFile, addr: int, size: int) -> bytes | None:
    for seg in elf.iter_segments():
        if seg["p_type"] != "PT_LOAD":
            continue
        paddr = seg["p_paddr"]
        filesz = seg["p_filesz"]
        if paddr <= addr and addr + size <= paddr + filesz:
            off = addr - paddr
            return seg.data()[off : off + size]
    return None


def audit_one(image: str, elf_path: pathlib.Path) -> None:
    spec = TARGETS[image]
    if not elf_path.is_file():
        fail(image, f"missing ELF: {elf_path}")

    with elf_path.open("rb") as fp:
        elf = ELFFile(fp)
        if elf.elfclass != 32 or not elf.little_endian or elf["e_machine"] != "EM_ARM":
            fail(image, "expected 32-bit little-endian EM_ARM ELF")

        entry = elf["e_entry"]
        flash_lo = spec["flash_origin"]
        flash_hi = spec["flash_limit"]
        if (entry & 1) == 0 or not (flash_lo <= (entry & ~1) < flash_hi):
            fail(image, f"Thumb entry 0x{entry:08x} outside Flash [0x{flash_lo:08x}, 0x{flash_hi:08x})")
        if (flash_lo % spec["vtor_align"]) != 0:
            fail(image, f"origin 0x{flash_lo:08x} violates Cortex-M3 VTOR alignment")

        load_spans: list[tuple[int, int]] = []
        flash_used_hi = flash_lo
        for seg in elf.iter_segments():
            if seg["p_type"] != "PT_LOAD":
                continue
            vaddr = seg["p_vaddr"]
            paddr = seg["p_paddr"]
            filesz = seg["p_filesz"]
            memsz = seg["p_memsz"]
            flags = seg["p_flags"]
            if memsz == 0:
                continue
            if filesz > memsz:
                fail(image, f"PT_LOAD filesz > memsz at 0x{paddr:08x}")

            if filesz > 0:
                if not (flash_lo <= paddr and paddr + filesz <= flash_hi):
                    fail(
                        image,
                        f"PT_LOAD LMA [0x{paddr:08x}, 0x{paddr + filesz:08x}) escapes slot [0x{flash_lo:08x}, 0x{flash_hi:08x})",
                    )
                for lo, hi in load_spans:
                    if max(lo, paddr) < min(hi, paddr + filesz):
                        fail(image, f"overlapping Flash PT_LOAD around 0x{paddr:08x}")
                load_spans.append((paddr, paddr + filesz))
                flash_used_hi = max(flash_used_hi, paddr + filesz)

            in_flash_vma = flash_lo <= vaddr and vaddr + memsz <= flash_hi
            in_sram_vma = SRAM_START <= vaddr and vaddr + memsz <= SRAM_END
            if not (in_flash_vma or in_sram_vma):
                fail(image, f"PT_LOAD VMA [0x{vaddr:08x}, 0x{vaddr + memsz:08x}) outside Flash/SRAM")
            if in_flash_vma and (flags & P_FLAGS.PF_W):
                fail(image, f"writable Flash segment at 0x{vaddr:08x}")
            if in_sram_vma and (flags & P_FLAGS.PF_X):
                fail(image, f"executable SRAM segment at 0x{vaddr:08x}")

        vec = read_flash_bytes(elf, flash_lo, 4 * (16 + 43))
        if vec is None:
            fail(image, f"missing 59-entry STM32F103 vector table at 0x{flash_lo:08x}")
        words = struct.unpack("<59I", vec)
        msp, reset = words[0], words[1]
        if msp != SRAM_END:
            fail(image, f"initial MSP 0x{msp:08x} != SRAM_END 0x{SRAM_END:08x}")
        if reset != entry:
            fail(image, f"Reset vector 0x{reset:08x} != e_entry 0x{entry:08x}")

        symtab = elf.get_section_by_name(".symtab")
        if symtab is None:
            fail(image, "missing .symtab section")
        syms: dict[str, int] = {}
        for sym in symtab.iter_symbols():
            if sym.name and sym.name not in syms:
                syms[sym.name] = sym["st_value"]

        for irq_num, irq_name in spec["irqs"].items():
            vec_addr = words[16 + irq_num]
            if (vec_addr & 1) == 0 or not (flash_lo <= (vec_addr & ~1) < flash_hi):
                fail(image, f"IRQ {irq_num} ({irq_name}) vector 0x{vec_addr:08x} invalid")
            if irq_name in syms and (syms[irq_name] | 1) != vec_addr:
                fail(
                    image,
                    f"IRQ {irq_num} ({irq_name}) vector 0x{vec_addr:08x} != symbol 0x{syms[irq_name]:08x}",
                )

        sram_hi = SRAM_START
        for sec in elf.iter_sections():
            if not (sec["sh_flags"] & SH_FLAGS.SHF_ALLOC):
                continue
            addr = sec["sh_addr"]
            size = sec["sh_size"]
            if SRAM_START <= addr < SRAM_END:
                sram_hi = max(sram_hi, addr + size)

        flash_used = flash_used_hi - flash_lo
        flash_cap = flash_hi - flash_lo
        sram_used = sram_hi - SRAM_START
        sram_cap = SRAM_END - SRAM_START
        print(
            f"[audit_elf:{image}] OK entry=0x{entry:08x} "
            f"flash={flash_used}/{flash_cap}B ({100.0 * flash_used / flash_cap:.1f}%) "
            f"sram={sram_used}/{sram_cap}B ({100.0 * sram_used / sram_cap:.1f}%)"
        )


def main() -> int:
    repo = pathlib.Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--image",
        action="append",
        choices=sorted(TARGETS),
        help="Image(s) to audit (defaults to boot and app-a)",
    )
    parser.add_argument(
        "--elf-dir",
        type=pathlib.Path,
        default=repo / "build/rust-target/thumbv7m-none-eabi/release",
        help="Directory containing compiled firmware ELFs",
    )
    args = parser.parse_args()
    images = args.image or ["boot", "app-a"]
    for img in images:
        bin_name = TARGETS[img]["bin"]
        candidate = args.elf_dir / f"{bin_name}.elf"
        if not candidate.exists():
            candidate = args.elf_dir / bin_name
        audit_one(img, candidate)
    return 0


if __name__ == "__main__":
    sys.exit(main())
