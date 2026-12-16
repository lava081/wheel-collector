# `wheel-collector` Engineering Guidelines

## Scope & Architecture

- **Target Hardware**: LCKFB DiKuoXing (`立创·地阔星`) STM32F103C8T6 core board (`8 MHz` HSE -> `72 MHz` PLL, `64 KiB` Flash, `20 KiB` SRAM, onboard Type-C wired directly to native USB FS `PA11 / PA12`, active-low user LED on `PC13`).
- **Flash Partition Layout (`64 KiB`, `64 x 1 KiB` pages)**:
  - `Boot` (`0x0800_0000 .. 0x0800_6000`, `24 KiB`, Pages `0..23`): `H7BL` USB CDC-ACM bootloader (`1.5 s` normal cold-boot wait, `30 s` maintenance window), `ENV` manifest & whole-image CRC-32C verifier, clean `HSI` + `SCB->VTOR = 0x0800_6000` handoff.
  - `APP_A` (`0x0800_6000 .. 0x0800_FC00`, `39 KiB`, Pages `24..62`): foreground `no_std` collector providing `100 Hz` dual-channel wheel speed (`PA0 / TIM2_CH1` left, `PA6 / TIM3_CH1` right via external `LMV393` Schmitt comparator frontend), 12V supply monitoring (`PB0 / ADC1_IN8` + internal `VREFINT`), and host-gated dual-rear SR04T-A1 ultrasonic ranging (`USART2 PA2/PA3` rear-left, `USART3 PB10/PB11` rear-right, `9600-8-N-1`, silent boot probe + alternating trigger) over single-packet (`<= 64 B`) `wire_v2`.
  - `ENV` (`0x0800_FC00 .. 0x0801_0000`, `1 KiB`, Page `63`, no firmware generated): independent Flash erase block holding the `32 B` `APP_A` commit manifest at `0x0800_FC00` plus `992 B` reserved for non-volatile parameters.
- **Mass-Production Unified Enumeration**:
  - Both `Boot` and `APP_A` MUST keep constant USB descriptors (`VID = 0x0483`, `PID = 0x5740`, `manufacturer = "yinxicar"`, `product = "wheel-collector"`, `serial_number = "wheel-collector-v1"`). Never embed per-chip UID into USB `iSerialNumber` so `udev/99-wheel-collector.rules` maps every flashed board to `/dev/wheel_collector`.

## Code & Build Rules

1. **Crate Boundaries & Safety**:
   - `wheel-proto`, `wheel-contract`, `wheel-collector`, `wheel-boot`, and `wheel-app-a` enforce `#![no_std]` and `#![forbid(unsafe_code)]`.
   - All MMIO, NVIC, Flash page programming, and USB peripheral glue lives exclusively inside `wheel-platform` (`#![deny(unsafe_op_in_unsafe_fn)]`), split by `boot-hw` and `app-hw` Cargo features so neither partition links dead drivers.
2. **Protocol Source of Truth**:
   - Edit `protocol/v2/wheel.proto` and `protocol/v2/schema.json` together, regenerate `rust/proto/src/generated.rs` via `python3 rust/proto/tools/generate.py`, and verify with `python3 rust/proto/tools/generate.py --check`.
3. **CI/CD & Toolchain-Free Host Policy**:
   - Production `wheel-boot.elf`, `wheel-app-a.elf`, and the unified blank-board Intel HEX `wheel-factory.hex` (`Boot` + `APP_A` + matching 32 B `ENV` commit manifest) are built, static-audited (`rust/platform/audit_elf.py`), Unicorn Reset-emulated (`rust/platform/startup_audit.py`), and published to GitHub Releases (`<version>-<short-sha>`) by `.github/workflows/build-firmware.yml`, triggered strictly on `rust/**` and `protocol/**` changes (host-only `tools/**`, `udev/**`, and doc edits never trigger firmware builds).
   - Semantic versioning (`rust/Cargo.toml` `[workspace.package].version`, exposed via `HELLO.version`): increment `PATCH` (`x.y.Z`) on compatible firmware changes, increment `MINOR` (`x.Y.0`) when coordinated host changes are required, and increment `MAJOR` (`X.0.0`) only on explicit human instruction.
   - Do not install Rust or `arm-none-eabi-*` toolchains on vehicle runtime hosts; fetch Release ELFs via `tools/wheel_release_fetch.py`, flash blank boards once via `tools/wheel_flash_factory.py` + official prebuilt `probe-rs`, and update `APP_A` over Type-C USB CDC via `tools/wheel_boot_cli.py` (all pure Python 3 stdlib).
4. **Git & Instruction Sync**:
   - Work directly on `main`. Keep `AGENT.md` and `AGENT.zh-CN.md` synchronized in the same commit.
