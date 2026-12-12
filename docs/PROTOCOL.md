# `wire_v3` Protocol & Bootloader Contract (`wheel-collector`)

`wheel-collector` reuses the COBS-framed, CRC-32C-authenticated `wire_v3` envelope and `no_std` Protobuf code generator from `H743_Localization_Fusion_CAN`, pruned to **dual-channel wheel speed active query**, **12V input supply active query**, and **runtime Bootloader transition** over the LCKFB DiKuoXing onboard Type-C USB CDC-ACM virtual serial link (`/dev/wheel_collector`).

## 1. Transport & Unified USB Identity

| Attribute | Value | Purpose |
| --- | --- | --- |
| Physical port | Onboard Type-C (`PA11 USBDM`, `PA12 USBDP`) | Native STM32F103 Full-Speed USB 2.0 CDC-ACM |
| `idVendor` / `idProduct` | `0x0483` / `0x5740` | Fixed across `Boot` and `APP_A` |
| `manufacturer` / `product` | `yinxicar` / `wheel-collector` | Matched by `udev/99-wheel-collector.rules` |
| `serial_number` | `wheel-collector-v1` | **Intentionally constant** across all chips so one static `udev` rule enumerates any flashed board on any port as `/dev/wheel_collector` |
| Per-chip silicon UID | `HELLO.device_uid` (`12 B`) | True 96-bit UID from `0x1FFF_F7E8` reported at the Protobuf layer |

Before enabling the USB transceiver on startup or reset, both `Boot` and `APP_A` pull `PA12 (USB D+)` low for `20 ms` so the Linux host cleanly re-enumerates `/dev/wheel_collector` across soft resets and `Boot <-> APP_A` transitions without unplugging the Type-C cable.

## 2. `APP_A` `wire_v3` Framing (`protocol/v3/`)

Every `APP_A` packet is COBS-encoded and terminated by a single `0x00` delimiter (`RAW_CAPACITY = 256`, `ENCODED_CAPACITY = 260`).

- **Normal envelope (`<BB16sIQ` = `30 B` header + Protobuf payload + `4 B` little-endian CRC-32C)**:
  - Used by `HELLO (1)`, `POWER_SAMPLE_REQ (20)`, `POWER_SAMPLE (21)`, `WHEEL_SAMPLE_REQ (22)`, `WHEEL_SAMPLE (23)`, and `HELLO_REQ (24)`.
  - Fields: `wire_version = 3` (`u8`), `kind` (`u8`), `boot_id` (`[u8; 16]`), `sequence` (`u32`), `tx_tick_us` (`u64`).
- **Transaction envelope (`<BB16sI` = `22 B` header + Protobuf payload + `4 B` little-endian CRC-32C)**:
  - Used by `BOOT_ENTER_REQ (249)` and `BOOT_ENTER_ACK (250)`.
  - Fields: `wire_version = 3` (`u8`), `kind` (`u8`), `boot_id` (`[u8; 16]`), `attempt_sequence` (`u32`).

### Message Kinds

| Kind ID | Message | Direction | Summary |
| --- | --- | --- | --- |
| `1` | `HELLO` | `MCU -> Host` (on-demand reply to `HELLO_REQ`, zero periodic broadcast) | Reports `boot_valid`, `boot_id` (informational in envelope), `device_uid` (`12 B`), `build` (`wheel-collector-<MAJOR.MINOR.PATCH>[-<short-sha>]` board firmware version query), `tick_hz = 1_000_000`, `capabilities = 0x1F` |
| `20` | `POWER_SAMPLE_REQ` | `Host -> MCU` | Nonzero 16-byte `request_nonce`; no `boot_id` session authentication required (host may send all-zero `boot_id`) |
| `21` | `POWER_SAMPLE` | `MCU -> Host` | Echoes `echo_nonce`, `status` (`Wire_power_status`), `sample_tick_us`, calibrated `input_voltage_v` (`11:1` divider on `PB0 / ADC1_IN8` calibrated against `VREFINT / ADC1_IN17`), `raw_pc1`, `raw_ref`, `vdda_mv`, `resolution_bits = 12` |
| `22` | `WHEEL_SAMPLE_REQ` | `Host -> MCU` | Nonzero 16-byte `request_nonce`; no `boot_id` session authentication required (host may send all-zero `boot_id`) |
| `23` | `WHEEL_SAMPLE` | `MCU -> Host` | Echoes `echo_nonce`, `status` (`Wire_wheel_status`), `150 ms` / 64-pulse dual-capped sliding-window (`1 ~ 100 km/h`) `left_mps` / `right_mps` (`0.650 m` nominal wheel diameter, `160` events/rev, pulse-width forward/reverse sign), window bounds, cumulative `left_pulse_count` / `right_pulse_count`, `left_age_ms` / `right_age_ms`, `left_valid` / `right_valid`, `direction_mismatch`, `event_time_valid` |
| `24` | `HELLO_REQ` | `Host -> MCU` | Nonzero 16-byte `request_nonce`; queries `HELLO (1)` on demand without `boot_id` authentication |
| `249` | `BOOT_ENTER_REQ` | `Host -> MCU` | Nonzero 16-byte `request_nonce` (no `boot_id` authentication required); arms BKP `DR1..DR8` boot-entry marker after `BOOT_ENTER_ACK` is ACKed by USB host |
| `250` | `BOOT_ENTER_ACK` | `MCU -> Host` | Confirms `request_nonce` (`status = 0`); MCU resets into `Boot` only after Bulk IN PMA flush |

Regenerate or check `rust/proto/src/generated.rs` whenever `protocol/v3/h743.proto` or `protocol/v3/schema.json` changes:

```bash
python3 rust/proto/tools/generate.py
python3 rust/proto/tools/generate.py --check
```

## 3. `Boot` Partition & `H7BL` Maintenance Protocol

STM32F103C8T6 (`64 KiB` Flash, `1 KiB` pages; `20 KiB` SRAM):

- **`Boot` (`0x0800_0000 .. 0x0800_6000`, `24 KiB`, Pages `0..23`)**:
  - Auto-boots `APP_A` after `1.5 s` on normal reset if the `32 B` commit manifest stored in the dedicated `ENV` partition (`0x0800_FC00`, `MANIFEST_MAGIC = 0x314D_3748`), Cortex-M3 vector table, and whole-image CRC-32C pass validation.
  - Holds a `30 s` maintenance window when entered via `BOOT_ENTER_REQ` (BKP `DR1..DR8` marker + software reset) or after receiving `H7BL` `INFO`.
  - Before branching to `APP_A`, shuts down USB & `TIM4`, switches `SYSCLK` back to `HSI` with `PLL` disabled, clears NVIC/SysTick, sets `SCB->VTOR = 0x0800_6000`, loads `MSP`, and jumps to `APP_A` `Reset`.
- **`APP_A` (`0x0800_6000 .. 0x0800_FC00`, `39 KiB`, Pages `24..62`)**:
  - `39,936 B` page-aligned linkable image area completely isolated from the `ENV` erase page.
  - Updated over Type-C USB CDC using `H7BL` binary packets (`INFO = 1`, `BEGIN = 2`, `DATA = 3` [224 B chunks], `COMMIT = 4`, `RUN = 5`, `ABORT = 6`) via `tools/wheel_boot_cli.py`.
- **`ENV` (`0x0800_FC00 .. 0x0801_0000`, `1 KiB`, Page `63`, no firmware generated)**:
  - Independent Flash erase block storing the `32 B` `APP_A` commit manifest at `0x0800_FC00` (erased first on `BEGIN`, written last on `COMMIT`), leaving `992 B` reserved for future non-volatile environment/calibration data.
