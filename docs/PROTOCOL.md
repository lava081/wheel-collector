# `wire_v2` Protocol & Bootloader Contract (`wheel-collector`)

`wheel-collector` uses an ultra-compact, single-USB-packet (`<= 64 B` FS Bulk) COBS + CRC-32C + `no_std` Protobuf `wire_v2` protocol for **on-demand firmware version query**, **dual-channel wheel speed query**, **12V supply voltage query**, and **runtime Bootloader transition** over the LCKFB DiKuoXing onboard Type-C USB CDC-ACM virtual serial link (`/dev/wheel_collector`).

## 1. Transport & Unified USB Identity

| Attribute | Value | Purpose |
| --- | --- | --- |
| Physical port | Onboard Type-C (`PA11 USBDM`, `PA12 USBDP`) | Native STM32F103 Full-Speed USB 2.0 CDC-ACM (`64 B` Bulk EP) |
| `idVendor` / `idProduct` | `0x0483` / `0x5740` | Fixed across `Boot` and `APP_A` |
| `manufacturer` / `product` | `yinxicar` / `wheel-collector` | Matched by `udev/99-wheel-collector.rules` |
| `serial_number` | `wheel-collector-v1` | **Intentionally constant** across all chips so one static `udev` rule enumerates any flashed board on any port as `/dev/wheel_collector` |

Before enabling the USB transceiver on startup or reset, both `Boot` and `APP_A` pull `PA12 (USB D+)` low for `20 ms` so the Linux host cleanly re-enumerates `/dev/wheel_collector` across soft resets and `Boot <-> APP_A` transitions without unplugging the Type-C cable.

## 2. `APP_A` `wire_v2` Framing (`protocol/v2/`)

Every `APP_A` packet is COBS-encoded and terminated by a single `0x00` delimiter (`RAW_CAPACITY = 128`, `ENCODED_CAPACITY = 132`):

```text
COBS( [4 B Header <BBH>] + [N B Protobuf payload] + [4 B CRC-32C LE] ) + 0x00
```

- **Uniform 4-byte Header (`<BBH`, little-endian)**:
  - `version` (`u8`): fixed `2`
  - `kind` (`u8`): message kind ID (`1`, `20`, `21`, `22`, `23`, `24`, `249`, `250`)
  - `seq` (`u16`): wrapping transaction ID echoed verbatim by the MCU reply (also used for 8-slot `BOOT_ENTER_REQ` deduplication)
- **CRC-32C (Castagnoli, reflected `0x82F63B78`, init/xor `0xFFFFFFFF`, `4 B` LE)**: covers `[4 B Header + N B Protobuf payload]`.
- **Single-Packet Guarantee**: every request (`10 B`) and every response (`12 B .. 59 B` worst case) fits inside a single `64 B` USB Full-Speed Bulk packet.
- **100 Hz Wheel Push + On-Demand Auxiliary Queries**: while USB CDC DTR is connected, `APP_A` pushes `WHEEL_SAMPLE` at `100 Hz` (`10 ms`, aligned with CAN `0x151` rear motor feedback) using a `35 ms / 64-pulse` adaptive sliding window (`1`-interval low-speed fallback) with per-side overcapture isolation; `HELLO_REQ`, `POWER_SAMPLE_REQ`, `WHEEL_SAMPLE_REQ`, and `BOOT_ENTER_REQ` remain strictly on-demand without `boot_nonce` auth.

### Message Kinds

| Kind ID | Message | Direction | Payload Fields (`proto2 required`) | Typical / Max Wire |
| --- | --- | --- | --- | --- |
| `24` | `HELLO_REQ` | `Host -> MCU` | Empty (`0 B`) | `10 B` / `10 B` |
| `1` | `HELLO` | `MCU -> Host` | `1: version (ascii16, CARGO_PKG_VERSION)`, `2: capabilities (u32 = 0x3F)` | `~19 B` / `34 B` |
| `20` | `POWER_SAMPLE_REQ` | `Host -> MCU` | Empty (`0 B`) | `10 B` / `10 B` |
| `21` | `POWER_SAMPLE` | `MCU -> Host` | `1: status (u8)`, `2: sample_tick_us (u64)`, `3: input_voltage_v (f32)`, `4: vdda_mv (u16)`, `5: resolution_bits (u8 = 12)` | `~27 B` / `36 B` |
| `22` | `WHEEL_SAMPLE_REQ` | `Host -> MCU` | Empty (`0 B`) | `10 B` / `10 B` |
| `23` | `WHEEL_SAMPLE` | `MCU -> Host` | `1: status (u8)`, `2: sample_tick_us (u64)`, `3: left_mps (f32)`, `4: right_mps (f32)`, `5: left_pulse_count (u32)`, `6: right_pulse_count (u32)`, `7: left_age_ms (u32)`, `8: right_age_ms (u32)`, `9: flags (u8, 0..7)` | `~39 B` / `59 B` |
| `25` | `ULTRASONIC_CTRL_REQ` | `Host -> MCU` | `1: enabled (u8 0..1)`, `2: period_ms (u16 0..1000, 0=160ms)` | `14 B` / `16 B` |
| `26` | `ULTRASONIC_CTRL_ACK` | `MCU -> Host` | `1: enabled (u8)`, `2: period_ms (u16)`, `3: flags (u8 0..15)` | `15 B` / `18 B` |
| `27` | `ULTRASONIC_SAMPLE` | `MCU -> Host` | `1: status (u8)`, `2: sample_tick_us (u64)`, `3: left_mm (u16)`, `4: right_mm (u16)`, `5: left_age_ms (u32)`, `6: right_age_ms (u32)`, `7: flags (u8 0..63)` | `~30 B` / `49 B` |
| `249` | `BOOT_ENTER_REQ` | `Host -> MCU` | Empty (`0 B`) | `10 B` / `10 B` |
| `250` | `BOOT_ENTER_ACK` | `MCU -> Host` | `1: status (u8 = 0 ACCEPTED)` | `12 B` / `12 B` |

- **`HELLO.capabilities` (`0x3F`)**: `bit0=host_rx`, `bit1=collector_only`, `bit2=on_demand_power`, `bit3=periodic_wheel_100hz`, `bit4=on_demand_hello`, `bit5=ultrasonic_dual_rear` (`USART2` `PA2/PA3` rear-left + `USART3` `PB10/PB11` rear-right SR04T-A1 `9600-8-N-1`, silent startup probe, host-gated alternating trigger).
- **`WHEEL_SAMPLE.flags` (`0..7`)**: `bit0 (1) = left_valid`, `bit1 (2) = right_valid`, `bit2 (4) = direction_mismatch`.
- **NaN Discipline**: only `status == 0 (OK)` qualifies finite `input_voltage_v` / `left_mps` / `right_mps`; non-OK status carries IEEE-754 `NaN` and never masquerades as `0.0`.

Regenerate or check `rust/proto/src/generated.rs` whenever `protocol/v2/wheel.proto` or `protocol/v2/schema.json` changes:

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
