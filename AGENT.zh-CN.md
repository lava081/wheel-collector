# `wheel-collector` 工程规范

## 职责边界与分区架构

- **目标硬件**：立创·地阔星（`LCKFB-DKX-STM32F103C8T6`）核心板（`8 MHz` HSE 倍频至 `72 MHz` PLL，`64 KiB` Flash，`20 KiB` SRAM，板载 Type-C 直连原生全速 USB `PA11 / PA12`，`PC13` 低电平有效状态灯）。
- **Flash 分区布局（`64 KiB`，64 页 × `1 KiB`）**：
  - `Boot`（`0x0800_0000 .. 0x0800_6000`，`24 KiB`，Pages `0..23`）：`H7BL` USB CDC-ACM 引导程序（冷启动保持 `1.5 s` 窗口，维护模式 `30 s`）、读取 `ENV` 分区提交清单并校验 `APP_A` 整包 CRC-32C、跳转前复位 USB/`TIM4` 并回切 `HSI` 与设置 `SCB->VTOR = 0x0800_6000`。
  - `APP_A`（`0x0800_6000 .. 0x0800_FC00`，`39 KiB`，Pages `24..62`）：纯同步 `no_std` 采集器，严格按页隔离于 `ENV` 之外，通过单包（`<= 64 B`）`wire_v2` 协议提供 `100 Hz` **双通道轮速上报**（外置 `LMV393` 迟滞比较器接入 `PA0 / TIM2_CH1` 左轮、`PA6 / TIM3_CH1` 右轮 `1 MHz` 硬件双沿捕获）、**12V 供电电压查询**（`PB0 / ADC1_IN8` + 内部 `VREFINT` 比例校准）以及主机启停控制的**后置双路 SR04T-A1 超声波测距**（`USART2 PA2/PA3` 左后、`USART3 PB10/PB11` 右后，`9600-8-N-1`，开机静默探测 + 交替触发固定频率上报）。
  - `ENV`（`0x0800_FC00 .. 0x0801_0000`，`1 KiB`，Page `63`，不生成固件）：独立物理擦除块，在 `0x0800_FC00` 存放 `32 B` `APP_A` 提交清单，页内剩余 `992 B` 预留给后续非易失环境/标定参数。
- **量产统一枚举约束**：
  - `Boot` 与 `APP_A` 必须保持完全一致且恒定的 USB 描述符（`VID = 0x0483`、`PID = 0x5740`、`manufacturer = "yinxicar"`、`product = "wheel-collector"`、`serial_number = "wheel-collector-v1"`）。严禁将芯片 UID 写入 USB `iSerialNumber`，确保单条 `udev/99-wheel-collector.rules` 将任意刷写该固件的核心板统一映射为 `/dev/wheel_collector`。

## 代码与构建约束

1. **Crate 安全边界**：
   - `wheel-proto`、`wheel-contract`、`wheel-collector`、`wheel-boot`、`wheel-app-a` 强制 `#![no_std]` 与 `#![forbid(unsafe_code)]`。
   - 寄存器访问、NVIC、Flash 页擦写与 USB 驱动封装统一收敛于 `wheel-platform`（`#![deny(unsafe_op_in_unsafe_fn)]`），并通过 `boot-hw` / `app-hw` 特性隔离，避免跨分区链接无关外设代码。
2. **协议单一真源**：
   - 修改协议时同步更新 `protocol/v2/wheel.proto` 与 `protocol/v2/schema.json`，执行 `python3 rust/proto/tools/generate.py` 重新生成 `rust/proto/src/generated.rs` 并通过 `--check` 校验。
3. **CI/CD 与车端零工具链策略**：
   - 生产固件 `wheel-boot.elf`、`wheel-app-a.elf` 与整片出厂 Intel HEX `wheel-factory.hex`（内含 `Boot` + `APP_A` + 匹配的 `32 B` `ENV` 提交清单）统一由 `.github/workflows/build-firmware.yml` 并行编译、ELF 静态边界审计（`rust/platform/audit_elf.py`）、Unicorn Cortex-M3 复位启动仿真（`rust/platform/startup_audit.py`）并发布至 GitHub Releases（`<version>-<short-sha>`）；仅 `rust/**` 与 `protocol/**` 变动触发构建，修改文档、`tools/**` 或 `udev/**` 不触发固件构建。
   - 语义版本号规则（真源 `rust/Cargo.toml` `[workspace.package].version`，经 `HELLO.version` 提供板侧版本号查询）：固件有变化且主机端兼容时推进小版本（`PATCH`），主机端需同步变更时推进中版本（`MINOR`），大版本（`MAJOR`）仅限人工明确指定推进。
   - 车端宿主机不安装 Rust 或 `arm-none-eabi-*` 编译工具链；使用纯 Python 3 标准库脚本 `tools/wheel_release_fetch.py` 拉取 Release 固件，空片首刷使用 `tools/wheel_flash_factory.py` 调用官方预编译 `probe-rs`，日常升级直接通过 Type-C `/dev/wheel_collector` 运行 `tools/wheel_boot_cli.py`。
4. **分支与文档同步**：
   - 始终在 `main` 分支演进；修改工程约定须在同一提交内同步更新 `AGENT.md` 与 `AGENT.zh-CN.md`。
