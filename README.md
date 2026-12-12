# wheel-collector

基于 **立创·地阔星（`LCKFB-DKX-STM32F103C8T6`）** 核心板的双通道车规两线制电流环轮速与 12V 供电电压采集固件（Rust `no_std`，`Boot / APP_A` 双分区，板载 Type-C 原生 USB CDC-ACM `wire_v2` 极简主动查询协议）。

## 核心特性

- **极简 `wire_v2` 单包主动查询（全帧 `<= 64 B`）**：统一 `4 B` 帧头（`<BBH`: `version=2`, `kind`, `seq16`）+ `no_std` Protobuf + `4 B` CRC-32C + COBS，取消周期广播与鉴权字段，所有请求固定 `10 B`、所有应答严格落入单个 `64 B` USB FS Bulk 硬件包内；打开 `/dev/wheel_collector` 即可一问一答查询 **板侧版本/能力（`HELLO_REQ/24 -> HELLO/1`）**、**双通道前轮速度（`WHEEL_SAMPLE_REQ/22 -> WHEEL_SAMPLE/23`）** 与 **12V 输入电压（`POWER_SAMPLE_REQ/20 -> POWER_SAMPLE/21`）**。
- **硬件级 `1 μs` 脉宽方向解码 + 滑动窗口 M/T 测速**：外置双路开集比较器 `LMV393` 构成带迟滞的施密特整形前端，接入 STM32F103 `TIM2_CH1 (PA0)` 与 `TIM3_CH1 (PA6)` 硬件 PWM 双沿输入捕获，精准识别正反转脉宽（短脉冲 `50..=130 μs`、长脉冲 `140..=230 μs`，连续 3 脉冲锁存方向）并在 `150 ms` / `64` 脉冲双封顶滑动窗内（覆盖 `1 ~ 100 km/h`）以纯 64 位定点/单精度完成无 FPU 低延迟测速。
- **量产级单条 `udev` 统一枚举**：`Boot` 与 `APP_A` 固化完全相同的 USB 描述符（`0483:5740`，`product="wheel-collector"`，固定 `serial="wheel-collector-v1"`）；单条 `udev/99-wheel-collector.rules` 即可将任意批次核心板在任意 USB 口统一固定为 `/dev/wheel_collector`。
- **`Boot / APP_A / ENV` 独立块分区与零工具链在线升级**：`Boot`（`24 KiB`，冷启动保持 `1.5 s` 窗口）、`APP_A`（`39 KiB`）与独立 `ENV` 元数据块（`1 KiB`，不生成固件，存放 `32 B` 提交清单）严格按 Flash 页隔离；`APP_A` 支持 `BOOT_ENTER_REQ (249)` 免按键热切回 `Boot` 并通过纯 Python 3 标准库脚本直接解析 `.elf` 在线刷写。
- **自动化 GitHub Actions 编译、审计与发版**：每次推送 `main` 并行完成协议一致性检查、宿主机单元测试、双目标 `clippy -D warnings`、ELF 段/中断向量静态边界审计、Unicorn Cortex-M3 `Reset -> main` 启动仿真，并自动发布 `wheel-boot.elf`、`wheel-app-a.elf` 与整片出厂固件 `wheel-factory.hex` 到 GitHub Releases。

## 硬件引脚与前端电路

| 功能 | 核心板引脚 | STM32F103 外设 | 前端电路参数 |
| --- | --- | --- | --- |
| 板载上位机通信 | 板载 `Type-C`（`PA11` / `PA12`） | 原生 `USB FS` (`CDC-ACM`) | 直连板载 Type-C（启动时固件拉低 `PA12` `20 ms` 触发主机自动重枚举） |
| 左前轮电流环脉冲输入 | `PA0` | `TIM2_CH1` + `CH2`（`1 MHz` 硬件双沿捕获） | `100 Ω \|\| 10 nF` 采样，`LMV393`（`+3.3V` 供电，输出 `2.2 kΩ` 上拉至 `3.3V`，`V_TH+ = 1.081 V` / `V_TH- = 0.922 V`） |
| 右前轮电流环脉冲输入 | `PA6` | `TIM3_CH1` + `CH2`（`1 MHz` 硬件双沿捕获） | 同左前轮（`LMV393` 另一通道） |
| 12V 供电电压监测 | `PB0` | `ADC1_IN8` + 内部 `ADC1_IN17 (VREFINT)` | `100 kΩ / 10 kΩ`（`11:1` 分压）`\|\| 100 nF` 滤波，注意使用独立无板载 LED 的 `PB0` |
| 运行/连接状态指示 | `PC13` | `GPIOC_13` | 核心板板载低电平点亮 LED（USB CDC 打开 DTR 时常亮） |

## Flash 分区布局（STM32F103C8T6 `64 KiB` Flash / `20 KiB` SRAM）

| 分区 | 地址范围 | 容量 | 产物 | 说明 |
| --- | --- | --- | --- | --- |
| `Boot` | `0x0800_0000 .. 0x0800_6000` | `24 KiB`（Pages `0..23`） | `wheel-boot.elf` | `H7BL` USB CDC 升级器，正常复位 `1.5 s` 自动校验跳转 `APP_A`，升级请求保持 `30 s` 窗口 |
| `APP_A` | `0x0800_6000 .. 0x0800_FC00` | `39 KiB`（Pages `24..62`） | `wheel-app-a.elf` | `wire_v2` 轮速与 12V 采集固件，严格页对齐，与 `ENV` 物理擦除页完全隔离 |
| `ENV` | `0x0800_FC00 .. 0x0801_0000` | `1 KiB`（Page `63`） | 不生成固件 | 独立元数据擦除块：`0x0800_FC00` 存放 `32 B` `APP_A` 提交清单，页内剩余 `992 B` 预留给非易失环境/标定参数 |

## 量产部署与日常升级流程（宿主机零编译工具链）

### 1. 安装统一 `udev` 规则（每台工控机执行一次）

```bash
sudo cp udev/99-wheel-collector.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

插入任意刷写本固件的地阔星核心板 Type-C 口，均稳定枚举为 `/dev/wheel_collector`。

### 2. 拉取最新 GitHub Release 固件产物

```bash
python3 tools/wheel_release_fetch.py
```

脚本使用纯 Python 3 标准库下载最新 Release 的 `wheel-boot.elf`、`wheel-app-a.elf` 与 `wheel-factory.hex` 至 `build/releases/<tag>/` 并校验 SHA-256。

### 3. 裸片首次整片烧录（推荐一把刷完，ST-Link / J-Link / DAPLink SWD）

```bash
# 推荐：直接一次性刷入 Boot + APP_A + 匹配的 ENV 提交清单（也可用 STM32CubeProgrammer / J-Flash 直接烧录 wheel-factory.hex）
python3 tools/wheel_flash_factory.py --factory-hex build/releases/<tag>/wheel-factory.hex --flash

# 仅单独烧录 Bootloader（仅擦写 Boot 分区）
python3 tools/wheel_flash_factory.py --boot build/releases/<tag>/wheel-boot.elf --flash
```

烧录完成后核心板通过 Type-C 直接枚举 `/dev/wheel_collector` 并自动启动 `APP_A`。

### 4. 通过 Type-C 在线刷写或升级 `APP_A`

```bash
python3 tools/wheel_boot_cli.py flash --slot A --image build/releases/<tag>/wheel-app-a.elf
```

无论当前板卡处于 `Boot` 还是正在运行 `APP_A`，`wheel_boot_cli.py` 均会自动完成 `BOOT_ENTER_REQ -> USB 重枚举 -> BEGIN/DATA/COMMIT -> RUN` 全流程并切入新固件。

### 5. 上位机主动查询轮速与 12V 电压

```bash
# 单次同时查询轮速与 12V 输入电压（输出 JSON）
python3 tools/wheel_query_cli.py --mode both --count 1

# 查询板侧固件版本号（HELLO.version）
python3 tools/wheel_query_cli.py --mode version

# 以 20 Hz 连续轮询轮速
python3 tools/wheel_query_cli.py --mode wheel --count 0 --hz 20
```

## 版本号与 CI 触发规范

固件版本号在 `rust/Cargo.toml` 的 `[workspace.package].version` 中定义，采用标准三段式语义版本号 `MAJOR.MINOR.PATCH`（CI 自动发布标签格式为 `<版本>-<短提交哈希>`，并嵌入板端 `HELLO.version` 供上位机实时查询）：

- **小版本号（PATCH，`x.y.Z`）**：板端固件有变化（功能新增、兼容改进、缺陷修复）且主机端无需协同改动时递增。
- **中版本号（MINOR，`x.Y.0`）**：主机端需要一起变更（协议结构、字段语义或枚举契约调整）时递增，并将小版本号归零。
- **大版本号（MAJOR，`X.0.0`）**：仅限人工明确指定推进，禁止自动递增。
- **CI 构建触发边界**：`.github/workflows/build-firmware.yml` 仅监听 `rust/**` 与 `protocol/**` 路径；仅修改文档、宿主机脚本（`tools/**`）或 `udev/**` 规则不会触发固件构建与发版。

## 本地开发与校验（开发机 / CI）

```bash
python3 rust/proto/tools/generate.py --check
./rust/cargo.sh fmt --all -- --check
./rust/cargo.sh test --locked --target x86_64-unknown-linux-gnu --workspace --lib
./rust/cargo.sh clippy --locked --target x86_64-unknown-linux-gnu --workspace --lib -- -D warnings
./rust/cargo.sh clippy --locked -p wheel-boot --features firmware -- -D warnings
./rust/cargo.sh clippy --locked -p wheel-app-a --features firmware -- -D warnings
./rust/cargo.sh build --locked --release -p wheel-boot --features firmware
./rust/cargo.sh build --locked --release -p wheel-app-a --features firmware
python3 rust/platform/audit_elf.py --image boot --image app-a
python3 rust/platform/startup_audit.py --image boot --image app-a
```

协议字段与状态码完整定义见 [`docs/PROTOCOL.md`](docs/PROTOCOL.md)。
