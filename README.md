# TinyGate-DemoClient

[TinyGate](https://github.com/kanaD3-Chan/TinyGate) 的边缘传感器节点示例（ESP32-C6）：光敏电阻模块 AO 接 GPIO2（ADC1_CH2），按两点定标换算成 0–100% 相对亮度，再以标准 Zigbee ZCL 照度簇上报给 TinyGate 网关。

---

## 仓库内容

| 路径 | 说明 |
| --- | --- |
| `zigbee-node/` | **正式 Zigbee 节点固件**：ESP-IDF v6.1 + `esp-zigbee-lib 2.1.0`（Rust 主程序 + C 组件 `components/tg_node`），Router 角色，EP1 挂 Basic / Identify / Illuminance / Temperature / Humidity（标准簇，由 Rust 传感器表声明） |
| `s3-controller/` | **ESP32-S3 BLE 控制器节点固件**（当前阶段：LEDC PWM 调光）：ESP-IDF v6.1 + `esp-idf-svc 0.53`，GPIO4 输出 PWM 驱动外部 LED；后续在 BLE GATT 服务中接收亮度指令复用同一 `LedPwm` |
| `src/bin/light_sensor.rs` | esp-hal 光敏读数验证固件（`no_std`），输出 mV、百分比和进度条 |
| `src/bin/adc_probe.rs` | esp-hal 七通道 ADC 扫描工具，换引脚时用来找线 |
| `tools/capture_serial.ps1` | 带时间戳抓串口日志到 CSV |
| `zigbee-node/components/esp-zigbee-lib/` | 本地 vendor 的 Zigbee SDK（头文件 + ESP32-C6 release 静态库），离线构建用 |

`zigbee-node/src/main.rs` 里是一张**传感器表**（簇 ID + 配置 + 属性 + 采样函数），
C 组件只提供 `tg_node_start(clusters, count)` 和 `tg_node_set_attribute(...)`；
新增已支持的标准簇传感器只需改 Rust 表与接线。

---

## 硬件接线

### ESP32-S3 BLE 控制器（`s3-controller/`）

- LED：`GPIO4` → 220Ω~1kΩ 电阻 → LED 长脚(+)，LED 短脚(-) → `GND`（高电平点亮）
- LEDC：timer0 / channel0，5 kHz，12-bit（0~4096 duty），上电默认 0%
- BLE 广播名：`TinyGate-LED-<MAC 后 2 字节>`（本机为 `TinyGate-LED-3ee4`）

| 项 | UUID | 说明 |
| --- | --- | --- |
| Service | `6f1a1001-7d3c-4c1e-9a7f-74696e796761` | TinyGate BLE 控制器服务（可发现，连接后无需配对） |
| Brightness 特征（EP1） | `6f1a1002-7d3c-4c1e-9a7f-74696e796761` | Read / Write / Write Without Response / Indicate；值为 1 字节 `0..=100`（%），非法值返回 ATT `Value Not Allowed`，写成功后通过 Indicate 回报新值 |
| Buzzer Power 特征（EP2） | `6f1a1003-7d3c-4c1e-9a7f-74696e796761` | Read / Write / Write Without Response / Indicate；值为 1 字节 `0`（关）/ `1`（开），驱动 `GPIO21` 蜂鸣器（默认低电平触发有源；可选 `TG_BUZZER_ACTIVE_LOW=0` 或 `TG_BUZZER_PWM_HZ=2700` 无源 PWM） |

### ESP32-C6 Zigbee 节点

- 光敏电阻模块：`VCC` → `3V3`，`GND` → `GND`，`AO` → `GPIO2`
- DHT11：`VCC` → `3V3`，`GND` → `GND`，`DATA` → `GPIO19`（建议 `DATA–3V3` 并 4.7–10 kΩ 上拉）
- ESP32-C6 的 ADC1 只连接到 `GPIO0~GPIO6`，`GPIO15` 没有模拟输入功能

## 定标参数

两点线性映射（`zigbee-node/src/main.rs` 与 `src/bin/light_sensor.rs` 中各有同名常量）：

| 常量 | 实测值 | 含义 |
| --- | --- | --- |
| `DARK_MV` | 2470 mV | 手完全遮住光敏电阻 → 0% |
| `BRIGHT_MV` | 62 mV | 台灯拉满贴近 → 100% |

换了模块、动了可调电阻或重新安装后，重新测这两个值填入即可。

## Zigbee 语义（标准 ZCL）

| 项 | 值 |
| --- | --- |
| Profile / Device | HA `0x0104` / Simple Sensor `0x000C` |
| Endpoint 1 | Basic(`0x0000`, ManufacturerName=`TinyGate`, ModelIdentifier=`TG-LIGHT-01`) / Identify(`0x0003`) / Illuminance(`0x0400` server) / Temperature(`0x0402` server) / Relative Humidity(`0x0405` server) |
| 属性 | 照度 `0x0400/0x0000` uint16：`MV = 400 × pct + 1`（0–100% 映射到 1–10000 lx 的对数轴，`lux = 10^((MV-1)/10000)`）；温度 `0x0402/0x0000` int16（0.01 °C）；湿度 `0x0405/0x0000` uint16（0.01 %RH） |
| 上报 | 由网关 Bind + Configure Reporting（min 5 s / max 60 s，变化阈值按簇配置），属性更新由协议栈自动上报 |

---

## 构建与烧录

### 1. Zigbee 节点（正式固件）

需要 ESP-IDF v6.1（本机位于 `C:\Users\sunsi\.espressif\esp-idf\v6.1`）和 `esp` Rust 工具链（`zigbee-node/rust-toolchain.toml` 已指定）。

```powershell
cd zigbee-node
cargo build
espflash flash --chip esp32c6 --port COMx --partition-table partitions.csv `
    target/riscv32imac-esp-espidf/debug/tinygate-node
```

- 修改 C 源码（`components/tg_node/`）后若未重新链接，先 `cargo clean -p tinygate-node` 再 `cargo build`
- 首次启动会开放 60 秒入网窗口：网关先开机，节点每 5 秒尝试 network steering，入网后入网信息存于 `zb_nvs` 分区，重启自动恢复

### 2. ESP32-S3 BLE 控制器（PWM 阶段）

使用 `esp` Rust 工具链（Xtensa 目标，`build-std`）。Windows 下 `esp-idf-sys` 的输出路径过长时，把 `CARGO_TARGET_DIR` 指到短路径；同时把 Rust 工具链自带的 Xtensa GCC 加入 `PATH`：

```powershell
cd s3-controller
$env:PATH="$env:USERPROFILE\.rustup\toolchains\esp\xtensa-esp-elf\bin;$env:PATH"
$env:CARGO_TARGET_DIR="C:\tgs3"
cargo build
espflash flash --chip esp32s3 --port COM5 --partition-table partitions.csv `
    "C:\tgs3\xtensa-esp32s3-espidf\debug\tinygate-s3-controller"
```

### 3. esp-hal 验证固件（根目录）

需要 Rust stable 工具链和 `riscv32imac-unknown-none-elf` 目标：

```powershell
rustup target add riscv32imac-unknown-none-elf
cargo run --release --bin light_sensor
```

---

## 项目结构

```text
TinyGate-DemoClient/
├── Cargo.toml                  # 根目录 esp-hal 验证固件
├── src/bin/
│   ├── light_sensor.rs         # 亮度百分比读数
│   └── adc_probe.rs            # ADC 通道扫描
├── tools/capture_serial.ps1
├── zigbee-node/                # ESP-IDF Zigbee 节点
│   ├── Cargo.toml / build.rs
│   ├── .cargo/config.toml      # target riscv32imac-esp-espidf + espflash runner
│   ├── sdkconfig.defaults      # C6 + 原生 802.15.4 + Router
│   ├── partitions.csv          # factory + 独立 zb_nvs
│   ├── src/main.rs             # ADC 采样、定标、ZCL 编码
│   └── components/
│       ├── esp-zigbee-lib/     # vendor 的 SDK 2.1.0
│       └── tg_node/            # Zigbee 节点 C 组件
└── s3-controller/              # ESP-IDF ESP32-S3 BLE 控制器
    ├── Cargo.toml / build.rs
    ├── .cargo/config.toml      # target xtensa-esp32s3-espidf + espflash runner
    ├── sdkconfig.defaults      # S3 + 16MB flash + USB Serial/JTAG console
    ├── partitions.csv
    └── src/
        ├── main.rs             # BLE 亮度写入 → LedPwm 主循环
        ├── ble.rs              # NimBLE GATT 服务（读/写/Indicate 亮度）
        └── pwm.rs              # LedPwm 封装（0..=100% → LEDC duty）
```

---

A course design for IoT communication technology course.

---

## 2026-12-27 更新说明

- **DHT11 湿度单点校准**：在 `zigbee-node/src/main.rs` 中加入 `+8.00 %RH` 单点偏置并限幅至 `[0, 100] %RH`（经与小米温湿度计实测比对校准）。
- **节点职责说明**：本 C6 节点仅作为纯 Zigbee 传感器（照度 + 温度 + 湿度），不再挂载虚拟 `On/Off (0x0006)` 开关；项目实物蜂鸣器实际连接在 ESP32-S3 BLE 节点的 `GPIO21`。
