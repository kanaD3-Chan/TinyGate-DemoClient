//! TinyGate 边缘节点（ESP32-C6）：光敏电阻 → 亮度百分比 → 标准 ZCL 照度簇。
//!
//! 本文件先落地 ESP-IDF 化的传感器链路（ADC 采样 + 两点定标 + 标准编码），
//! Zigbee 协议栈在 `components/tg_node` 里，下一步接入。
//!
//! 接线：模块 VCC -> 3V3，GND -> GND，AO -> GPIO2（ADC1_CH2）。

use std::time::{Duration, Instant};

use anyhow::Result;
use esp_idf_svc::hal::adc::attenuation::DB_12;
use esp_idf_svc::hal::adc::oneshot::{config::AdcChannelConfig, AdcChannelDriver, AdcDriver};
use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::sys::link_patches;
use log::{info, warn};

// Zigbee 节点组件（`components/tg_node`）的 C ABI。
unsafe extern "C" {
    fn tg_node_start() -> i32;
    fn tg_node_service();
    fn tg_node_report(measured: u16) -> i32;
    fn tg_node_joined() -> bool;
}

/// 手完全遮住光敏电阻头时的 AO 电压（0%）。
const DARK_MV: u16 = 2470;
/// 台灯拉满、灯头贴近时的 AO 电压（100%）。
const BRIGHT_MV: u16 = 62;
/// 每个采样窗口的时长；远大于 20 ms 才能覆盖 50/100 Hz 灯光纹波。
const WINDOW_MS: u64 = 150;
/// 中值滤波窗口个数。
const MEDIAN_LEN: usize = 3;

fn mv_to_percent(mv: u16) -> i32 {
    let span = i32::from(DARK_MV) - i32::from(BRIGHT_MV);
    if span <= 0 {
        return 0;
    }
    ((i32::from(DARK_MV) - i32::from(mv)) * 100 / span).clamp(0, 100)
}

/// 标准 ZCL Illuminance Measurement 编码：`lux = 10^((measured - 1) / 10000)`。
/// 节点把 0..=100 % 线性铺到 1..=10000 lx 的对数轴：`measured = 400 * pct + 1`。
fn percent_to_measured(pct: i32) -> u16 {
    (400 * pct + 1) as u16
}

fn median3(values: &[u16; MEDIAN_LEN]) -> u16 {
    let mut s = *values;
    if s[0] > s[1] {
        s.swap(0, 1);
    }
    if s[1] > s[2] {
        s.swap(1, 2);
    }
    if s[0] > s[1] {
        s.swap(0, 1);
    }
    s[1]
}

fn main() -> Result<()> {
    link_patches();
    EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let adc = AdcDriver::new(peripherals.adc1)?;
    let config = AdcChannelConfig {
        attenuation: DB_12,
        ..Default::default()
    };
    let mut channel = AdcChannelDriver::new(&adc, peripherals.pins.gpio2, &config)?;

    info!(
        "tinygate-node: AO=GPIO2(ADC1_CH2) DARK={}mV BRIGHT={}mV",
        DARK_MV, BRIGHT_MV
    );

    // 相机决策的 Zigbee 栈启动：失败直接返回，避免只跑 ADC 却以为在联网。
    let err = unsafe { tg_node_start() };
    if err != 0 {
        anyhow::bail!("tg_node_start failed: {err}");
    }

    let mut history = [0u16; MEDIAN_LEN];
    let mut round: u32 = 0;
    loop {
        // 一个窗口内连续采样取平均；首样本丢弃（采样电容残压）。
        let _ = adc.read(&mut channel);
        let start = Instant::now();
        let mut sum: u32 = 0;
        let mut min = u16::MAX;
        let mut max = 0u16;
        let mut n = 0u32;
        while start.elapsed() < Duration::from_millis(WINDOW_MS) {
            let mv = adc.read(&mut channel)?;
            sum += u32::from(mv);
            min = min.min(mv);
            max = max.max(mv);
            n += 1;
        }
        let avg = if n == 0 { 0 } else { (sum / n) as u16 };

        if round == 0 {
            history = [avg; MEDIAN_LEN];
        } else {
            history.rotate_left(MEDIAN_LEN - 1);
            history[MEDIAN_LEN - 1] = avg;
        }
        let stable = median3(&history);
        round = round.wrapping_add(1);

        let pct = mv_to_percent(stable);
        let measured = percent_to_measured(pct);

        // 未入网时只维持 steering；入网后每次采样都定向上报。
        let joined = unsafe {
            tg_node_service();
            tg_node_joined()
        };
        if joined {
            let err = unsafe { tg_node_report(measured) };
            if err != 0 {
                warn!("zigbee report failed: {err}");
            }
        }

        info!(
            "AO={:4} mV  pct={:3} %  measured={:5} (lux={:6.1})  zb={}  jitter {} mV / {}",
            stable,
            pct,
            measured,
            10f32.powf((f32::from(measured) - 1.0) / 10_000.0),
            if joined { "joined" } else { "steering" },
            max.saturating_sub(min),
            n
        );

        FreeRtos::delay_ms(350);
    }
}
