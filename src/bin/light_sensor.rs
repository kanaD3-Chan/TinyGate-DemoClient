//! 光敏电阻模块 AO 读数 → 亮度百分比（ESP32-C6 + esp-hal 1.2）
//!
//! 接线：模块 VCC -> 3V3，GND -> GND，AO -> GPIO2（ADC1_CH2）
//!
//! 定标方式：两点线性映射。
//!   DARK_MV   = 用手完全遮住光敏电阻头时的 AO 电压  -> 0%
//!   BRIGHT_MV = 台灯亮度拉满、灯头贴近传感器时的电压 -> 100%
//! 换了模块、改了可调电阻或换了安装位置，重新测这两个值填进来即可。
//!
//! 采样处理：
//!   1. 丢掉切换通道后的第一次转换（采样电容残压）。
//!   2. 连续采 150 ms 再平均，抹掉 50/100 Hz 灯光纹波。
//!   3. 连续 3 个窗口取中值，滤掉手晃造成的瞬时阴影。

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation};
use esp_hal::clock::CpuClock;
use esp_hal::peripherals::ADC1;
use esp_hal::time::{Duration, Instant};
use log::info;

esp_bootloader_esp_idf::esp_app_desc!();

// ---------------------------------------------------------------------------
// 两点定标
// ---------------------------------------------------------------------------

/// 手完全遮住时实测 2470 mV。
const DARK_MV: u16 = 2470;
/// 台灯拉满贴近时实测 62 mV。
const BRIGHT_MV: u16 = 62;

// ---------------------------------------------------------------------------
// 采样参数
// ---------------------------------------------------------------------------

const WINDOW_MS: u64 = 150;
const MEDIAN_LEN: usize = 3;
const BAR_LEN: usize = 20;

/// 11 dB 衰减下的削顶判据（mV）。
const CLIP_HIGH_MV: u16 = 3050;
const CLIP_LOW_MV: u16 = 15;

macro_rules! read_mv {
    ($adc:expr, $pin:expr) => {{
        loop {
            if let Ok(value) = $adc.read_oneshot(&mut $pin) {
                break value;
            }
        }
    }};
}

/// AO 电压 → 亮度百分比（0..=100）。
fn mv_to_percent(mv: u16) -> i32 {
    let span = DARK_MV as i32 - BRIGHT_MV as i32;
    if span <= 0 {
        return 0;
    }
    let pct = (DARK_MV as i32 - mv as i32) * 100 / span;
    pct.clamp(0, 100)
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

#[esp_hal::main]
fn main() -> ! {
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let mut adc_config = AdcConfig::new();
    let mut ao = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO2,
        Attenuation::_11dB,
    );
    let mut adc = Adc::new(peripherals.ADC1, adc_config);

    info!(
        "light-sensor: AO=GPIO2(ADC1_CH2), two-point map DARK={}mV (0%) BRIGHT={}mV (100%)",
        DARK_MV, BRIGHT_MV
    );
    info!("sampling: {}ms window, median of {}", WINDOW_MS, MEDIAN_LEN);

    let mut history = [0u16; MEDIAN_LEN];
    let mut bar = [b'-'; BAR_LEN];
    let mut round: u32 = 0;

    loop {
        // 丢掉切换后的第一次转换
        let _ = adc.read_oneshot(&mut ao);

        let start = Instant::now();
        let mut sum: u64 = 0;
        let mut min: u16 = u16::MAX;
        let mut max: u16 = 0;
        let mut n: u32 = 0;

        while start.elapsed() < Duration::from_millis(WINDOW_MS) {
            let mv = read_mv!(adc, ao);
            sum += mv as u64;
            min = min.min(mv);
            max = max.max(mv);
            n += 1;
        }

        let avg = if n == 0 { 0 } else { (sum / n as u64) as u16 };
        history.rotate_left(MEDIAN_LEN - 1);
        history[MEDIAN_LEN - 1] = avg;
        let stable = if round + 1 >= MEDIAN_LEN as u32 {
            median3(&history)
        } else {
            avg
        };

        let pct = mv_to_percent(stable);
        let filled = (pct as usize * BAR_LEN + 50) / 100;
        for (i, slot) in bar.iter_mut().enumerate() {
            *slot = if i < filled { b'#' } else { b'-' };
        }
        let bar_str = core::str::from_utf8(&bar).unwrap_or("");

        let flag = if max >= CLIP_HIGH_MV {
            "  [HIGH-SAT]"
        } else if min <= CLIP_LOW_MV {
            "  [LOW-SAT]"
        } else {
            ""
        };

        info!(
            "#{:03}  {:3}%  AO={:4} mV  [{}]  jitter {} mV{}",
            round,
            pct,
            stable,
            bar_str,
            max.saturating_sub(min),
            flag
        );

        round = round.wrapping_add(1);
    }
}
