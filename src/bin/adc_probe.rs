//! 临时诊断固件：扫描 ESP32-C6 上所有具备 ADC 功能的引脚（ADC1_CH0..CH6 = GPIO0..GPIO6），
//! 周期打印校准后的电压值（mV），用于判断光敏电阻模块 AO 实际接在哪根引脚上。
//!
//! 注意：ESP32-C6 的 ADC1 只连接到 GPIO0~GPIO6，GPIO15 没有模拟输入功能。

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation};
use esp_hal::clock::CpuClock;
use esp_hal::delay::Delay;
use esp_hal::peripherals::ADC1;
use log::info;

esp_bootloader_esp_idf::esp_app_desc!();

/// 阻塞方式读一次单端电压（带曲线校准，返回 mV）。
/// 第一次调用通常返回 WouldBlock（转换刚开始），因此循环重试。
macro_rules! read_mv {
    ($adc:expr, $pin:expr) => {{
        loop {
            if let Ok(value) = $adc.read_oneshot(&mut $pin) {
                break value;
            }
        }
    }};
}

#[esp_hal::main]
fn main() -> ! {
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    let delay = Delay::new();

    let mut adc_config = AdcConfig::new();
    let mut p0 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO0,
        Attenuation::_11dB,
    );
    let mut p1 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO1,
        Attenuation::_11dB,
    );
    let mut p2 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO2,
        Attenuation::_11dB,
    );
    let mut p3 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO3,
        Attenuation::_11dB,
    );
    let mut p4 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO4,
        Attenuation::_11dB,
    );
    let mut p5 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO5,
        Attenuation::_11dB,
    );
    let mut p6 = adc_config.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO6,
        Attenuation::_11dB,
    );

    let mut adc = Adc::new(peripherals.ADC1, adc_config);

    info!("adc-probe: ESP32-C6 ADC1 scan, GPIO0..GPIO6 (11dB atten, mV)");

    let mut round: u32 = 0;
    loop {
        let v0 = read_mv!(adc, p0);
        let v1 = read_mv!(adc, p1);
        let v2 = read_mv!(adc, p2);
        let v3 = read_mv!(adc, p3);
        let v4 = read_mv!(adc, p4);
        let v5 = read_mv!(adc, p5);
        let v6 = read_mv!(adc, p6);

        info!(
            "{} | G0={:4} G1={:4} G2={:4} G3={:4} G4={:4} G5={:4} G6={:4} mV",
            round, v0, v1, v2, v3, v4, v5, v6
        );

        round = round.wrapping_add(1);
        delay.delay_millis(300);
    }
}
