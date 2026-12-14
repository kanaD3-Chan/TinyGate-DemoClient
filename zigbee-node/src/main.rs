//! TinyGate 边缘节点（ESP32-C6）：光敏电阻 + DHT11 → 标准 ZCL 传感器。
//!
//! 传感器表由本文件声明，C 组件 `tg_node` 负责协议栈生命周期和簇描述符
//! 分发；以后加传感器（已覆盖的标准簇）只改这里。
//!
//! 接线：
//!   光敏电阻 AO -> GPIO2（ADC1_CH2）
//!   DHT11 DATA  -> GPIO19，VCC -> 3V3，GND -> GND（建议 DATA–3V3 并 4.7–10 kΩ 上拉）

mod dht11;

use std::ffi::c_void;
use std::time::{Duration, Instant};

use anyhow::Result;
use esp_idf_svc::hal::adc::attenuation::DB_12;
use esp_idf_svc::hal::adc::oneshot::{AdcChannelDriver, AdcDriver, config::AdcChannelConfig};
use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::sys::link_patches;
use log::{info, warn};

const EP: u8 = 1;
const ROLE_SERVER: u8 = 1;
const CLUSTER_ILLUMINANCE: u16 = 0x0400;
const CLUSTER_TEMPERATURE: u16 = 0x0402;
const CLUSTER_HUMIDITY: u16 = 0x0405;
const ATTR_MEASURED_VALUE: u16 = 0x0000;

/// 手完全遮住光敏电阻头时的 AO 电压（0%）。
const DARK_MV: u16 = 2470;
/// 台灯拉满、灯头贴近时的 AO 电压（100%）。
const BRIGHT_MV: u16 = 62;
const WINDOW_MS: u64 = 150;
const MEDIAN_LEN: usize = 3;
const DHT_INTERVAL: Duration = Duration::from_secs(2);

/// 与 `ezb_zcl_*_measurement_cluster_server_config_t` 对齐的配置结构。
#[repr(C)]
struct IlluminanceConfig {
    measured_value: u16,
    min_measured_value: u16,
    max_measured_value: u16,
}

#[repr(C)]
struct TemperatureConfig {
    measured_value: i16,
    min_measured_value: i16,
    max_measured_value: i16,
}

#[repr(C)]
struct HumidityConfig {
    measured_value: u16,
    min_measured_value: u16,
    max_measured_value: u16,
}

/// 与 `tg_node_cluster_t` 对齐的一条传感器簇描述。
#[repr(C)]
struct ClusterSpec {
    cluster_id: u16,
    role: u8,
    reserved: u8,
    config: *const c_void,
}

// Zigbee 节点组件（components/tg_node）的 C ABI。
unsafe extern "C" {
    fn tg_node_start(clusters: *const ClusterSpec, count: usize) -> i32;
    fn tg_node_service();
    fn tg_node_set_attribute(
        endpoint: u8,
        cluster_id: u16,
        role: u8,
        attribute_id: u16,
        value: *const c_void,
    ) -> i32;
    fn tg_node_joined() -> bool;
}

fn mv_to_percent(mv: u16) -> i32 {
    let span = i32::from(DARK_MV) - i32::from(BRIGHT_MV);
    if span <= 0 {
        return 0;
    }
    ((i32::from(DARK_MV) - i32::from(mv)) * 100 / span).clamp(0, 100)
}

/// 标准 ZCL Illuminance Measurement 编码：`lux = 10^((measured - 1) / 10000)`。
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

fn set_attribute(cluster: u16, value: *const c_void) -> i32 {
    unsafe { tg_node_set_attribute(EP, cluster, ROLE_SERVER, ATTR_MEASURED_VALUE, value) }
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
    dht11::init();

    let illuminance = IlluminanceConfig {
        measured_value: 1,
        min_measured_value: 1,
        max_measured_value: 40001, // 10^4 lx
    };
    let temperature = TemperatureConfig {
        measured_value: 0,
        min_measured_value: 0, // 0.00 °C
        max_measured_value: 5000,
    };
    let humidity = HumidityConfig {
        measured_value: 0,
        min_measured_value: 0, // 0.00 %RH
        max_measured_value: 10000,
    };
    let clusters = [
        ClusterSpec {
            cluster_id: CLUSTER_ILLUMINANCE,
            role: ROLE_SERVER,
            reserved: 0,
            config: &illuminance as *const _ as *const c_void,
        },
        ClusterSpec {
            cluster_id: CLUSTER_TEMPERATURE,
            role: ROLE_SERVER,
            reserved: 0,
            config: &temperature as *const _ as *const c_void,
        },
        ClusterSpec {
            cluster_id: CLUSTER_HUMIDITY,
            role: ROLE_SERVER,
            reserved: 0,
            config: &humidity as *const _ as *const c_void,
        },
    ];

    let err = unsafe { tg_node_start(clusters.as_ptr(), clusters.len()) };
    if err != 0 {
        anyhow::bail!("tg_node_start failed: {err}");
    }

    let mut history = [0u16; MEDIAN_LEN];
    let mut round: u32 = 0;
    let mut next_dht = Instant::now();

    loop {
        // 光敏电阻：150 ms 窗口平均 + 3 窗中值。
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
        let attr_err = set_attribute(
            CLUSTER_ILLUMINANCE,
            &measured as *const u16 as *const c_void,
        );
        if attr_err != 0 {
            warn!("set illuminance failed: {attr_err}");
        }

        // DHT11：每 2 秒采一次（DHT11 最小采样周期 1 s）。
        let now = Instant::now();
        let mut climate = None;
        if now >= next_dht {
            if let Some((temp_centi, humi_centi)) = dht11::read() {
                let temp_err = set_attribute(
                    CLUSTER_TEMPERATURE,
                    &temp_centi as *const i16 as *const c_void,
                );
                let humi_err =
                    set_attribute(CLUSTER_HUMIDITY, &humi_centi as *const u16 as *const c_void);
                if temp_err != 0 || humi_err != 0 {
                    warn!("set climate attributes failed: t={temp_err} h={humi_err}");
                }
                climate = Some((temp_centi, humi_centi));
            } else {
                warn!("DHT11 read failed");
            }
            next_dht = Instant::now() + DHT_INTERVAL;
        }

        let joined = unsafe {
            tg_node_service();
            tg_node_joined()
        };

        info!(
            "AO={:4} mV  pct={:3} %  measured={:5}  zb={}  jitter {} mV / {}",
            stable,
            pct,
            measured,
            if joined { "joined" } else { "steering" },
            max.saturating_sub(min),
            n
        );
        if let Some((temp_centi, humi_centi)) = climate {
            info!(
                "DHT11  temp={}.{:02} C  humidity={}.{:02} %RH",
                temp_centi / 100,
                (temp_centi % 100).abs(),
                humi_centi / 100,
                humi_centi % 100
            );
        }

        FreeRtos::delay_ms(350);
    }
}
