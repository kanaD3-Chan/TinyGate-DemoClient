//! DHT11 probe on GPIO19 of the Zigbee node, with a raw edge trace so wiring
//! problems are distinguishable from protocol problems.
//!
//! Wiring: DATA -> GPIO19, VCC -> 3V3, GND -> GND, plus a 4.7–10 kΩ pull-up
//! from DATA to 3V3. GPIO19 is a safe, non-strapping pin and must idle high.

use core::ffi::c_int;

use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::task::CriticalSection;
use esp_idf_svc::sys::*;
use log::{info, warn};

const PIN: gpio_num_t = gpio_num_t_GPIO_NUM_19;
const TRACE_LEN: usize = 96;
static BUS: CriticalSection = CriticalSection::new();

fn now_us() -> i64 {
    unsafe { esp_timer_get_time() }
}

fn pin_level() -> c_int {
    unsafe { gpio_get_level(PIN) }
}

/// Capture `window_us` of level transitions.
struct Trace {
    times: [i64; TRACE_LEN],
    levels: [u8; TRACE_LEN],
    len: usize,
}

impl Trace {
    fn capture(window_us: i64) -> Self {
        let mut trace = Trace {
            times: [0; TRACE_LEN],
            levels: [0; TRACE_LEN],
            len: 0,
        };
        let start = now_us();
        let mut last = pin_level() as u8;
        while now_us() - start < window_us && trace.len < TRACE_LEN {
            let current = pin_level() as u8;
            if current != last {
                trace.times[trace.len] = now_us() - start;
                trace.levels[trace.len] = current;
                trace.len += 1;
                last = current;
            }
        }
        trace
    }

    fn widths(&self, count: usize) -> String {
        let mut out = String::new();
        for index in 0..self.len.min(count) {
            let width = if index == 0 {
                self.times[0]
            } else {
                self.times[index] - self.times[index - 1]
            };
            out.push_str(&format!("{}:{:>3}us ", self.levels[index], width));
        }
        out
    }

    /// Decode the DHT11 frame: response low/high followed by 40 data bits.
    fn decode(&self) -> Option<[u8; 5]> {
        let mut highs = [0i64; 41];
        let mut count = 0;
        for index in 0..self.len {
            if self.levels[index] == 1 && index + 1 < self.len {
                if count < highs.len() {
                    highs[count] = self.times[index + 1] - self.times[index];
                    count += 1;
                }
            }
        }
        if count < 41 {
            return None;
        }
        let mut data = [0u8; 5];
        for bit in 0..40 {
            if highs[bit + 1] > 40 {
                data[bit / 8] |= 1 << (7 - (bit % 8));
            }
        }
        Some(data)
    }
}

fn read_dht11() -> (Option<[u8; 5]>, Trace, &'static str) {
    if pin_level() == 0 {
        return (None, Trace::capture(1_000), "line idles low");
    }

    unsafe {
        gpio_set_direction(PIN, gpio_mode_t_GPIO_MODE_INPUT_OUTPUT);
        gpio_set_level(PIN, 0);
    }
    FreeRtos::delay_ms(20);
    unsafe {
        gpio_set_direction(PIN, gpio_mode_t_GPIO_MODE_INPUT);
    }

    // A module pull-up or line capacitance can slow the release edge.
    let release = now_us();
    while pin_level() == 0 {
        if now_us() - release > 5_000 {
            return (None, Trace::capture(1_000), "bus never released");
        }
    }

    let _guard = BUS.enter();
    let trace = Trace::capture(6_000);
    let data = trace.decode();
    let reason = if data.is_some() {
        "ok"
    } else {
        "frame incomplete"
    };
    (data, trace, reason)
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let config = gpio_config_t {
        pin_bit_mask: 1u64 << 19,
        mode: gpio_mode_t_GPIO_MODE_INPUT,
        pull_up_en: gpio_pullup_t_GPIO_PULLUP_ENABLE,
        pull_down_en: gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
        intr_type: gpio_int_type_t_GPIO_INTR_DISABLE,
    };
    if unsafe { gpio_config(&config) } != 0 {
        panic!("gpio_config(GPIO19) failed");
    }
    info!(
        "DHT11 probe on GPIO19: idle level = {} (expect 1)",
        pin_level()
    );

    loop {
        let mut last_failure = None;
        let mut got = false;
        for _attempt in 0..3 {
            let (data, trace, reason) = read_dht11();
            match data {
                Some(data) => {
                    let checksum: u8 = data[0..4].iter().fold(0u8, |acc, b| acc.wrapping_add(*b));
                    info!(
                        "DHT11 rh={}.{}% temp={}.{}C raw={:02X?} checksum={} trace=[{}]",
                        data[0],
                        data[1],
                        data[2],
                        data[3],
                        data,
                        if checksum == data[4] { "ok" } else { "BAD" },
                        trace.widths(8)
                    );
                    got = true;
                    break;
                }
                None => {
                    last_failure = Some((trace, reason));
                    FreeRtos::delay_ms(1_200);
                }
            }
        }
        if !got {
            if let Some((trace, reason)) = last_failure {
                warn!(
                    "DHT11: {reason}; idle={} edges={} [{}]",
                    pin_level(),
                    trace.len,
                    trace.widths(12)
                );
            }
        }
        FreeRtos::delay_ms(2_500);
    }
}
