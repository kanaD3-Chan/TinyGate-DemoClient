//! DHT11 single-wire driver on GPIO19 of the Zigbee node.
//!
//! Sequence: host pulls DATA low for 20 ms, releases (input + pull-up), the
//! sensor answers with ~80 µs low / ~80 µs high, then 40 bits (50 µs low +
//! 26–28 µs high for 0, 70 µs high for 1). The bit pulses are captured into a
//! short edge trace inside a critical section and decoded afterwards.

use core::ffi::c_int;

use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::task::CriticalSection;
use esp_idf_svc::sys::*;

const PIN: gpio_num_t = gpio_num_t_GPIO_NUM_19;
const TRACE_LEN: usize = 96;
static BUS: CriticalSection = CriticalSection::new();

fn now_us() -> i64 {
    unsafe { esp_timer_get_time() }
}

fn pin_level() -> c_int {
    unsafe { gpio_get_level(PIN) }
}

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

    fn decode(&self) -> Option<[u8; 5]> {
        // First high pulse is the ~80 µs response, the next 40 are data bits.
        let mut highs = [0i64; 41];
        let mut count = 0;
        for index in 0..self.len {
            if self.levels[index] == 1 && index + 1 < self.len && count < highs.len() {
                highs[count] = self.times[index + 1] - self.times[index];
                count += 1;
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

fn read_once() -> Option<(i16, u16)> {
    if pin_level() == 0 {
        return None;
    }

    unsafe {
        gpio_set_direction(PIN, gpio_mode_t_GPIO_MODE_INPUT_OUTPUT);
        gpio_set_level(PIN, 0);
    }
    FreeRtos::delay_ms(20);
    unsafe {
        gpio_set_direction(PIN, gpio_mode_t_GPIO_MODE_INPUT);
    }

    let release = now_us();
    while pin_level() == 0 {
        if now_us() - release > 5_000 {
            return None;
        }
    }

    let trace = {
        let _guard = BUS.enter();
        Trace::capture(6_000)
    };
    let data = trace.decode()?;
    let checksum = data[0..4].iter().fold(0u8, |acc, b| acc.wrapping_add(*b));
    if checksum != data[4] {
        return None;
    }

    let humidity = u16::from(data[0]) * 100 + u16::from(data[1]);
    let temperature = i16::from(data[2]) * 100 + i16::from(data[3]);
    Some((temperature, humidity))
}

pub fn init() {
    let config = gpio_config_t {
        pin_bit_mask: 1u64 << 19,
        mode: gpio_mode_t_GPIO_MODE_INPUT,
        pull_up_en: gpio_pullup_t_GPIO_PULLUP_ENABLE,
        pull_down_en: gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
        intr_type: gpio_int_type_t_GPIO_INTR_DISABLE,
    };
    if unsafe { gpio_config(&config) } != 0 {
        log::error!("DHT11: gpio_config(GPIO19) failed");
    }
}

/// Read (temperature_centi, humidity_centi); retries once after 1.2 s.
pub fn read() -> Option<(i16, u16)> {
    for attempt in 0..2 {
        if let Some(sample) = read_once() {
            return Some(sample);
        }
        if attempt == 0 {
            FreeRtos::delay_ms(1_200);
        }
    }
    None
}
