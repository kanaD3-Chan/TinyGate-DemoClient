//! Buzzer driver on ESP32-S3 GPIO21.
//!
//! Defaults to active-low push-pull DC output (preloaded HIGH before enabling
//! output so there is no boot chirp). Build-time overrides:
//! - `TG_BUZZER_ACTIVE_LOW=0`: drive HIGH to sound, LOW to silence.
//! - `TG_BUZZER_PWM_HZ=2700`: use LEDC PWM (timer1/channel1, 50% duty) for a
//!   passive piezoelectric buzzer instead of DC HIGH/LOW.
use anyhow::Result;
use esp_idf_svc::hal::gpio::OutputPin;
use esp_idf_svc::hal::ledc::{config::TimerConfig, LedcChannel, LedcDriver, LedcTimer, LedcTimerDriver, Resolution};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::{gpio_config, gpio_config_t, gpio_int_type_t_GPIO_INTR_DISABLE, gpio_mode_t_GPIO_MODE_OUTPUT, gpio_num_t, gpio_pulldown_t_GPIO_PULLDOWN_DISABLE, gpio_pullup_t_GPIO_PULLUP_DISABLE, gpio_set_level};
use log::info;

const fn parse_u32(s: &str, fallback: u32) -> u32 {
    let bytes = s.as_bytes();
    if bytes.is_empty() {
        return fallback;
    }
    let mut val = 0u32;
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b < b'0' || b > b'9' {
            return fallback;
        }
        val = val * 10 + (b - b'0') as u32;
        i += 1;
    }
    val
}

pub const BUZZER_GPIO: u32 = 21;
pub const BUZZER_ACTIVE_LOW: bool = match option_env!("TG_BUZZER_ACTIVE_LOW") {
    Some(v) => parse_u32(v, 1) != 0,
    None => true,
};
pub const BUZZER_PWM_HZ: u32 = match option_env!("TG_BUZZER_PWM_HZ") {
    Some(v) => parse_u32(v, 0),
    None => 0,
};

enum Mode<'d> {
    Dc { pin: gpio_num_t },
    Pwm {
        _timer: LedcTimerDriver<'d, esp_idf_svc::hal::ledc::LowSpeed>,
        driver: LedcDriver<'d>,
        half_duty: u32,
    },
}

pub struct Buzzer<'d> {
    mode: Mode<'d>,
    on: bool,
}

fn dc_level(on: bool) -> u32 {
    if BUZZER_ACTIVE_LOW {
        if on { 0 } else { 1 }
    } else if on {
        1
    } else {
        0
    }
}

impl<'d> Buzzer<'d> {
    pub fn new<C, T, P>(channel: C, timer: T, pin: P) -> Result<Self>
    where
        C: LedcChannel<SpeedMode = esp_idf_svc::hal::ledc::LowSpeed> + 'd,
        T: LedcTimer<SpeedMode = esp_idf_svc::hal::ledc::LowSpeed> + 'd,
        P: OutputPin + 'd,
    {
        if BUZZER_PWM_HZ > 0 {
            let ledc_timer = LedcTimerDriver::new(
                timer,
                &TimerConfig::default()
                    .frequency(Hertz(BUZZER_PWM_HZ))
                    .resolution(Resolution::Bits10),
            )?;
            let mut driver = LedcDriver::new(channel, &ledc_timer, pin)?;
            let half_duty = driver.get_max_duty() / 2;
            driver.set_duty(0)?;
            info!(
                "buzzer ready: GPIO{BUZZER_GPIO} passive PWM {BUZZER_PWM_HZ} Hz (initial OFF)"
            );
            Ok(Self {
                mode: Mode::Pwm {
                    _timer: ledc_timer,
                    driver,
                    half_duty,
                },
                on: false,
            })
        } else {
            let gpio_pin = BUZZER_GPIO as gpio_num_t;
            // SAFETY: GPIO21 is exclusively owned by this driver via `pin`.
            unsafe {
                let _ = gpio_set_level(gpio_pin, dc_level(false));
            }
            let config = gpio_config_t {
                pin_bit_mask: 1u64 << BUZZER_GPIO,
                mode: gpio_mode_t_GPIO_MODE_OUTPUT,
                pull_up_en: gpio_pullup_t_GPIO_PULLUP_DISABLE,
                pull_down_en: gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
                intr_type: gpio_int_type_t_GPIO_INTR_DISABLE,
            };
            let err = unsafe { gpio_config(&config) };
            if err != 0 {
                anyhow::bail!("gpio_config(GPIO{BUZZER_GPIO}) failed: {err}");
            }
            info!(
                "buzzer ready: GPIO{BUZZER_GPIO} active DC ({}) (initial OFF)",
                if BUZZER_ACTIVE_LOW {
                    "active-low"
                } else {
                    "active-high"
                }
            );
            Ok(Self {
                mode: Mode::Dc { pin: gpio_pin },
                on: false,
            })
        }
    }

    pub fn set(&mut self, on: bool) -> Result<()> {
        match &mut self.mode {
            Mode::Dc { pin } => {
                // SAFETY: GPIO21 configured as output and owned by `self`.
                let err = unsafe { gpio_set_level(*pin, dc_level(on)) };
                if err != 0 {
                    anyhow::bail!("gpio_set_level(GPIO{BUZZER_GPIO}) failed: {err}");
                }
            }
            Mode::Pwm {
                driver, half_duty, ..
            } => {
                driver.set_duty(if on { *half_duty } else { 0 })?;
            }
        }
        self.on = on;
        Ok(())
    }

    pub fn is_on(&self) -> bool {
        self.on
    }
}
