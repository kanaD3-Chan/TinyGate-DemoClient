//! TinyGate S3 BLE controller node (LED PWM + GPIO21 Buzzer).
//!
//! Wiring:
//! - LED:    GPIO4  -> 220Ω~1kΩ -> LED anode, LED cathode -> GND (5 kHz LEDC PWM)
//! - Buzzer: GPIO21 -> active buzzer IN, GND -> GND (default active-low DC;
//!           override via `TG_BUZZER_ACTIVE_LOW=0` or `TG_BUZZER_PWM_HZ=2700`)
//!
//! BLE GATT controller service (`6f1a1001-...`):
//! - `6f1a1002-...` (EP1): LED brightness `0..=100` (%)
//! - `6f1a1003-...` (EP2): Buzzer power `0` (OFF) / `1` (ON)
mod ble;
mod buzzer;
mod pwm;

use anyhow::Result;
use buzzer::Buzzer;
use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::ledc::{config::TimerConfig, LedcTimerDriver, Resolution};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::sys::link_patches;
use log::info;
use pwm::LedPwm;

const LED_GPIO: &str = "GPIO4";
const PWM_FREQUENCY_HZ: u32 = 5_000;
const RESOLUTION: Resolution = Resolution::Bits12;
const INITIAL_BRIGHTNESS: u8 = 0;
const INITIAL_BUZZER: bool = false;

fn main() -> Result<()> {
    link_patches();
    EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let _nvs = esp_idf_svc::nvs::EspDefaultNvsPartition::take()?;
    let timer = LedcTimerDriver::new(
        peripherals.ledc.timer0,
        &TimerConfig::default()
            .frequency(Hertz(PWM_FREQUENCY_HZ))
            .resolution(RESOLUTION),
    )?;
    let mut led = LedPwm::new(peripherals.ledc.channel0, &timer, peripherals.pins.gpio4)?;
    led.set_brightness(INITIAL_BRIGHTNESS)?;
    info!(
        "led-pwm ready: {} LEDC timer0/channel0 {} Hz 12-bit max_duty={} (initial {}%)",
        LED_GPIO,
        PWM_FREQUENCY_HZ,
        led.max_duty(),
        INITIAL_BRIGHTNESS
    );

    let mut buzzer = Buzzer::new(
        peripherals.ledc.channel1,
        peripherals.ledc.timer1,
        peripherals.pins.gpio21,
    )?;

    let controller = ble::BleController::init(peripherals.modem, INITIAL_BRIGHTNESS, INITIAL_BUZZER)?;
    info!(
        "BLE controller ready (brightness {}%, buzzer {})",
        controller.brightness(),
        if controller.buzzer() { "ON" } else { "OFF" }
    );

    loop {
        let update = controller.poll()?;
        if let Some(percent) = update.brightness {
            let duty = led.set_brightness(percent)?;
            info!(
                "brightness {}% -> duty {}/{} ({}%)",
                percent,
                duty,
                led.max_duty(),
                pwm::duty_percent(duty, led.max_duty())
            );
        }
        if let Some(on) = update.buzzer {
            buzzer.set(on)?;
            info!("buzzer GPIO21 -> {}", if buzzer.is_on() { "ON" } else { "OFF" });
        }
        FreeRtos::delay_ms(20);
    }
}
