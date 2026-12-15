//! TinyGate S3 BLE controller node.
//!
//! Wiring: GPIO4 -> 220Ω~1kΩ -> LED anode, LED cathode -> GND.
//! BLE GATT controller service accepts a brightness byte (0..=100) and drives
//! the LED through LEDC PWM; reads and indications report the current value.
mod ble;
mod pwm;

use anyhow::Result;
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

    let controller = ble::BleController::init(peripherals.modem, INITIAL_BRIGHTNESS)?;
    info!(
        "BLE controller ready (brightness {}%), waiting for writes 0..=100%",
        controller.brightness()
    );

    loop {
        if let Some(percent) = controller.poll()? {
            let duty = led.set_brightness(percent)?;
            info!(
                "brightness {}% -> duty {}/{} ({}%)",
                percent,
                duty,
                led.max_duty(),
                pwm::duty_percent(duty, led.max_duty())
            );
        }
        FreeRtos::delay_ms(20);
    }
}
