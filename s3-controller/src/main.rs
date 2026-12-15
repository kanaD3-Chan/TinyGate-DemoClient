//! TinyGate S3 BLE controller node — PWM stage.
//!
//! Wiring: GPIO4 -> 220Ω~1kΩ -> LED anode, LED cathode -> GND.
//! Current stage only proves the LEDC PWM dimmer on GPIO4; the BLE GATT
//! controller will later drive the same `LedPwm` handle.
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

fn main() -> Result<()> {
    link_patches();
    EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let timer = LedcTimerDriver::new(
        peripherals.ledc.timer0,
        &TimerConfig::default()
            .frequency(Hertz(PWM_FREQUENCY_HZ))
            .resolution(RESOLUTION),
    )?;
    let mut led = LedPwm::new(peripherals.ledc.channel0, &timer, peripherals.pins.gpio4)?;

    info!(
        "led-pwm ready: {} LEDC timer0/channel0 {} Hz 12-bit max_duty={}",
        LED_GPIO,
        PWM_FREQUENCY_HZ,
        led.max_duty()
    );

    // Fixed steps make it easy to eyeball 0/25/50/75/100% before the breathing loop.
    led.set_brightness(0)?;
    FreeRtos::delay_ms(400);
    for percent in [25u8, 50, 75, 100] {
        let duty = led.set_brightness(percent)?;
        info!(
            "step {}% -> duty {}/{} ({}%)",
            percent,
            duty,
            led.max_duty(),
            pwm::duty_percent(duty, led.max_duty())
        );
        FreeRtos::delay_ms(700);
    }
    led.off()?;
    FreeRtos::delay_ms(400);

    info!("starting PWM breathing loop (0..100..0%)");
    let mut tick: u32 = 0;
    loop {
        for percent in (0..=100u8).step_by(5) {
            led.set_brightness(percent)?;
            if percent % 25 == 0 {
                let duty = led.duty();
                info!(
                    "up   {:3}% duty {}/{} ({}%)",
                    percent,
                    duty,
                    led.max_duty(),
                    pwm::duty_percent(duty, led.max_duty())
                );
            }
            FreeRtos::delay_ms(35);
        }
        FreeRtos::delay_ms(250);
        for percent in (0..=100u8).rev().step_by(5) {
            led.set_brightness(percent)?;
            if percent % 25 == 0 {
                let duty = led.duty();
                info!(
                    "down {:3}% duty {}/{} ({}%)",
                    percent,
                    duty,
                    led.max_duty(),
                    pwm::duty_percent(duty, led.max_duty())
                );
            }
            FreeRtos::delay_ms(35);
        }
        FreeRtos::delay_ms(250);
        tick = tick.wrapping_add(1);
        if tick == 1 {
            info!("breathing loop running");
        }
    }
}
