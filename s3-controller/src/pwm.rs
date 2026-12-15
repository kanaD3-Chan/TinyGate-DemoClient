//! LEDC PWM wrapper for the S3 controller's external LED.
//!
//! The LED is wired active-high: GPIO -> resistor -> LED anode, LED cathode
//! -> GND. Brightness is expressed as 0..=100 percent and mapped linearly to
//! the LEDC duty range.
use anyhow::Result;
use esp_idf_svc::hal::gpio::OutputPin;
use esp_idf_svc::hal::ledc::{LedcChannel, LedcDriver, LedcTimerDriver};

pub struct LedPwm<'d> {
    driver: LedcDriver<'d>,
    max_duty: u32,
}

impl<'d> LedPwm<'d> {
    pub fn new<C, P>(channel: C, timer: &LedcTimerDriver<'d, C::SpeedMode>, pin: P) -> Result<Self>
    where
        C: LedcChannel + 'd,
        P: OutputPin + 'd,
    {
        let driver = LedcDriver::new(channel, timer, pin)?;
        let max_duty = driver.get_max_duty();
        Ok(Self { driver, max_duty })
    }

    pub fn max_duty(&self) -> u32 {
        self.max_duty
    }

    pub fn duty(&self) -> u32 {
        self.driver.get_duty()
    }

    /// Set brightness in percent (clamped to 0..=100) and return the raw duty.
    pub fn set_brightness(&mut self, percent: u8) -> Result<u32> {
        let percent = u32::from(percent.min(100));
        let duty = (self.max_duty * percent + 50) / 100;
        self.driver.set_duty(duty.min(self.max_duty))?;
        Ok(self.driver.get_duty())
    }

    pub fn off(&mut self) -> Result<()> {
        self.driver.disable()?;
        Ok(())
    }
}

/// Linear percentage lookup for a 12-bit LEDC duty value (helper for logs).
pub fn duty_percent(duty: u32, max_duty: u32) -> u32 {
    if max_duty == 0 {
        0
    } else {
        (duty * 100 + max_duty / 2) / max_duty
    }
}

#[cfg(test)]
mod tests {
    use super::duty_percent;

    #[test]
    fn duty_percent_rounds_to_nearest() {
        assert_eq!(duty_percent(0, 4095), 0);
        assert_eq!(duty_percent(4095, 4095), 100);
        assert_eq!(duty_percent(2048, 4095), 50);
    }
}
