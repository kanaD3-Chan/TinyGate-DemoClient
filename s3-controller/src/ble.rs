//! NimBLE GATT controller service for the TinyGate S3 LED + Buzzer controller.
//!
//! Service: `6f1a1001-7d3c-4c1e-9a7f-74696e796761`
//! - Brightness (`6f1a1002-7d3c-4c1e-9a7f-74696e796761`):
//!   Read / Write / WriteNoRsp / Indicate; 1 byte `0..=100` (%).
//! - Buzzer Power (`6f1a1003-7d3c-4c1e-9a7f-74696e796761`):
//!   Read / Write / WriteNoRsp / Indicate; 1 byte `0` (OFF) or `1` (ON).
//!
//! The GATT callback runs on the NimBLE host task and only updates atomics;
//! the main loop applies changes to LEDC/GPIO and sends indications.
use anyhow::Result;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU8, Ordering};
use esp_idf_svc::ble::gap::{BleAdvFields, BleAdvParams, GapEvent};
use esp_idf_svc::ble::gatt::server::{BleGattRegister, GattServices, GattsEvent};
use esp_idf_svc::ble::{ensure_addr, BleDriver, BleError, BleUuid, ConnHandle, HostEvent};
use esp_idf_svc::gatt_services;
use esp_idf_svc::hal::modem::BluetoothModemPeripheral;
use log::{debug, info, warn};
use std::sync::Mutex;

pub const SERVICE_UUID: BleUuid =
    BleUuid::uuid128(0x6f1a1001_7d3c4c1e_9a7f7469_6e796761);
pub const BRIGHTNESS_UUID: BleUuid =
    BleUuid::uuid128(0x6f1a1002_7d3c4c1e_9a7f7469_6e796761);
pub const BUZZER_UUID: BleUuid =
    BleUuid::uuid128(0x6f1a1003_7d3c4c1e_9a7f7469_6e796761);

gatt_services!(SERVICES {
    primary(SERVICE_UUID) {
        chr(BRIGHTNESS_UUID, Read | Write | WriteNoRsp | Indicate);
        chr(BUZZER_UUID, Read | Write | WriteNoRsp | Indicate);
    }
});

const ATT_ERR_ATTR_NOT_FOUND: u8 = 0x0A;
const ATT_ERR_INVALID_LENGTH: u8 = 0x0D;
const ATT_ERR_UNLIKELY: u8 = 0x0E;
const ATT_ERR_VALUE_NOT_ALLOWED: u8 = 0x13;

static BRIGHTNESS: AtomicU8 = AtomicU8::new(0);
static BRIGHTNESS_HANDLE: AtomicU16 = AtomicU16::new(0);
static BRIGHTNESS_CHANGED: AtomicBool = AtomicBool::new(false);

static BUZZER: AtomicBool = AtomicBool::new(false);
static BUZZER_HANDLE: AtomicU16 = AtomicU16::new(0);
static BUZZER_CHANGED: AtomicBool = AtomicBool::new(false);

static NEEDS_ADVERTISING: AtomicBool = AtomicBool::new(false);
static BRIGHTNESS_SUBS: Mutex<Vec<ConnHandle>> = Mutex::new(Vec::new());
static BUZZER_SUBS: Mutex<Vec<ConnHandle>> = Mutex::new(Vec::new());

fn brightness_subs() -> std::sync::MutexGuard<'static, Vec<ConnHandle>> {
    BRIGHTNESS_SUBS
        .lock()
        .unwrap_or_else(|poison| poison.into_inner())
}

fn buzzer_subs() -> std::sync::MutexGuard<'static, Vec<ConnHandle>> {
    BUZZER_SUBS
        .lock()
        .unwrap_or_else(|poison| poison.into_inner())
}

fn device_name() -> String {
    let mut mac = [0u8; 6];
    // SAFETY: writes exactly 6 bytes into the array on success.
    let err = unsafe { esp_idf_svc::sys::esp_efuse_mac_get_default(mac.as_mut_ptr()) };
    if err == 0 {
        format!("TinyGate-LED-{:02x}{:02x}", mac[4], mac[5])
    } else {
        "TinyGate-LED".to_string()
    }
}

fn on_gatts(event: GattsEvent<'_>) -> u8 {
    let brightness_h = BRIGHTNESS_HANDLE.load(Ordering::Relaxed);
    let buzzer_h = BUZZER_HANDLE.load(Ordering::Relaxed);

    match event {
        GattsEvent::Register(BleGattRegister::Characteristic {
            uuid, val_handle, ..
        }) if uuid == BRIGHTNESS_UUID => {
            BRIGHTNESS_HANDLE.store(val_handle, Ordering::Relaxed);
            info!("BLE GATT brightness characteristic registered (handle {val_handle})");
            0
        }
        GattsEvent::Register(BleGattRegister::Characteristic {
            uuid, val_handle, ..
        }) if uuid == BUZZER_UUID => {
            BUZZER_HANDLE.store(val_handle, Ordering::Relaxed);
            info!("BLE GATT buzzer characteristic registered (handle {val_handle})");
            0
        }
        GattsEvent::Read {
            attr_handle,
            mut reply,
            ..
        } if attr_handle == brightness_h && brightness_h != 0 => {
            let value = [BRIGHTNESS.load(Ordering::Relaxed)];
            match reply.append(&value) {
                Ok(()) => 0,
                Err(error) => {
                    warn!("BLE brightness read reply failed: {error}");
                    ATT_ERR_UNLIKELY
                }
            }
        }
        GattsEvent::Read {
            attr_handle,
            mut reply,
            ..
        } if attr_handle == buzzer_h && buzzer_h != 0 => {
            let value = [u8::from(BUZZER.load(Ordering::Relaxed))];
            match reply.append(&value) {
                Ok(()) => 0,
                Err(error) => {
                    warn!("BLE buzzer read reply failed: {error}");
                    ATT_ERR_UNLIKELY
                }
            }
        }
        GattsEvent::Write {
            attr_handle, data, ..
        } if attr_handle == brightness_h && brightness_h != 0 => {
            let mut buffer = [0u8; 8];
            match data.read(&mut buffer) {
                Ok(1) => {
                    let requested = buffer[0];
                    if requested > 100 {
                        warn!("BLE brightness write rejected: {requested}% (> 100)");
                        return ATT_ERR_VALUE_NOT_ALLOWED;
                    }
                    BRIGHTNESS.store(requested, Ordering::Relaxed);
                    BRIGHTNESS_CHANGED.store(true, Ordering::Relaxed);
                    info!("BLE brightness write: {requested}%");
                    0
                }
                Ok(length) => {
                    warn!("BLE brightness write rejected: {length} bytes (expected 1)");
                    ATT_ERR_INVALID_LENGTH
                }
                Err(error) => {
                    warn!("BLE brightness write read failed: {error}");
                    ATT_ERR_UNLIKELY
                }
            }
        }
        GattsEvent::Write {
            attr_handle, data, ..
        } if attr_handle == buzzer_h && buzzer_h != 0 => {
            let mut buffer = [0u8; 8];
            match data.read(&mut buffer) {
                Ok(1) => {
                    let requested = buffer[0];
                    if requested > 1 {
                        warn!("BLE buzzer write rejected: {requested} (expected 0 or 1)");
                        return ATT_ERR_VALUE_NOT_ALLOWED;
                    }
                    let on = requested == 1;
                    BUZZER.store(on, Ordering::Relaxed);
                    BUZZER_CHANGED.store(true, Ordering::Relaxed);
                    info!("BLE buzzer write: {}", if on { "ON" } else { "OFF" });
                    0
                }
                Ok(length) => {
                    warn!("BLE buzzer write rejected: {length} bytes (expected 1)");
                    ATT_ERR_INVALID_LENGTH
                }
                Err(error) => {
                    warn!("BLE buzzer write read failed: {error}");
                    ATT_ERR_UNLIKELY
                }
            }
        }
        GattsEvent::SubscriptionChanged {
            conn_handle,
            attr_handle,
            cur_notify,
            cur_indicate,
            ..
        } if attr_handle == brightness_h && brightness_h != 0 => {
            let mut subs = brightness_subs();
            subs.retain(|&handle| handle != conn_handle);
            let subscribed = cur_notify || cur_indicate;
            if subscribed {
                subs.push(conn_handle);
            }
            info!(
                "BLE brightness indications {} for conn {conn_handle}",
                if subscribed { "enabled" } else { "disabled" }
            );
            0
        }
        GattsEvent::SubscriptionChanged {
            conn_handle,
            attr_handle,
            cur_notify,
            cur_indicate,
            ..
        } if attr_handle == buzzer_h && buzzer_h != 0 => {
            let mut subs = buzzer_subs();
            subs.retain(|&handle| handle != conn_handle);
            let subscribed = cur_notify || cur_indicate;
            if subscribed {
                subs.push(conn_handle);
            }
            info!(
                "BLE buzzer indications {} for conn {conn_handle}",
                if subscribed { "enabled" } else { "disabled" }
            );
            0
        }
        GattsEvent::Read { .. } | GattsEvent::Write { .. } => ATT_ERR_ATTR_NOT_FOUND,
        _ => 0,
    }
}

fn on_host(event: HostEvent) {
    match event {
        HostEvent::Sync => {
            info!("BLE host synced");
            NEEDS_ADVERTISING.store(true, Ordering::Relaxed);
        }
        HostEvent::Reset { reason } => {
            warn!("BLE host reset: reason {reason}");
        }
    }
}

fn on_gap(event: GapEvent) -> i32 {
    match event {
        GapEvent::Connect {
            conn_handle,
            status,
        } => match status {
            Ok(()) => info!("BLE connected: conn {conn_handle}"),
            Err(error) => warn!("BLE connect failed: {error}"),
        },
        GapEvent::Disconnect {
            conn_handle,
            reason,
        } => {
            brightness_subs().retain(|&handle| handle != conn_handle);
            buzzer_subs().retain(|&handle| handle != conn_handle);
            NEEDS_ADVERTISING.store(true, Ordering::Relaxed);
            info!("BLE disconnected: conn {conn_handle}, reason {reason}");
        }
        GapEvent::Mtu { conn_handle, value } => {
            debug!("BLE MTU conn {conn_handle} = {value}");
        }
        GapEvent::Other => {}
    }
    0
}

#[derive(Default)]
pub struct PollUpdate {
    pub brightness: Option<u8>,
    pub buzzer: Option<bool>,
}

pub struct BleController<'d> {
    driver: BleDriver<'d, &'static GattServices<2>>,
    name: String,
}

impl<'d> BleController<'d> {
    pub fn init<M>(modem: M, initial_brightness: u8, initial_buzzer: bool) -> Result<Self>
    where
        M: BluetoothModemPeripheral + 'd,
    {
        BRIGHTNESS.store(initial_brightness.min(100), Ordering::Relaxed);
        BRIGHTNESS_CHANGED.store(false, Ordering::Relaxed);
        BRIGHTNESS_HANDLE.store(0, Ordering::Relaxed);

        BUZZER.store(initial_buzzer, Ordering::Relaxed);
        BUZZER_CHANGED.store(false, Ordering::Relaxed);
        BUZZER_HANDLE.store(0, Ordering::Relaxed);

        NEEDS_ADVERTISING.store(false, Ordering::Relaxed);
        brightness_subs().clear();
        buzzer_subs().clear();

        let name = device_name();
        let driver = BleDriver::new_with_services(modem, &SERVICES)?;
        driver.gatts_subscribe(on_gatts);
        driver.host_subscribe(on_host);
        driver.gap_subscribe(on_gap);
        driver.start()?;
        info!("BLE controller initialized as {name}");
        Ok(Self { driver, name })
    }

    /// Start/restart advertising, apply pending brightness/buzzer changes and
    /// indicate subscribers.
    pub fn poll(&self) -> Result<PollUpdate> {
        if NEEDS_ADVERTISING.swap(false, Ordering::Relaxed)
            && let Err(error) = self.start_advertising()
        {
            warn!("BLE advertising start failed: {error}");
        }
        let mut update = PollUpdate::default();
        if BRIGHTNESS_CHANGED.swap(false, Ordering::Relaxed) {
            let value = BRIGHTNESS.load(Ordering::Relaxed);
            self.indicate_brightness(value);
            update.brightness = Some(value);
        }
        if BUZZER_CHANGED.swap(false, Ordering::Relaxed) {
            let on = BUZZER.load(Ordering::Relaxed);
            self.indicate_buzzer(on);
            update.buzzer = Some(on);
        }
        Ok(update)
    }

    pub fn brightness(&self) -> u8 {
        BRIGHTNESS.load(Ordering::Relaxed)
    }

    pub fn buzzer(&self) -> bool {
        BUZZER.load(Ordering::Relaxed)
    }

    fn start_advertising(&self) -> Result<(), BleError> {
        ensure_addr(false)?;
        self.driver.set_device_name(&self.name)?;
        let fields = BleAdvFields {
            flags: 0x06,
            name: Some(&self.name),
            ..Default::default()
        };
        self.driver.adv_set_fields(&fields)?;
        let params = BleAdvParams {
            conn_mode: 2,
            disc_mode: 2,
            itvl_min: 0x30,
            itvl_max: 0x60,
            ..Default::default()
        };
        self.driver.adv_start(0, &params)?;
        info!("BLE advertising as {:?}", self.name);
        Ok(())
    }

    fn indicate_brightness(&self, value: u8) {
        let handle = BRIGHTNESS_HANDLE.load(Ordering::Relaxed);
        if handle == 0 {
            return;
        }
        let targets = brightness_subs().clone();
        for conn_handle in targets {
            match self.driver.indicate(conn_handle, handle, &[value]) {
                Ok(()) => debug!("BLE indicated brightness {value}% to conn {conn_handle}"),
                Err(error) => warn!("BLE brightness indicate to conn {conn_handle} failed: {error}"),
            }
        }
    }

    fn indicate_buzzer(&self, on: bool) {
        let handle = BUZZER_HANDLE.load(Ordering::Relaxed);
        if handle == 0 {
            return;
        }
        let targets = buzzer_subs().clone();
        let raw = [u8::from(on)];
        for conn_handle in targets {
            match self.driver.indicate(conn_handle, handle, &raw) {
                Ok(()) => debug!(
                    "BLE indicated buzzer {} to conn {conn_handle}",
                    if on { "ON" } else { "OFF" }
                ),
                Err(error) => warn!("BLE buzzer indicate to conn {conn_handle} failed: {error}"),
            }
        }
    }
}
