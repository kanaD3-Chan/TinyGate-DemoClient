//! NimBLE GATT controller service for the TinyGate S3 LED controller.
//!
//! Service: `6f1a1001-7d3c-4c1e-9a7f-74696e796761`
//! Characteristic: `6f1a1002-7d3c-4c1e-9a7f-74696e796761`
//!   - Read: current brightness as one byte, 0..=100 (%)
//!   - Write / Write Without Response: one byte 0..=100 (%)
//!   - Indicate: emits the new brightness after each accepted write
//!
//! The GATT callback runs on the NimBLE host task and only updates atomics;
//! the main loop applies the value to LEDC and sends indications.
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

gatt_services!(SERVICES {
    primary(SERVICE_UUID) {
        chr(BRIGHTNESS_UUID, Read | Write | WriteNoRsp | Indicate);
    }
});

const ATT_ERR_ATTR_NOT_FOUND: u8 = 0x0A;
const ATT_ERR_INVALID_LENGTH: u8 = 0x0D;
const ATT_ERR_UNLIKELY: u8 = 0x0E;
const ATT_ERR_VALUE_NOT_ALLOWED: u8 = 0x13;

static BRIGHTNESS: AtomicU8 = AtomicU8::new(0);
static BRIGHTNESS_HANDLE: AtomicU16 = AtomicU16::new(0);
static BRIGHTNESS_CHANGED: AtomicBool = AtomicBool::new(false);
static NEEDS_ADVERTISING: AtomicBool = AtomicBool::new(false);
static SUBSCRIBERS: Mutex<Vec<ConnHandle>> = Mutex::new(Vec::new());

fn subscribers() -> std::sync::MutexGuard<'static, Vec<ConnHandle>> {
    SUBSCRIBERS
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
    match event {
        GattsEvent::Register(BleGattRegister::Characteristic {
            uuid, val_handle, ..
        }) if uuid == BRIGHTNESS_UUID => {
            BRIGHTNESS_HANDLE.store(val_handle, Ordering::Relaxed);
            info!("BLE GATT brightness characteristic registered (handle {val_handle})");
            0
        }
        GattsEvent::Read {
            attr_handle,
            mut reply,
            ..
        } if attr_handle == BRIGHTNESS_HANDLE.load(Ordering::Relaxed) => {
            let value = [BRIGHTNESS.load(Ordering::Relaxed)];
            match reply.append(&value) {
                Ok(()) => 0,
                Err(error) => {
                    warn!("BLE read reply failed: {error}");
                    ATT_ERR_UNLIKELY
                }
            }
        }
        GattsEvent::Write {
            attr_handle, data, ..
        } if attr_handle == BRIGHTNESS_HANDLE.load(Ordering::Relaxed) => {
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
        GattsEvent::SubscriptionChanged {
            conn_handle,
            attr_handle,
            cur_notify,
            cur_indicate,
            ..
        } if attr_handle == BRIGHTNESS_HANDLE.load(Ordering::Relaxed) => {
            let mut subs = subscribers();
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
            subscribers().retain(|&handle| handle != conn_handle);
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

pub struct BleController<'d> {
    driver: BleDriver<'d, &'static GattServices<2>>,
    name: String,
}

impl<'d> BleController<'d> {
    pub fn init<M>(modem: M, initial_brightness: u8) -> Result<Self>
    where
        M: BluetoothModemPeripheral + 'd,
    {
        BRIGHTNESS.store(initial_brightness.min(100), Ordering::Relaxed);
        BRIGHTNESS_CHANGED.store(false, Ordering::Relaxed);
        BRIGHTNESS_HANDLE.store(0, Ordering::Relaxed);
        NEEDS_ADVERTISING.store(false, Ordering::Relaxed);
        subscribers().clear();

        let name = device_name();
        let driver = BleDriver::new_with_services(modem, &SERVICES)?;
        driver.gatts_subscribe(on_gatts);
        driver.host_subscribe(on_host);
        driver.gap_subscribe(on_gap);
        driver.start()?;
        info!("BLE controller initialized as {name}");
        Ok(Self { driver, name })
    }

    /// Start/restart advertising, apply pending brightness changes and notify
    /// subscribers. Returns the new brightness when a write arrived.
    pub fn poll(&self) -> Result<Option<u8>> {
        if NEEDS_ADVERTISING.swap(false, Ordering::Relaxed)
            && let Err(error) = self.start_advertising()
        {
            warn!("BLE advertising start failed: {error}");
        }
        if BRIGHTNESS_CHANGED.swap(false, Ordering::Relaxed) {
            let value = BRIGHTNESS.load(Ordering::Relaxed);
            self.indicate_brightness(value);
            return Ok(Some(value));
        }
        Ok(None)
    }

    pub fn brightness(&self) -> u8 {
        BRIGHTNESS.load(Ordering::Relaxed)
    }

    fn start_advertising(&self) -> Result<(), BleError> {
        ensure_addr(false)?;
        self.driver.set_device_name(&self.name)?;
        let fields = BleAdvFields {
            flags: 0x06, // LE General Discoverable, BR/EDR unsupported
            name: Some(&self.name),
            ..Default::default()
        };
        self.driver.adv_set_fields(&fields)?;
        let params = BleAdvParams {
            conn_mode: 2,   // BLE_GAP_CONN_MODE_UND
            disc_mode: 2,   // BLE_GAP_DISC_MODE_GEN
            itvl_min: 0x30, // 30 ms, in 0.625 ms units
            itvl_max: 0x60, // 60 ms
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
        let targets = subscribers().clone();
        for conn_handle in targets {
            match self.driver.indicate(conn_handle, handle, &[value]) {
                Ok(()) => debug!("BLE indicated brightness {value}% to conn {conn_handle}"),
                Err(error) => warn!("BLE indicate to conn {conn_handle} failed: {error}"),
            }
        }
    }
}
