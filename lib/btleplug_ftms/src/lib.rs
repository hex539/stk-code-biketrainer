//  SuperTuxKart - a fun racing game with go-kart
//  Copyright (C) 2026 SuperTuxKart-Team
//  SPDX-License-Identifier: GPL-3.0-or-later

use btleplug::api::{
    Central, CharPropFlags, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType,
};
use btleplug::platform::{Manager, Peripheral};
use futures::stream::StreamExt;
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::ptr;
use std::time::Duration;
use tokio::runtime::{Builder, Runtime};
use tokio::task::JoinHandle;
use uuid::Uuid;

const UUID_SERVICE_FTMS: u16 = 0x1826;
const UUID_CHAR_FTMS_FEATURE: u16 = 0x2ACC;
const UUID_CHAR_INDOOR_BIKE_DATA: u16 = 0x2AD2;
const UUID_CHAR_RESISTANCE_RANGE: u16 = 0x2AD6;
const UUID_CHAR_CONTROL_POINT: u16 = 0x2AD9;

const BLE_BASE_MASK: u128 = 0x00000000_0000_1000_8000_00805f9b34fb;

pub type BtleplugNotifyFn = Option<
    unsafe extern "C" fn(userdata: *mut c_void, char_short_uuid: u16, data: *const u8, len: usize),
>;
pub type BtleplugLogFn =
    Option<unsafe extern "C" fn(userdata: *mut c_void, level: c_int, msg: *const c_char)>;
pub type BtleplugConnectedFn = Option<
    unsafe extern "C" fn(
        userdata: *mut c_void,
        name: *const c_char,
        address: *const c_char,
        has_control_point: u8,
        feature_data: *const u8,
        feature_len: usize,
        range_data: *const u8,
        range_len: usize,
    ),
>;

fn ble_uuid(short: u16) -> Uuid {
    Uuid::from_u128(((short as u128) << 96) | BLE_BASE_MASK)
}

fn to_short_ble_uuid(u: Uuid) -> Option<u16> {
    let v = u.as_u128();
    if (v & !0x0000ffff_0000_0000_0000_000000000000) == BLE_BASE_MASK {
        Some(((v >> 96) & 0xffff) as u16)
    } else {
        None
    }
}

fn log_msg(on_log: BtleplugLogFn, userdata: usize, level: c_int, msg: &str) {
    if let Some(cb) = on_log {
        if let Ok(cstr) = CString::new(msg) {
            unsafe {
                cb(userdata as *mut c_void, level, cstr.as_ptr());
            }
        }
    }
}

struct ConnectedBike {
    peripheral: Peripheral,
    indoor_bike_char: Characteristic,
    control_point_char: Option<Characteristic>,
    notify_task: Option<JoinHandle<()>>,
}

pub struct BtleplugBikeHandle {
    rt: Runtime,
    manager: Option<Manager>,
    on_notify: BtleplugNotifyFn,
    on_log: BtleplugLogFn,
    userdata: usize,
    connected: Option<ConnectedBike>,
}

impl BtleplugBikeHandle {
    fn disconnect_internal(&mut self) {
        if let Some(mut conn) = self.connected.take() {
            if let Some(task) = conn.notify_task.take() {
                task.abort();
                let _ = self.rt.block_on(task);
            }
            self.rt.block_on(async {
                if conn.peripheral.is_connected().await.unwrap_or(false) {
                    if let Some(ref cp) = conn.control_point_char {
                        let _ = conn.peripheral.unsubscribe(cp).await;
                    }
                    let _ = conn.peripheral.unsubscribe(&conn.indoor_bike_char).await;
                    let _ = conn.peripheral.disconnect().await;
                }
            });
        }
    }
}

#[no_mangle]
pub extern "C" fn btleplug_ftms_create(
    on_notify: BtleplugNotifyFn,
    on_log: BtleplugLogFn,
    userdata: *mut c_void,
) -> *mut BtleplugBikeHandle {
    let rt = match Builder::new_multi_thread()
        .worker_threads(1)
        .thread_name("stk-ble-ftms")
        .enable_all()
        .build()
    {
        Ok(rt) => rt,
        Err(_) => return ptr::null_mut(),
    };

    Box::into_raw(Box::new(BtleplugBikeHandle {
        rt,
        manager: None,
        on_notify,
        on_log,
        userdata: userdata as usize,
        connected: None,
    }))
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_destroy(handle: *mut BtleplugBikeHandle) {
    if !handle.is_null() {
        let mut boxed = Box::from_raw(handle);
        boxed.disconnect_internal();
    }
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_disconnect(handle: *mut BtleplugBikeHandle) {
    if !handle.is_null() {
        (*handle).disconnect_internal();
    }
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_is_connected(handle: *mut BtleplugBikeHandle) -> c_int {
    if handle.is_null() {
        return 0;
    }
    let h = &*handle;
    let Some(ref conn) = h.connected else {
        return 0;
    };
    c_int::from(
        h.rt.block_on(async { conn.peripheral.is_connected().await.unwrap_or(false) }),
    )
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_write_control_point(
    handle: *mut BtleplugBikeHandle,
    data: *const u8,
    len: usize,
) -> c_int {
    if handle.is_null() || data.is_null() || len == 0 {
        return 0;
    }
    let h = &*handle;
    let Some(ref conn) = h.connected else {
        return 0;
    };
    let Some(ref cp_char) = conn.control_point_char else {
        return 0;
    };
    let payload = std::slice::from_raw_parts(data, len);
    let write_type = if cp_char.properties.contains(CharPropFlags::WRITE) {
        WriteType::WithResponse
    } else {
        WriteType::WithoutResponse
    };

    c_int::from(
        h.rt.block_on(async { conn.peripheral.write(cp_char, payload, write_type).await })
            .is_ok(),
    )
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_scan_and_connect(
    handle: *mut BtleplugBikeHandle,
    preferred_filter: *const c_char,
    scan_timeout_ms: u32,
    cancel_flag: *const u8,
    on_connected: BtleplugConnectedFn,
) -> c_int {
    if handle.is_null() {
        return 0;
    }
    let h = &mut *handle;
    h.disconnect_internal();

    let on_log = h.on_log;
    let notify_cb = h.on_notify;
    let cb_userdata = h.userdata;

    let preferred = if preferred_filter.is_null() {
        String::new()
    } else {
        CStr::from_ptr(preferred_filter)
            .to_string_lossy()
            .to_ascii_lowercase()
    };

    let is_cancelled = || -> bool {
        !cancel_flag.is_null() && ptr::read_volatile(cancel_flag) != 0
    };

    if h.manager.is_none() {
        match h.rt.block_on(async { Manager::new().await }) {
            Ok(mgr) => h.manager = Some(mgr),
            Err(e) => {
                log_msg(
                    on_log,
                    cb_userdata,
                    2,
                    &format!("Failed to initialize BLE manager: {e}"),
                );
                return 0;
            }
        }
    }
    let manager_ref = h.manager.as_ref().unwrap();
    let ftms_uuid = ble_uuid(UUID_SERVICE_FTMS);
    let timeout_ms = if scan_timeout_ms > 0 { scan_timeout_ms } else { 5000 };

    let result: Result<(ConnectedBike, String, String, bool, Vec<u8>, Vec<u8>), String> =
        h.rt.block_on(async {
            let adapters = manager_ref
                .adapters()
                .await
                .map_err(|e| format!("Failed to query BLE adapters: {e}"))?;
            let adapter = adapters
                .into_iter()
                .next()
                .ok_or_else(|| "No Bluetooth LE adapters found on this system.".to_string())?;

            if let Ok(info) = adapter.adapter_info().await {
                log_msg(
                    on_log,
                    cb_userdata,
                    0,
                    &format!("Using BLE adapter (btleplug): {info}"),
                );
            }

            adapter
                .start_scan(ScanFilter::default())
                .await
                .map_err(|e| format!("Failed to start BLE scan: {e}"))?;

            let mut elapsed = 0u32;
            while elapsed < timeout_ms {
                if is_cancelled() {
                    let _ = adapter.stop_scan().await;
                    return Err("Connection cancelled.".to_string());
                }
                tokio::time::sleep(Duration::from_millis(100)).await;
                elapsed += 100;
            }
            let _ = adapter.stop_scan().await;

            if is_cancelled() {
                return Err("Connection cancelled.".to_string());
            }

            let peripherals = adapter
                .peripherals()
                .await
                .map_err(|e| format!("Failed to list discovered BLE peripherals: {e}"))?;

            let mut best: Option<(i32, Peripheral, String, String)> = None;
            for p in peripherals {
                let Ok(Some(props)) = p.properties().await else {
                    continue;
                };
                let name = props.local_name.unwrap_or_default();
                let addr = props.address.to_string();
                let has_ftms = props.services.contains(&ftms_uuid);
                let matches_pref = !preferred.is_empty()
                    && (name.to_ascii_lowercase().contains(&preferred)
                        || addr.to_ascii_lowercase().contains(&preferred));

                if !has_ftms && !matches_pref {
                    continue;
                }

                let rssi = props.rssi.unwrap_or(-100).clamp(-127, 0) as i32;
                let score = rssi
                    + if matches_pref { 1000 } else { 0 }
                    + if has_ftms { 200 } else { 0 };

                log_msg(
                    on_log,
                    cb_userdata,
                    0,
                    &format!(
                        "Found FTMS bike candidate: '{}' [{}] (FTMS={}, RSSI={})",
                        name, addr, has_ftms as u8, rssi
                    ),
                );

                if best.as_ref().map_or(true, |(best_sc, _, _, _)| score > *best_sc) {
                    best = Some((score, p, name, addr));
                }
            }

            let (_, chosen, chosen_name, chosen_addr) =
                best.ok_or_else(|| "No FTMS exercise bike found during BLE scan.".to_string())?;

            chosen
                .connect()
                .await
                .map_err(|e| format!("BLE connect failed: {e}"))?;
            chosen
                .discover_services()
                .await
                .map_err(|e| format!("BLE GATT service discovery failed: {e}"))?;

            let mut indoor_bike_char: Option<Characteristic> = None;
            let mut feature_char: Option<Characteristic> = None;
            let mut range_char: Option<Characteristic> = None;
            let mut cp_char: Option<Characteristic> = None;

            for ch in chosen.characteristics() {
                if ch.service_uuid != ftms_uuid {
                    continue;
                }
                match to_short_ble_uuid(ch.uuid) {
                    Some(UUID_CHAR_INDOOR_BIKE_DATA) => indoor_bike_char = Some(ch),
                    Some(UUID_CHAR_FTMS_FEATURE) => feature_char = Some(ch),
                    Some(UUID_CHAR_RESISTANCE_RANGE) => range_char = Some(ch),
                    Some(UUID_CHAR_CONTROL_POINT) => cp_char = Some(ch),
                    _ => {}
                }
            }

            let Some(ibd_char) = indoor_bike_char else {
                let _ = chosen.disconnect().await;
                return Err(
                    "Connected device lacks FTMS Indoor Bike Data (0x1826 / 0x2AD2).".to_string(),
                );
            };

            let feat_bytes = match feature_char {
                Some(ref fc) => chosen.read(fc).await.unwrap_or_default(),
                None => Vec::new(),
            };
            let range_bytes = match range_char {
                Some(ref rc) => chosen.read(rc).await.unwrap_or_default(),
                None => Vec::new(),
            };

            let mut stream = chosen
                .notifications()
                .await
                .map_err(|e| format!("Failed to open BLE notification stream: {e}"))?;

            let mut has_cp = false;
            if let Some(ref cpc) = cp_char {
                if chosen.subscribe(cpc).await.is_ok() {
                    has_cp = true;
                } else {
                    log_msg(
                        on_log,
                        cb_userdata,
                        1,
                        "Could not subscribe to FTMS Control Point (0x2AD9).",
                    );
                }
            }

            if let Err(e) = chosen.subscribe(&ibd_char).await {
                let _ = chosen.disconnect().await;
                return Err(format!("Failed to subscribe to FTMS 0x2AD2: {e}"));
            }

            let notify_task = tokio::spawn(async move {
                while let Some(item) = stream.next().await {
                    if let (Some(cb), Some(short_uuid)) =
                        (notify_cb, to_short_ble_uuid(item.uuid))
                    {
                        if short_uuid == UUID_CHAR_INDOOR_BIKE_DATA
                            || short_uuid == UUID_CHAR_CONTROL_POINT
                        {
                            unsafe {
                                cb(
                                    cb_userdata as *mut c_void,
                                    short_uuid,
                                    item.value.as_ptr(),
                                    item.value.len(),
                                );
                            }
                        }
                    }
                }
            });

            let conn = ConnectedBike {
                peripheral: chosen,
                indoor_bike_char: ibd_char,
                control_point_char: if has_cp { cp_char } else { None },
                notify_task: Some(notify_task),
            };
            Ok((conn, chosen_name, chosen_addr, has_cp, feat_bytes, range_bytes))
        });

    match result {
        Ok((conn, name, addr, has_cp, feat, range)) => {
            if let Some(cb) = on_connected {
                let c_name = CString::new(name).unwrap_or_default();
                let c_addr = CString::new(addr).unwrap_or_default();
                cb(
                    cb_userdata as *mut c_void,
                    c_name.as_ptr(),
                    c_addr.as_ptr(),
                    u8::from(has_cp),
                    feat.as_ptr(),
                    feat.len(),
                    range.as_ptr(),
                    range.len(),
                );
            }
            h.connected = Some(conn);
            1
        }
        Err(err) => {
            log_msg(on_log, cb_userdata, 2, &err);
            0
        }
    }
}
