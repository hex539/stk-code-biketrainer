//  SuperTuxKart - a fun racing game with go-kart
//  Copyright (C) 2026 SuperTuxKart-Team
//  SPDX-License-Identifier: GPL-3.0-or-later

use btleplug::api::{
    Central, CharPropFlags, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType,
};
use btleplug::platform::{Manager, Peripheral};
use ftms::measurement::{
    decode_measurement, MeasurementKind, MeasurementOptions, MeasurementResistanceFormat,
    TreadmillPaceFormat,
};
use ftms::normalized::{normalized_measurement, Metric, NormalizedValue};
use ftms::{
    decode_control_response, encode_control_request, ControlOptions, ControlRequest,
    ControlResponse,
};
use futures::stream::StreamExt;
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::ptr;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::runtime::{Builder, Runtime};
use tokio::sync::{mpsc, watch, Mutex};
use tokio::task::JoinHandle;
use uuid::Uuid;

const UUID_SERVICE_FTMS: u16 = 0x1826;
const UUID_CHAR_INDOOR_BIKE_DATA: u16 = 0x2AD2;
const UUID_CHAR_CONTROL_POINT: u16 = 0x2AD9;
const BLE_BASE_MASK: u128 = 0x00000000_0000_1000_8000_00805f9b34fb;

const STATE_DISCONNECTED: c_int = 0;
const STATE_SCANNING: c_int = 1;
const STATE_CONNECTING: c_int = 2;
const STATE_CONNECTED: c_int = 3;
const STATE_ERROR: c_int = 4;

const OPCODE_REQUEST_CONTROL: u8 = 0x00;
const OPCODE_START_OR_RESUME: u8 = 0x07;
const OPCODE_SET_INDOOR_BIKE_SIMULATION: u8 = 0x11;

const RESULT_SUCCESS: u8 = 0x01;
const RESULT_OP_CODE_NOT_SUPPORTED: u8 = 0x02;
const RESULT_CONTROL_NOT_PERMITTED: u8 = 0x05;

const GRADE_SEND_STEP_PCT: f32 = 0.40;
const MIN_GRADE_SEND_INTERVAL: Duration = Duration::from_millis(450);

// Road-cycling Crr (0.0040 -> 40) and Cw (0.51 kg/m -> 51) for FTMS 0x11 simulation
const DEFAULT_CRR_RAW: i32 = 40;
const DEFAULT_CW_RAW: i32 = 51;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct BtleplugBikeTelemetry {
    pub speed_kmh: f32,
    pub cadence_rpm: f32,
    pub power_w: f32,
    pub avg_power_w: f32,
    pub has_speed: u8,
    pub has_cadence: u8,
    pub has_power: u8,
    pub has_avg_power: u8,
}

pub type BtleplugTelemetryFn =
    Option<unsafe extern "C" fn(userdata: *mut c_void, telemetry: *const BtleplugBikeTelemetry)>;
pub type BtleplugStateFn = Option<
    unsafe extern "C" fn(
        userdata: *mut c_void,
        state: c_int,
        device_name: *const c_char,
        detail: *const c_char,
    ),
>;
pub type BtleplugLogFn =
    Option<unsafe extern "C" fn(userdata: *mut c_void, level: c_int, msg: *const c_char)>;

#[derive(Clone, Copy)]
struct Callbacks {
    on_telemetry: BtleplugTelemetryFn,
    on_state: BtleplugStateFn,
    on_log: BtleplugLogFn,
    userdata: usize,
}

impl Callbacks {
    fn log(self, level: c_int, msg: &str) {
        if let (Some(cb), Ok(cstr)) = (self.on_log, CString::new(msg)) {
            unsafe { cb(self.userdata as *mut c_void, level, cstr.as_ptr()) };
        }
    }

    fn emit_state(self, state: c_int, name: &str, detail: &str) {
        if let Some(cb) = self.on_state {
            let c_name = CString::new(name).unwrap_or_default();
            let c_detail = CString::new(detail).unwrap_or_default();
            unsafe { cb(self.userdata as *mut c_void, state, c_name.as_ptr(), c_detail.as_ptr()) };
        }
    }

    fn emit_telemetry(self, tel: &BtleplugBikeTelemetry) {
        if let Some(cb) = self.on_telemetry {
            unsafe { cb(self.userdata as *mut c_void, tel as *const BtleplugBikeTelemetry) };
        }
    }
}

fn ble_uuid(short: u16) -> Uuid {
    Uuid::from_u128(((short as u128) << 96) | BLE_BASE_MASK)
}

fn to_short_ble_uuid(u: Uuid) -> Option<u16> {
    let v = u.as_u128();
    ((v & !0x0000ffff_0000_0000_0000_000000000000) == BLE_BASE_MASK)
        .then_some(((v >> 96) & 0xffff) as u16)
}

fn meas_opts(resistance_format: MeasurementResistanceFormat) -> MeasurementOptions {
    MeasurementOptions {
        resistance_format,
        treadmill_pace_format: TreadmillPaceFormat::Uint16,
    }
}

fn merge_indoor_bike_packet(bytes: &[u8], merged: &mut BtleplugBikeTelemetry) -> bool {
    let mut opts = meas_opts(MeasurementResistanceFormat::Signed16Tenths);
    let Ok(mut raw) = decode_measurement(MeasurementKind::IndoorBike, bytes, opts) else {
        return false;
    };

    // Retry with 1-byte resistance if a bike uses the legacy GATT errata width for bit 5.
    if (raw.truncated || raw.trailing_bytes) && (raw.flags & (1 << 5)) != 0 {
        let alt_opts = meas_opts(MeasurementResistanceFormat::Uint8Whole);
        if let Ok(alt) = decode_measurement(MeasurementKind::IndoorBike, bytes, alt_opts) {
            if !alt.truncated && !alt.trailing_bytes {
                raw = alt;
                opts = alt_opts;
            }
        }
    }
    if raw.truncated {
        return false;
    }

    if let Some(NormalizedValue::Number(mps)) =
        normalized_measurement(&raw, opts, Metric::SpeedMetresPerSecond)
    {
        merged.speed_kmh = mps * 3.6;
        merged.has_speed = 1;
    }
    if let Some(NormalizedValue::Number(rpm)) =
        normalized_measurement(&raw, opts, Metric::CadenceRpm)
    {
        merged.cadence_rpm = rpm;
        merged.has_cadence = 1;
    }
    if let Some(NormalizedValue::Number(w)) = normalized_measurement(&raw, opts, Metric::PowerWatts)
    {
        merged.power_w = w;
        merged.has_power = 1;
    }
    if let Some(NormalizedValue::Number(aw)) =
        normalized_measurement(&raw, opts, Metric::AveragePowerWatts)
    {
        merged.avg_power_w = aw;
        merged.has_avg_power = 1;
    }
    true
}

fn simple_cp_request(opcode: u8) -> ControlRequest {
    ControlRequest { opcode, operands: [0; 5], operand_count: 0 }
}

fn simulation_request(grade_pct: f32) -> ControlRequest {
    let grade_raw = (grade_pct.clamp(-327.67, 327.67) * 100.0).round() as i32;
    ControlRequest {
        opcode: OPCODE_SET_INDOOR_BIKE_SIMULATION,
        operands: [0, grade_raw, DEFAULT_CRR_RAW, DEFAULT_CW_RAW, 0],
        operand_count: 4,
    }
}

async fn wait_cancelled(cancel_rx: &mut watch::Receiver<bool>) {
    while !*cancel_rx.borrow_and_update() {
        if cancel_rx.changed().await.is_err() {
            break;
        }
    }
}

async fn write_cp_packet(
    peripheral: &Peripheral,
    cp_char: &Characteristic,
    req: ControlRequest,
) -> bool {
    let mut buf = [0u8; 11];
    let Ok(len) = encode_control_request(req, ControlOptions::default(), &mut buf) else {
        return false;
    };
    let write_type = if cp_char.properties.contains(CharPropFlags::WRITE) {
        WriteType::WithResponse
    } else {
        WriteType::WithoutResponse
    };
    tokio::time::timeout(
        Duration::from_millis(1200),
        peripheral.write(cp_char, &buf[..len], write_type),
    )
    .await
    .map(|r| r.is_ok())
    .unwrap_or(false)
}

async fn send_cp_and_wait(
    peripheral: &Peripheral,
    cp_char: &Characteristic,
    req: ControlRequest,
    timeout: Duration,
    cp_rx: &mut mpsc::UnboundedReceiver<ControlResponse>,
    cancel_rx: &mut watch::Receiver<bool>,
) -> Option<u8> {
    while cp_rx.try_recv().is_ok() {}
    if !write_cp_packet(peripheral, cp_char, req).await {
        return None;
    }

    let deadline = tokio::time::sleep(timeout);
    tokio::pin!(deadline);
    loop {
        tokio::select! {
            _ = &mut deadline => return None,
            _ = wait_cancelled(cancel_rx) => return None,
            msg = cp_rx.recv() => match msg {
                Some(resp) if resp.request_opcode == req.opcode => return Some(resp.result_code),
                Some(_) => continue,
                None => return None,
            },
        }
    }
}

async fn acquire_control(
    peripheral: &Peripheral,
    cp_char: &Characteristic,
    cp_rx: &mut mpsc::UnboundedReceiver<ControlResponse>,
    cancel_rx: &mut watch::Receiver<bool>,
) -> bool {
    let ack = send_cp_and_wait(
        peripheral,
        cp_char,
        simple_cp_request(OPCODE_REQUEST_CONTROL),
        Duration::from_millis(2500),
        cp_rx,
        cancel_rx,
    )
    .await;
    if ack != Some(RESULT_SUCCESS) {
        return false;
    }
    let _ = send_cp_and_wait(
        peripheral,
        cp_char,
        simple_cp_request(OPCODE_START_OR_RESUME),
        Duration::from_millis(1500),
        cp_rx,
        cancel_rx,
    )
    .await;
    true
}

struct ConnectedBike {
    peripheral: Peripheral,
    display_name: String,
    ibd_char: Characteristic,
    cp_char: Option<Characteristic>,
    cp_rx: mpsc::UnboundedReceiver<ControlResponse>,
    notify_task: JoinHandle<()>,
}

async fn scan_and_connect(
    manager_slot: &Mutex<Option<Manager>>,
    cbs: Callbacks,
    preferred: &str,
    scan_timeout_ms: u32,
    debug_logging: bool,
    cancel_rx: &mut watch::Receiver<bool>,
) -> Result<Option<ConnectedBike>, String> {
    cbs.emit_state(STATE_SCANNING, "", "Scanning for FTMS exercise bikes...");

    let adapter = {
        let mut guard = manager_slot.lock().await;
        if guard.is_none() {
            *guard = Some(
                Manager::new()
                    .await
                    .map_err(|e| format!("Failed to initialize BLE manager: {e}"))?,
            );
        }
        guard
            .as_ref()
            .unwrap()
            .adapters()
            .await
            .map_err(|e| format!("Failed to query BLE adapters: {e}"))?
            .into_iter()
            .next()
            .ok_or_else(|| "No Bluetooth LE adapters found on this system.".to_string())?
    };

    if let Ok(info) = adapter.adapter_info().await {
        cbs.log(0, &format!("Using BLE adapter (btleplug): {info}"));
    }

    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(|e| format!("Failed to start BLE scan: {e}"))?;

    let wait_ms = if scan_timeout_ms > 0 { scan_timeout_ms as u64 } else { 5000 };
    tokio::select! {
        _ = tokio::time::sleep(Duration::from_millis(wait_ms)) => {}
        _ = wait_cancelled(cancel_rx) => {
            let _ = adapter.stop_scan().await;
            return Ok(None);
        }
    }
    let _ = adapter.stop_scan().await;
    if *cancel_rx.borrow() {
        return Ok(None);
    }

    let peripherals = adapter
        .peripherals()
        .await
        .map_err(|e| format!("Failed to list discovered BLE peripherals: {e}"))?;

    let ftms_uuid = ble_uuid(UUID_SERVICE_FTMS);
    let mut best: Option<(i32, Peripheral, String)> = None;
    for p in peripherals {
        let Ok(Some(props)) = p.properties().await else { continue };
        let name = props.local_name.unwrap_or_default();
        let addr = props.address.to_string();
        let has_ftms = props.services.contains(&ftms_uuid);
        let matches_pref = !preferred.is_empty()
            && (name.to_ascii_lowercase().contains(preferred)
                || addr.to_ascii_lowercase().contains(preferred));
        if !has_ftms && !matches_pref {
            continue;
        }

        let rssi = props.rssi.unwrap_or(-100).clamp(-127, 0) as i32;
        let score = rssi + if matches_pref { 1000 } else { 0 } + if has_ftms { 200 } else { 0 };
        let label = if name.is_empty() { addr } else { name };
        cbs.log(0, &format!("Found FTMS bike candidate: '{label}' (RSSI={rssi})"));

        if best.as_ref().map_or(true, |(best_sc, _, _)| score > *best_sc) {
            best = Some((score, p, label));
        }
    }

    let (_, chosen, display_name) =
        best.ok_or_else(|| "No FTMS exercise bike found during BLE scan.".to_string())?;

    cbs.emit_state(
        STATE_CONNECTING,
        &display_name,
        &format!("Connecting to {display_name}..."),
    );
    chosen.connect().await.map_err(|e| format!("BLE connect failed: {e}"))?;

    let setup_res: Result<(Characteristic, Option<Characteristic>, _), String> = async {
        chosen
            .discover_services()
            .await
            .map_err(|e| format!("BLE GATT service discovery failed: {e}"))?;

        let mut ibd_char = None;
        let mut cp_char = None;
        for ch in chosen.characteristics() {
            if ch.service_uuid == ftms_uuid {
                match to_short_ble_uuid(ch.uuid) {
                    Some(UUID_CHAR_INDOOR_BIKE_DATA) => ibd_char = Some(ch),
                    Some(UUID_CHAR_CONTROL_POINT) => cp_char = Some(ch),
                    _ => {}
                }
            }
        }

        let ibd_char = ibd_char.ok_or_else(|| {
            "Connected device lacks FTMS Indoor Bike Data (0x1826 / 0x2AD2).".to_string()
        })?;
        let stream = chosen
            .notifications()
            .await
            .map_err(|e| format!("Failed to open BLE notification stream: {e}"))?;

        let active_cp = match cp_char {
            Some(cpc) if chosen.subscribe(&cpc).await.is_ok() => Some(cpc),
            Some(_) => {
                cbs.log(1, "Could not subscribe to FTMS Control Point (0x2AD9).");
                None
            }
            None => None,
        };

        chosen
            .subscribe(&ibd_char)
            .await
            .map_err(|e| format!("Failed to subscribe to FTMS 0x2AD2: {e}"))?;

        Ok((ibd_char, active_cp, stream))
    }
    .await;

    let (ibd_char, cp_char, mut stream) = match setup_res {
        Ok(v) => v,
        Err(e) => {
            let _ = chosen.disconnect().await;
            return Err(e);
        }
    };

    let (cp_tx, cp_rx) = mpsc::unbounded_channel::<ControlResponse>();
    let notify_task = tokio::spawn(async move {
        let mut merged = BtleplugBikeTelemetry::default();
        while let Some(item) = stream.next().await {
            match to_short_ble_uuid(item.uuid) {
                Some(UUID_CHAR_INDOOR_BIKE_DATA) => {
                    if merge_indoor_bike_packet(&item.value, &mut merged) {
                        if debug_logging {
                            cbs.log(
                                0,
                                &format!(
                                    "FTMS 0x2AD2: power={:.0}W cadence={:.1}rpm speed={:.2}km/h",
                                    merged.power_w, merged.cadence_rpm, merged.speed_kmh
                                ),
                            );
                        }
                        cbs.emit_telemetry(&merged);
                    }
                }
                Some(UUID_CHAR_CONTROL_POINT) => {
                    if let Ok(resp) = decode_control_response(&item.value) {
                        if debug_logging {
                            cbs.log(
                                0,
                                &format!(
                                    "FTMS 0x2AD9: op=0x{:02x} res=0x{:02x}",
                                    resp.request_opcode, resp.result_code
                                ),
                            );
                        }
                        let _ = cp_tx.send(resp);
                    }
                }
                _ => {}
            }
        }
    });

    Ok(Some(ConnectedBike {
        peripheral: chosen,
        display_name,
        ibd_char,
        cp_char,
        cp_rx,
        notify_task,
    }))
}

async fn run_session(
    manager_slot: Arc<Mutex<Option<Manager>>>,
    cbs: Callbacks,
    preferred: String,
    scan_timeout_ms: u32,
    debug_logging: bool,
    mut grade_rx: watch::Receiver<f32>,
    mut cancel_rx: watch::Receiver<bool>,
) {
    let mut bike = match scan_and_connect(
        &manager_slot,
        cbs,
        &preferred,
        scan_timeout_ms,
        debug_logging,
        &mut cancel_rx,
    )
    .await
    {
        Ok(Some(b)) => b,
        Ok(None) => return,
        Err(e) => {
            cbs.emit_state(STATE_ERROR, "", &e);
            return;
        }
    };

    cbs.emit_state(
        STATE_CONNECTED,
        &bike.display_name,
        &format!("Connected to {}", bike.display_name),
    );

    let mut sim_supported = bike.cp_char.is_some();
    let mut has_control = match bike.cp_char {
        Some(ref cpc) => {
            acquire_control(&bike.peripheral, cpc, &mut bike.cp_rx, &mut cancel_rx).await
        }
        None => false,
    };
    let mut last_sent_grade: f32 = 0.0;
    let mut last_send_instant: Option<Instant> = None;

    let mut health_tick = tokio::time::interval(Duration::from_millis(750));
    health_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
    let mut unexpected_disconnect = false;

    loop {
        let grade_changed = tokio::select! {
            _ = wait_cancelled(&mut cancel_rx) => break,
            _ = health_tick.tick() => {
                if !bike.peripheral.is_connected().await.unwrap_or(false) {
                    unexpected_disconnect = true;
                    break;
                }
                false
            }
            res = grade_rx.changed(), if sim_supported => {
                if res.is_err() {
                    break;
                }
                true
            }
        };
        if !grade_changed {
            continue;
        }

        let Some(ref cpc) = bike.cp_char else { continue };
        let mut target_grade = *grade_rx.borrow_and_update();
        let returned_flat = target_grade == 0.0 && last_sent_grade != 0.0;
        if !returned_flat && (target_grade - last_sent_grade).abs() < GRADE_SEND_STEP_PCT {
            continue;
        }

        if let Some(prev) = last_send_instant {
            let elapsed = prev.elapsed();
            if elapsed < MIN_GRADE_SEND_INTERVAL {
                tokio::select! {
                    _ = tokio::time::sleep(MIN_GRADE_SEND_INTERVAL - elapsed) => {}
                    _ = wait_cancelled(&mut cancel_rx) => break,
                }
                target_grade = *grade_rx.borrow_and_update();
            }
        }

        if !has_control
            && !acquire_control(&bike.peripheral, cpc, &mut bike.cp_rx, &mut cancel_rx).await
        {
            continue;
        }
        has_control = true;

        match send_cp_and_wait(
            &bike.peripheral,
            cpc,
            simulation_request(target_grade),
            Duration::from_millis(1500),
            &mut bike.cp_rx,
            &mut cancel_rx,
        )
        .await
        {
            Some(RESULT_SUCCESS) => {
                last_sent_grade = target_grade;
                last_send_instant = Some(Instant::now());
            }
            Some(RESULT_CONTROL_NOT_PERMITTED) => has_control = false,
            Some(RESULT_OP_CODE_NOT_SUPPORTED) => sim_supported = false,
            _ => {}
        }
    }

    bike.notify_task.abort();
    let _ = bike.notify_task.await;

    if unexpected_disconnect {
        cbs.emit_state(STATE_DISCONNECTED, &bike.display_name, "Bike disconnected.");
        return;
    }

    let _ = tokio::time::timeout(Duration::from_millis(1800), async {
        if bike.peripheral.is_connected().await.unwrap_or(false) {
            if let Some(ref cpc) = bike.cp_char {
                if has_control && sim_supported && last_sent_grade != 0.0 {
                    let _ = write_cp_packet(&bike.peripheral, cpc, simulation_request(0.0)).await;
                }
                let _ = bike.peripheral.unsubscribe(cpc).await;
            }
            let _ = bike.peripheral.unsubscribe(&bike.ibd_char).await;
            let _ = bike.peripheral.disconnect().await;
        }
    })
    .await;
}

struct ActiveSession {
    cancel_tx: watch::Sender<bool>,
    grade_tx: watch::Sender<f32>,
    task: JoinHandle<()>,
}

pub struct BtleplugBikeHandle {
    rt: Runtime,
    manager: Arc<Mutex<Option<Manager>>>,
    callbacks: Callbacks,
    session: Option<ActiveSession>,
}

impl BtleplugBikeHandle {
    fn disconnect_internal(&mut self) {
        if let Some(sess) = self.session.take() {
            let _ = sess.cancel_tx.send(true);
            let _ = self.rt.block_on(sess.task);
        }
    }
}

#[no_mangle]
pub extern "C" fn btleplug_ftms_create(
    on_telemetry: BtleplugTelemetryFn,
    on_state: BtleplugStateFn,
    on_log: BtleplugLogFn,
    userdata: *mut c_void,
) -> *mut BtleplugBikeHandle {
    let Ok(rt) = Builder::new_multi_thread()
        .worker_threads(1)
        .thread_name("stk-ble-ftms")
        .enable_all()
        .build()
    else {
        return ptr::null_mut();
    };

    Box::into_raw(Box::new(BtleplugBikeHandle {
        rt,
        manager: Arc::new(Mutex::new(None)),
        callbacks: Callbacks {
            on_telemetry,
            on_state,
            on_log,
            userdata: userdata as usize,
        },
        session: None,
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
pub unsafe extern "C" fn btleplug_ftms_set_grade(
    handle: *mut BtleplugBikeHandle,
    grade_pct: f32,
) {
    if !handle.is_null() && grade_pct.is_finite() {
        if let Some(ref sess) = (*handle).session {
            let prev = *sess.grade_tx.borrow();
            if (grade_pct - prev).abs() >= 0.05 || (grade_pct == 0.0 && prev != 0.0) {
                let _ = sess.grade_tx.send(grade_pct);
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn btleplug_ftms_connect_async(
    handle: *mut BtleplugBikeHandle,
    preferred_filter: *const c_char,
    scan_timeout_ms: u32,
    debug_logging: c_int,
) -> c_int {
    if handle.is_null() {
        return 0;
    }
    let h = &mut *handle;
    h.disconnect_internal();

    let preferred = if preferred_filter.is_null() {
        String::new()
    } else {
        CStr::from_ptr(preferred_filter).to_string_lossy().to_ascii_lowercase()
    };

    let (cancel_tx, cancel_rx) = watch::channel(false);
    let (grade_tx, grade_rx) = watch::channel(0.0_f32);
    let task = h.rt.spawn(run_session(
        Arc::clone(&h.manager),
        h.callbacks,
        preferred,
        scan_timeout_ms,
        debug_logging != 0,
        grade_rx,
        cancel_rx,
    ));

    h.session = Some(ActiveSession { cancel_tx, grade_tx, task });
    1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_and_merges_indoor_bike_packets() {
        let pkt = [0x64, 0x00, 0xB2, 0x0C, 0xAB, 0x00, 0x78, 0x00, 0xF0, 0x00];
        let mut tel = BtleplugBikeTelemetry::default();
        assert!(merge_indoor_bike_packet(&pkt, &mut tel));
        assert_eq!(tel.has_speed, 1);
        assert!((tel.speed_kmh - 32.50).abs() < 0.02);
        assert!((tel.cadence_rpm - 85.5).abs() < 0.01);
        assert!((tel.power_w - 240.0).abs() < 0.01);

        let split_pkt = [0x41, 0x02, 0xF4, 0x01, 0x9B];
        assert!(merge_indoor_bike_packet(&split_pkt, &mut tel));
        assert!((tel.speed_kmh - 32.50).abs() < 0.02);
        assert!((tel.power_w - 500.0).abs() < 0.01);
    }

    #[test]
    fn encodes_indoor_bike_simulation_via_ftms_crate() {
        let mut buf = [0u8; 11];
        let n = encode_control_request(
            simulation_request(5.0),
            ControlOptions::default(),
            &mut buf,
        )
        .unwrap();
        assert_eq!(&buf[..n], &[0x11, 0x00, 0x00, 0xF4, 0x01, 0x28, 0x33]);

        let n2 = encode_control_request(
            simulation_request(-2.5),
            ControlOptions::default(),
            &mut buf,
        )
        .unwrap();
        assert_eq!(&buf[..n2], &[0x11, 0x00, 0x00, 0x06, 0xFF, 0x28, 0x33]);
    }
}
