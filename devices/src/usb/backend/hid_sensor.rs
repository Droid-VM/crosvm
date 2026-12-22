// SPDX-License-Identifier: BSD-3-Clause

use std::sync::mpsc;
use std::sync::Arc;
use std::sync::RwLock;
use std::sync::Weak;
use std::thread;
use std::time::Duration;
use std::time::Instant;
use std::time::SystemTime;
use std::time::UNIX_EPOCH;

use base::AsRawDescriptor;
use base::RawDescriptor;
use sync::Mutex;
use usb_util::parse_usbfs_descriptors;
use usb_util::ConfigDescriptorTree;
use usb_util::DeviceDescriptorTree;
use usb_util::DeviceSpeed;
use usb_util::EndpointDirection;
use usb_util::EndpointType;
use usb_util::TransferBuffer;
use usb_util::TransferStatus;
use usb_util::UsbRequestSetup;
use zerocopy::FromBytes;
use zerocopy::IntoBytes;

use super::device::BackendDevice;
use super::device::DeviceState;
use super::error::Error;
use super::error::Result;
use super::transfer::BackendTransfer;
use super::transfer::BackendTransferHandle;
use super::transfer::BackendTransferType;
use super::transfer::ControlTransferState;
use super::virtual_transfer::VirtualTransfer;
use super::virtual_transfer::VirtualTransferHandle;
use crate::usb::backend::endpoint::ControlEndpointState;
use crate::usb::backend::endpoint::UsbEndpoint;
use crate::usb::xhci::xhci_backend_device::BackendType;
use crate::usb::xhci::xhci_backend_device::UsbDeviceAddress;
use crate::usb::xhci::xhci_backend_device::XhciBackendDevice;
use crate::utils::AsyncJobQueue;
use crate::utils::EventLoop;

const VENDOR_ID: u16 = 0x18d1;
const PRODUCT_ID: u16 = 0xd003;
const ENDPOINT: u8 = 0x81;
const ENGLISH_US: u16 = 0x0409;
const MANUFACTURER_INDEX: u8 = 1;
const PRODUCT_INDEX: u8 = 2;
const SERIAL_INDEX: u8 = 3;
const DEFAULT_INTERVAL_MS: u32 = 40;
const MIN_INTERVAL_MS: u32 = 20;
const MAX_INTERVAL_MS: u32 = 1000;
const ACCEL_INPUT_LENGTH: usize = 17;
const ORIENTATION_INPUT_LENGTH: usize = 12;
const INPUT_LENGTH: usize = ACCEL_INPUT_LENGTH;
const FEATURE_LENGTH: usize = 27;
// The Windows HID sensor selector enums start at one.
const SENSOR_READY: u8 = 2;
const SENSOR_NO_DATA: u8 = 4;
const EVENT_STATE_CHANGED: u8 = 2;
const EVENT_DATA_UPDATED: u8 = 4;
const EVENT_POLL_RESPONSE: u8 = 5;
const EVENT_CHANGE_SENSITIVITY: u8 = 6;
const FEATURE_INTERVAL: std::ops::Range<usize> = 5..9;
const FEATURE_MIN_INTERVAL: std::ops::Range<usize> = 9..13;
const FEATURE_SENSITIVITY: std::ops::Range<usize> = 15..17;
const FEATURE_MAXIMUM: std::ops::Range<usize> = 17..19;
const FEATURE_MINIMUM: std::ops::Range<usize> = 19..21;
const AXIS_SENSITIVITY: std::ops::Range<usize> = 21..27;

#[rustfmt::skip]
const INPUT_FIELDS: &[u8] = &[
    0x75, 8, 0x95, 1, 0x15, 1, 0x25, 7,
    // Sensor state: unknown, ready, unavailable, no data, initializing, denied, error.
    0x0a, 0x01, 0x02, 0xa1, 2, 0x0a, 0x00, 0x08, 0x0a, 0x01, 0x08, 0x0a, 0x02, 0x08, 0x0a, 0x03, 0x08,
    0x0a, 0x04, 0x08, 0x0a, 0x05, 0x08, 0x0a, 0x06, 0x08, 0x81, 0, 0xc0,
    // Sensor event: unknown, state changed, property changed, updated, poll, threshold.
    0x25, 6, 0x0a, 0x02, 0x02, 0xa1, 2,
    0x0a, 0x10, 0x08, 0x0a, 0x11, 0x08, 0x0a, 0x12, 0x08,
    0x0a, 0x13, 0x08, 0x0a, 0x14, 0x08, 0x0a, 0x15, 0x08, 0x81, 0, 0xc0,
];

#[rustfmt::skip]
const ACCEL_INPUT: &[u8] = &[
    0x16, 0x01, 0x80, 0x26, 0xff, 0x7f, 0x65, 0x1a, 0x55, 0x0d, 0x75, 16, 0x95, 1,
    0x0a, 0x53, 0x04, 0x81, 2, // X, signed milli-g
    0x0a, 0x54, 0x04, 0x81, 2, // Y, signed milli-g
    0x0a, 0x55, 0x04, 0x81, 2, // Z, signed milli-g
    0x65, 0, 0x55, 0,
];

#[rustfmt::skip]
// Simple Orientation Direction as a plain 0..3 value (numeric 0..3), not the
// data-field selector array: Windows' simple-orientation sensor reads the value,
// so a selector array decodes to a constant "not rotated".
const ORIENTATION_INPUT: &[u8] = &[
    0x15, 0, 0x25, 3, 0x75, 8, 0x95, 1,
    0x0a, 0x89, 0x04, 0x81, 0x02, // Simple Orientation Direction, 1 byte
];

#[rustfmt::skip]
const TIMESTAMP_INPUT: &[u8] = &[
    // UTC timestamp: two little-endian 32-bit words in 100 ns units since the Unix epoch.
    0x0a, 0x29, 0x05, 0x15, 0, 0x27, 0xff, 0xff, 0xff, 0xff, 0x75, 32, 0x95, 2,
    0x55, 9, 0x81, 2, 0x55, 0,
];

#[rustfmt::skip]
const FEATURE_FIELDS: &[u8] = &[
    0x75, 8, 0x95, 1, 0x15, 1, 0x25, 3,
    // Integrated, attached, or external.
    0x0a, 0x09, 0x03, 0xa1, 2,
    0x0a, 0x30, 0x08, 0x0a, 0x31, 0x08, 0x0a, 0x32, 0x08, 0xb1, 0, 0xc0,
    // No events, all events, threshold events, and their wake variants.
    0x25, 6, 0x0a, 0x16, 0x03, 0xa1, 2,
    0x0a, 0x40, 0x08, 0x0a, 0x41, 0x08, 0x0a, 0x42, 0x08,
    0x0a, 0x43, 0x08, 0x0a, 0x44, 0x08, 0x0a, 0x45, 0x08, 0xb1, 0, 0xc0,
    // Power and sensor state.
    0x0a, 0x19, 0x03, 0xa1, 2,
    0x0a, 0x50, 0x08, 0x0a, 0x51, 0x08, 0x0a, 0x52, 0x08,
    0x0a, 0x53, 0x08, 0x0a, 0x54, 0x08, 0x0a, 0x55, 0x08, 0xb1, 0, 0xc0,
    0x25, 7, 0x0a, 0x01, 0x02, 0xa1, 2, 0x0a, 0x00, 0x08, 0x0a, 0x01, 0x08, 0x0a, 0x02, 0x08, 0x0a, 0x03, 0x08,
    0x0a, 0x04, 0x08, 0x0a, 0x05, 0x08, 0x0a, 0x06, 0x08, 0xb1, 0, 0xc0,
    0x15, 0, 0x27, 0xff, 0xff, 0xff, 0xff, 0x75, 32, 0x65, 0x19,
    0x0a, 0x0e, 0x03, 0xb1, 2, // Report interval, milliseconds
    0x0a, 0x04, 0x03, 0xb1, 2, // Minimum report interval, milliseconds
    0x65, 0, 0x75, 8, 0x26, 0xff, 0,
    0x0a, 0x03, 0x03, 0xb1, 2, // Sensor status
    0x25, 1, 0x0a, 0x1e, 0x03, 0xb1, 2, // Is primary
];

#[rustfmt::skip]
const ACCEL_FEATURE: &[u8] = &[
    0x27, 0xff, 0xff, 0, 0, 0x65, 0x1a, 0x55, 0x0d, 0x75, 16,
    0x0a, 0x0f, 0x03, 0xb1, 2, // Absolute sensitivity, milli-g
    0x16, 0x01, 0x80, 0x26, 0xff, 0x7f,
    0x0a, 0x52, 0x24, 0xb1, 2, // Acceleration maximum
    0x0a, 0x52, 0x34, 0xb1, 2, // Acceleration minimum
    // Windows can request change sensitivity by axis, in addition to the sensor-wide value.
    0x15, 0, 0x27, 0xff, 0xff, 0, 0,
    0x0a, 0x53, 0x14, 0xb1, 2, // X
    0x0a, 0x54, 0x14, 0xb1, 2, // Y
    0x0a, 0x55, 0x14, 0xb1, 2, // Z
    0x65, 0, 0x55, 0, // HID globals persist across top-level collections.
];

const REPORT: &[&[u8]] = &[
    &[0x05, 0x20, 0x09, 0x73, 0xa1, 1, 0x85, 1], // 3D accelerometer, report 1
    INPUT_FIELDS,
    ACCEL_INPUT,
    TIMESTAMP_INPUT,
    FEATURE_FIELDS,
    ACCEL_FEATURE,
    &[0xc0, 0x05, 0x20, 0x09, 0x8f, 0xa1, 1, 0x85, 2], // Simple orientation, report 2
    INPUT_FIELDS,
    ORIENTATION_INPUT,
    TIMESTAMP_INPUT,
    FEATURE_FIELDS,
    &[0x95, 12, 0xb1, 3, 0xc0], // Pad to the same feature-report length.
];

fn hid_descriptor() -> [u8; 9] {
    let len = REPORT.iter().map(|part| part.len() as u16).sum::<u16>();
    let [lo, hi] = len.to_le_bytes();
    [9, 0x21, 0x11, 1, 0, 1, 0x22, lo, hi]
}

fn descriptors() -> Vec<u8> {
    let [vid_lo, vid_hi] = VENDOR_ID.to_le_bytes();
    let [pid_lo, pid_hi] = PRODUCT_ID.to_le_bytes();
    let mut data = vec![
        18,
        1,
        0,
        2,
        0,
        0,
        0,
        64,
        vid_lo,
        vid_hi,
        pid_lo,
        pid_hi,
        6,
        1,
        MANUFACTURER_INDEX,
        PRODUCT_INDEX,
        SERIAL_INDEX,
        1,
        9,
        2,
        34,
        0,
        1,
        1,
        0,
        0x80,
        25,
        9,
        4,
        0,
        0,
        1,
        3,
        0,
        0,
        0,
    ];
    data.extend(hid_descriptor());
    data.extend([7, 5, ENDPOINT, 3, 32, 0, 10]);
    data
}

fn string_descriptor(index: u8, language: u16) -> Option<Vec<u8>> {
    if index == 0 && language == 0 {
        let [lo, hi] = ENGLISH_US.to_le_bytes();
        return Some(vec![4, 3, lo, hi]);
    }
    if language != 0 && language != ENGLISH_US {
        return None;
    }

    // There is one virtual accelerometer per guest. This is its own stable
    // identifier, independent of the Android device's serial number.
    let text = match index {
        MANUFACTURER_INDEX => "DroidVM",
        PRODUCT_INDEX => "DroidVM HID Accelerometer",
        SERIAL_INDEX => "DROIDVMACCEL0001",
        _ => return None,
    };
    let mut descriptor = vec![0, 3];
    descriptor.extend(text.encode_utf16().flat_map(u16::to_le_bytes));
    descriptor[0] = u8::try_from(descriptor.len()).ok()?;
    Some(descriptor)
}

#[derive(Clone, Copy, Debug)]
enum ReportKind {
    Acceleration = 0,
    Orientation = 1,
}

impl ReportKind {
    const ALL: [Self; 2] = [Self::Acceleration, Self::Orientation];

    fn id(self) -> u8 {
        self as u8 + 1
    }
}

struct ReportSettings {
    interval: u32,
    sensitivity: u16,
    axis_sensitivity: [u16; 3],
    reporting: u8,
    power: u8,
    feature_read: bool,
    input_sent: bool,
    last_report: Instant,
    reported_status: Option<u8>,
    last_sample: Option<[i16; 3]>,
}

impl Default for ReportSettings {
    fn default() -> Self {
        Self {
            interval: DEFAULT_INTERVAL_MS,
            sensitivity: 20,
            axis_sensitivity: [20; 3],
            reporting: 2, // All events.
            power: 2,     // D0, full power.
            feature_read: false,
            input_sent: false,
            last_report: Instant::now(),
            reported_status: None,
            last_sample: None,
        }
    }
}

#[derive(Default)]
struct SensorState {
    reading: Option<[i16; 3]>,
    orientation: Option<u8>,
    platform_orientation: bool,
    sample_timestamp: u64,
    last_reading_at: Option<Instant>,
    settings: [ReportSettings; 2],
}

impl SensorState {
    fn set_reading(&mut self, reading: [i16; 3]) {
        if !self.platform_orientation && !self.has_fresh_reading() {
            self.orientation = None;
        }
        self.reading = Some(reading);
        self.last_reading_at = Some(Instant::now());
        self.sample_timestamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|elapsed| elapsed.as_secs() * 10_000_000 + u64::from(elapsed.subsec_nanos() / 100))
            .unwrap_or_default();
        if self.platform_orientation {
            return;
        }
        let [x, y, z] = reading;
        let [ax, ay, az] = reading.map(i16::unsigned_abs);
        // Retain the last direction near the boundaries to avoid rotation jitter.
        let direction = if az >= 660 && az.saturating_sub(ax.max(ay)) >= 100 {
            if z < 0 {
                4
            } else {
                5
            }
        } else if ax >= 660 && ax.saturating_sub(ay.max(az)) >= 100 {
            // The host's accelerometer is inverted relative to the panel, so the
            // direction is offset by 180 degrees: without this swap Windows rotates
            // the desktop upside down in both portrait and landscape.
            if x < 0 {
                3
            } else {
                1
            }
        } else if ay >= 660 && ay.saturating_sub(ax.max(az)) >= 100 {
            if y < 0 {
                2
            } else {
                0
            }
        } else {
            return;
        };
        self.orientation = Some(direction);
    }

    #[cfg(target_os = "android")]
    fn set_platform_orientation(&mut self, direction: u8) {
        self.orientation = Some(direction);
        self.platform_orientation = true;
    }

    fn has_fresh_reading(&self) -> bool {
        self.last_reading_at
            .is_some_and(|last| last.elapsed() < Duration::from_secs(2))
    }

    fn sample(&self, kind: ReportKind) -> Option<[i16; 3]> {
        if !self.has_fresh_reading() {
            return None;
        }
        match kind {
            ReportKind::Acceleration => self.reading,
            ReportKind::Orientation => self.orientation.map(|direction| [direction.into(), 0, 0]),
        }
    }

    fn sensor_status(&self, kind: ReportKind) -> u8 {
        if self.sample(kind).is_some() {
            SENSOR_READY
        } else {
            SENSOR_NO_DATA
        }
    }

    fn feature_report(&self, kind: ReportKind) -> [u8; FEATURE_LENGTH] {
        let settings = &self.settings[kind as usize];
        let mut report = [0; FEATURE_LENGTH];
        report[..5].copy_from_slice(&[
            kind.id(),
            1, // PC integrated.
            settings.reporting,
            settings.power,
            self.sensor_status(kind),
        ]);
        report[FEATURE_INTERVAL].copy_from_slice(&settings.interval.to_le_bytes());
        report[FEATURE_MIN_INTERVAL].copy_from_slice(&MIN_INTERVAL_MS.to_le_bytes());
        // Only the accelerometer is the primary sensor. Claiming it for the
        // simple-orientation collection too makes Windows drop the accelerometer
        // from the default-sensor list (GetDefault() comes back null).
        report[14] = u8::from(matches!(kind, ReportKind::Acceleration));
        if matches!(kind, ReportKind::Acceleration) {
            report[FEATURE_SENSITIVITY].copy_from_slice(&settings.sensitivity.to_le_bytes());
            report[FEATURE_MAXIMUM].copy_from_slice(&i16::MAX.to_le_bytes());
            report[FEATURE_MINIMUM].copy_from_slice(&(-i16::MAX).to_le_bytes());
            for (bytes, threshold) in report[AXIS_SENSITIVITY]
                .chunks_exact_mut(2)
                .zip(settings.axis_sensitivity)
            {
                bytes.copy_from_slice(&threshold.to_le_bytes());
            }
        }
        report
    }

    fn input_report(&self, kind: ReportKind, event: u8) -> ([u8; INPUT_LENGTH], usize) {
        let mut report = [0; INPUT_LENGTH];
        let status = self.sensor_status(kind);
        report[..3].copy_from_slice(&[kind.id(), status, event]);
        if status != SENSOR_READY {
            return (report, match kind {
                ReportKind::Acceleration => ACCEL_INPUT_LENGTH,
                ReportKind::Orientation => ORIENTATION_INPUT_LENGTH,
            });
        }
        match kind {
            ReportKind::Acceleration => {
                for (bytes, axis) in report[3..9]
                    .chunks_exact_mut(2)
                    .zip(self.reading.unwrap_or_default())
                {
                    bytes.copy_from_slice(&axis.to_le_bytes());
                }
                report[9..ACCEL_INPUT_LENGTH].copy_from_slice(&self.sample_timestamp.to_le_bytes());
                (report, ACCEL_INPUT_LENGTH)
            }
            ReportKind::Orientation => {
                // Windows expects NotRotated/Rotated90/Rotated180/Rotated270 here;
                // face-up/down carry no rotation, so they map to NotRotated.
                report[3] = self.orientation.filter(|&value| value <= 3).unwrap_or_default();
                report[4..ORIENTATION_INPUT_LENGTH]
                    .copy_from_slice(&self.sample_timestamp.to_le_bytes());
                (report, ORIENTATION_INPUT_LENGTH)
            }
        }
    }

    fn set_feature(&mut self, kind: ReportKind, data: &[u8]) -> bool {
        if data.len() != FEATURE_LENGTH
            || data[0] != kind.id()
            || !(1..=6).contains(&data[2])
            || !(1..=6).contains(&data[3])
        {
            return false;
        }
        let settings = &mut self.settings[kind as usize];
        if (settings.reporting, settings.power) != (data[2], data[3]) {
            base::info!(
                "usb HID sensor {kind:?}: accepted guest settings (reporting {}, power {})",
                data[2],
                data[3]
            );
            settings.last_sample = None;
            settings.reported_status = None;
        }
        settings.reporting = data[2];
        settings.power = data[3];
        settings.interval = u32::from_le_bytes(data[FEATURE_INTERVAL].try_into().unwrap())
            .clamp(MIN_INTERVAL_MS, MAX_INTERVAL_MS);
        if matches!(kind, ReportKind::Acceleration) {
            let sensitivity = u16::from_le_bytes(data[FEATURE_SENSITIVITY].try_into().unwrap());
            let mut axes = [0; 3];
            for (axis, bytes) in axes.iter_mut().zip(data[AXIS_SENSITIVITY].chunks_exact(2)) {
                *axis = u16::from_le_bytes(bytes.try_into().unwrap());
            }
            if sensitivity != settings.sensitivity && axes == settings.axis_sensitivity {
                axes.fill(sensitivity);
            }
            settings.sensitivity = sensitivity;
            settings.axis_sensitivity = axes;
        }
        true
    }

    fn next_report(&mut self, kind: ReportKind) -> Option<([u8; INPUT_LENGTH], usize)> {
        let sample = self.sample(kind);
        let status = if sample.is_some() { SENSOR_READY } else { SENSOR_NO_DATA };
        let settings = &mut self.settings[kind as usize];
        let wake_enabled = matches!(settings.reporting, 5 | 6);
        // The running guest can leave interrupts queued while the sensor is
        // logically in standby. Deliver enabled wake events through that queue.
        let can_report = match settings.power {
            2 | 3 => true,
            4 | 5 => wake_enabled,
            _ => false,
        };
        if !can_report
            || matches!(settings.reporting, 1 | 4)
            || settings.last_report.elapsed() < Duration::from_millis(settings.interval.into())
        {
            return None;
        }
        if settings.reported_status != Some(status) {
            settings.reported_status = Some(status);
            settings.last_sample = None;
            settings.last_report = Instant::now();
            base::info!("usb HID sensor {kind:?}: reporting sensor state {status}");
            return Some(self.input_report(kind, EVENT_STATE_CHANGED));
        }
        let sample = sample?;
        let threshold_only = matches!(settings.reporting, 3 | 6);
        let threshold = match kind {
            ReportKind::Acceleration => settings.axis_sensitivity,
            ReportKind::Orientation => [1; 3],
        };
        let changed = settings.last_sample.map_or(true, |previous| {
            sample
                .into_iter()
                .zip(previous)
                .zip(threshold)
                .any(|((now, old), threshold)| now.abs_diff(old) >= threshold)
        });
        if threshold_only && !changed {
            return None;
        }
        if matches!(kind, ReportKind::Orientation) && changed {
            base::info!("usb HID sensor Orientation: reporting direction {}", sample[0]);
        }
        settings.last_sample = Some(sample);
        settings.last_report = Instant::now();
        if !settings.input_sent {
            settings.input_sent = true;
            base::info!("usb HID sensor {kind:?}: sending first input report");
        }
        let event = if threshold_only {
            EVENT_CHANGE_SENSITIVITY
        } else {
            EVENT_DATA_UPDATED
        };
        Some(self.input_report(kind, event))
    }
}

type Pending = Arc<Mutex<Option<VirtualTransfer>>>;

pub struct HidSensor {
    state: Arc<RwLock<DeviceState>>,
    control: Arc<RwLock<ControlTransferState>>,
    sensor: Arc<Mutex<SensorState>>,
    interrupts: mpsc::SyncSender<Pending>,
    configuration: u8,
}

impl HidSensor {
    pub fn new(state: DeviceState) -> std::io::Result<Self> {
        let sensor = Arc::new(Mutex::new(SensorState::default()));
        host::start(sensor.clone())?;
        let (interrupts, pending) = mpsc::sync_channel(32);
        let queue = state.job_queue.clone();
        let report_state = Arc::downgrade(&sensor);
        thread::Builder::new()
            .name("hid_accel_usb".to_owned())
            .spawn(move || {
                serve_interrupts(pending, &report_state, &queue);
            })?;
        Ok(Self {
            state: Arc::new(RwLock::new(state)),
            control: Arc::new(RwLock::new(ControlTransferState {
                ctl_ep_state: ControlEndpointState::SetupStage,
                control_request_setup: UsbRequestSetup::new(0, 0, 0, 0, 0),
                executed: false,
            })),
            sensor,
            interrupts,
            configuration: 0,
        })
    }

    fn handle_control(
        transfer: &mut VirtualTransfer,
        sensor: &Mutex<SensorState>,
        configuration: u8,
    ) {
        let TransferBuffer::Vector(buffer) = &transfer.buffer else {
            transfer.set_status(TransferStatus::Stalled);
            return;
        };
        let Ok((setup, payload)) = UsbRequestSetup::read_from_prefix(buffer) else {
            transfer.set_status(TransferStatus::Stalled);
            return;
        };
        let index = setup.index;
        let value = setup.value;
        let length = setup.length as usize;
        let response = match (setup.request_type, setup.request, value, index) {
            (0x80, 6, 0x0100, 0) => descriptors()[..18].to_vec(),
            (0x80, 6, 0x0300..=0x03ff, _) => {
                let Some(descriptor) = string_descriptor(value as u8, index) else {
                    transfer.set_status(TransferStatus::Stalled);
                    return;
                };
                descriptor
            }
            (0x81, 6, 0x2100, 0) => hid_descriptor().to_vec(),
            (0x81, 6, 0x2200, 0) => REPORT.concat(),
            (0x80..=0x82, 0, 0, _) => vec![0, 0],
            (0x80, 8, 0, 0) => vec![configuration],
            (0x81, 10, 0, 0) => vec![0],
            (0xa1, 1, 0x0101..=0x0102, 0) => {
                let kind = ReportKind::ALL[(value as u8 - 1) as usize];
                let (packet, len) = sensor.lock().input_report(kind, EVENT_POLL_RESPONSE);
                packet[..len].to_vec()
            }
            (0xa1, 1, 0x0301..=0x0302, 0) => {
                let kind = ReportKind::ALL[(value as u8 - 1) as usize];
                let mut sensor = sensor.lock();
                let settings = &mut sensor.settings[kind as usize];
                if !settings.feature_read {
                    settings.feature_read = true;
                    base::info!("usb HID sensor {kind:?}: guest requested the feature report");
                }
                sensor.feature_report(kind).to_vec()
            }
            (0x21, 9, 0x0301..=0x0302, 0) => {
                let kind = ReportKind::ALL[(value as u8 - 1) as usize];
                if length == payload.len() && sensor.lock().set_feature(kind, payload) {
                    // A successful control OUT consumes the entire data stage.
                    transfer.actual_length = length;
                } else {
                    base::warn!(
                        "usb HID sensor {kind:?}: rejected guest settings (length {length}, ID {:?}, reporting {:?}, power {:?})",
                        payload.first(), payload.get(2), payload.get(3)
                    );
                    transfer.set_status(TransferStatus::Stalled);
                }
                return;
            }
            (0x21, 10, _, 0) => vec![], // SET_IDLE applies only to the optional HID idle rate.
            _ => {
                transfer.set_status(TransferStatus::Stalled);
                return;
            }
        };
        let len = response.len().min(length);
        let mut result = setup.as_bytes().to_vec();
        result.extend_from_slice(&response[..len]);
        transfer.buffer = TransferBuffer::Vector(result);
        transfer.actual_length = len;
    }
}

fn serve_interrupts(
    pending: mpsc::Receiver<Pending>,
    sensor: &Weak<Mutex<SensorState>>,
    queue: &AsyncJobQueue,
) {
    let mut next_kind = 0;
    while let Ok(item) = pending.recv() {
        let packet = loop {
            if item
                .lock()
                .as_ref()
                .is_some_and(|transfer| transfer.status() == TransferStatus::Cancelled)
            {
                break None;
            }
            let Some(state) = sensor.upgrade() else {
                return;
            };
            let mut state = state.lock();
            if let Some(packet) = state.next_report(ReportKind::ALL[next_kind]) {
                next_kind ^= 1;
                break Some(packet);
            }
            if let Some(packet) = state.next_report(ReportKind::ALL[next_kind ^ 1]) {
                break Some(packet);
            }
            drop(state);
            thread::sleep(Duration::from_millis(10));
        };
        if let Err(error) = queue.queue_job(move || {
            let transfer = item.lock().take();
            if let Some(mut transfer) = transfer {
                if transfer.status() != TransferStatus::Cancelled {
                    if let (Some((packet, packet_len)), TransferBuffer::Vector(buffer)) =
                        (packet, &mut transfer.buffer)
                    {
                        let len = buffer.len().min(packet_len);
                        buffer[..len].copy_from_slice(&packet[..len]);
                        transfer.actual_length = len;
                    }
                }
                transfer.complete_transfer();
            }
        }) {
            base::warn!("USB accelerometer completion queue closed: {error}");
            return;
        }
    }
}

impl AsRawDescriptor for HidSensor {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        -1
    }
}

impl BackendDevice for HidSensor {
    fn submit_backend_transfer(
        &mut self,
        transfer: BackendTransferType,
    ) -> Result<BackendTransferHandle> {
        let BackendTransferType::VirtualDevice(transfer) = transfer else {
            return Err(Error::MalformedBackendTransfer);
        };
        let endpoint = transfer.endpoint;
        let item = Arc::new(Mutex::new(Some(transfer)));
        let handle = VirtualTransferHandle {
            weak_transfer: Arc::downgrade(&item),
        };
        if endpoint == 0 {
            let sensor = self.sensor.clone();
            let configuration = self.configuration;
            self.state
                .read()
                .unwrap()
                .job_queue
                .queue_job(move || {
                    let transfer = item.lock().take();
                    if let Some(mut transfer) = transfer {
                        if transfer.status() != TransferStatus::Cancelled {
                            Self::handle_control(&mut transfer, &sensor, configuration);
                        }
                        transfer.complete_transfer();
                    }
                })
                .map_err(Error::QueueAsyncJob)?;
        } else {
            self.interrupts
                .try_send(item)
                .map_err(|_| Error::BadBackendProviderState)?;
        }
        Ok(BackendTransferHandle::new(handle))
    }

    fn detach_event_handler(&self, _event_loop: &Arc<EventLoop>) -> Result<()> {
        Ok(())
    }

    fn request_transfer_buffer(&mut self, size: usize) -> TransferBuffer {
        TransferBuffer::Vector(vec![0; size])
    }

    fn build_bulk_transfer(
        &mut self,
        _ep: u8,
        _buffer: TransferBuffer,
        _stream: Option<u16>,
    ) -> Result<BackendTransferType> {
        Err(Error::MalformedBackendTransfer)
    }

    fn build_interrupt_transfer(
        &mut self,
        ep: u8,
        buffer: TransferBuffer,
    ) -> Result<BackendTransferType> {
        if ep != ENDPOINT {
            return Err(Error::MalformedBackendTransfer);
        }
        Ok(BackendTransferType::VirtualDevice(VirtualTransfer::new(
            ep, buffer,
        )))
    }

    fn build_isochronous_transfer(
        &mut self,
        _ep: u8,
        _buffer: TransferBuffer,
        _packet_lengths: &[u32],
    ) -> Result<BackendTransferType> {
        Err(Error::MalformedBackendTransfer)
    }

    fn get_control_transfer_state(&mut self) -> Arc<RwLock<ControlTransferState>> {
        self.control.clone()
    }
    fn get_device_state(&mut self) -> Arc<RwLock<DeviceState>> {
        self.state.clone()
    }

    fn get_active_config_descriptor(&mut self) -> Result<ConfigDescriptorTree> {
        self.get_config_descriptor(1)
    }

    fn get_config_descriptor(&mut self, config: u8) -> Result<ConfigDescriptorTree> {
        self.get_device_descriptor_tree()?
            .get_config_descriptor(config)
            .cloned()
            .ok_or(Error::GetConfigDescriptor(usb_util::Error::DescriptorParse))
    }

    fn get_config_descriptor_by_index(&mut self, index: u8) -> Result<ConfigDescriptorTree> {
        self.get_device_descriptor_tree()?
            .get_config_descriptor_by_index(index)
            .cloned()
            .ok_or(Error::GetConfigDescriptor(usb_util::Error::DescriptorParse))
    }

    fn get_device_descriptor_tree(&mut self) -> Result<DeviceDescriptorTree> {
        parse_usbfs_descriptors(&descriptors()).map_err(Error::GetDeviceDescriptor)
    }

    fn get_active_configuration(&mut self) -> Result<u8> {
        Ok(self.configuration)
    }

    fn set_active_configuration(&mut self, config: u8) -> Result<()> {
        if config > 1 {
            return Err(Error::BadBackendProviderState);
        }
        self.configuration = config;
        Ok(())
    }

    fn clear_feature(&mut self, _value: u16, _index: u16) -> Result<TransferStatus> {
        Ok(TransferStatus::Completed)
    }

    fn create_endpoints(&mut self, _config: &ConfigDescriptorTree) -> Result<()> {
        let mut state = self.state.write().unwrap();
        state.endpoints = vec![UsbEndpoint::new(
            state.fail_handle.clone(),
            state.job_queue.clone(),
            ENDPOINT & 0x0f,
            EndpointDirection::DeviceToHost,
            EndpointType::Interrupt,
        )];
        Ok(())
    }
}

impl XhciBackendDevice for HidSensor {
    fn get_backend_type(&self) -> BackendType {
        BackendType::Usb2
    }
    fn get_vid(&self) -> u16 {
        VENDOR_ID
    }
    fn get_pid(&self) -> u16 {
        PRODUCT_ID
    }
    fn set_address(&mut self, _address: UsbDeviceAddress) {}
    fn reset(&mut self) -> Result<()> {
        self.configuration = 0;
        let mut state = self.sensor.lock();
        state.settings = Default::default();
        Ok(())
    }
    fn get_speed(&self) -> Option<DeviceSpeed> {
        Some(DeviceSpeed::Full)
    }
    fn alloc_streams(&self, _ep: u8, _num_streams: u16) -> Result<()> {
        Ok(())
    }
    fn free_streams(&self, _ep: u8) -> Result<()> {
        Ok(())
    }
    fn stop(&mut self) {}
}

#[cfg(target_os = "android")]
#[path = "hid_sensor_android.rs"]
mod host;

#[cfg(not(target_os = "android"))]
mod host {
    pub(super) fn start(_: std::sync::Arc<sync::Mutex<super::SensorState>>) -> std::io::Result<()> {
        Err(std::io::Error::new(
            std::io::ErrorKind::Unsupported,
            "Android accelerometer unavailable",
        ))
    }
}
