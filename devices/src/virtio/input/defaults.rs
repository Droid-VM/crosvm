// Copyright 2019 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

use std::collections::BTreeMap;

use base::warn;
use linux_input_sys::constants::*;

use super::virtio_input_absinfo;
use super::virtio_input_bitmap;
use super::virtio_input_device_ids;
use super::VirtioInputConfig;

/// Instantiates a VirtioInputConfig object with the default configuration for a trackpad. It
/// supports touch, left button and right button events, as well as X and Y axis.
pub fn new_trackpad_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Trackpad {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-trackpad-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_trackpad_events(),
        default_trackpad_absinfo(width, height),
    )
}

pub fn new_multitouch_trackpad_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Multi-touch Trackpad {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-multi-touch-trackpad-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_POINTER, INPUT_PROP_BUTTONPAD]),
        default_multitouchpad_events(),
        default_multitouchpad_absinfo(width, height, 10, 65536),
    )
}

/// The most fingers a multi-finger trackpad reports: evdev counts them up to BTN_TOOL_QUINTTAP, and
/// a Windows Precision Touchpad reports at most five as well.
pub const TRACKPAD_MAX_CONTACTS: u32 = 5;
/// The top of a multi-finger trackpad's contact size axes. A fraction of the most the host's panel
/// reports rather than a length: phone panels report contact size in units of their own, which
/// Android does not calibrate, so there is no millimetre to give.
pub const TRACKPAD_TOUCH_SIZE_MAX: u32 = 255;

/// A multi-finger trackpad's haptic feedback (`haptics`), which the guest sends the device through
/// the status queue and the device hands to the socket: EV_FF, the code a waveform of the HID
/// Haptics page (0x0e) a haptic touchpad plays -- the low byte of its usage, 0x1003 Click being 0x03
/// -- and the value its intensity in percent (bits 0-7; 0 for the host's own), how many times more
/// to play it (bits 8-15) and the milliseconds from one start to the next (bits 16-31). A
/// continuous waveform plays until a stop. None of the guests' own drivers read EV_FF on a
/// trackpad: this is for the ones written for it (a Windows Precision Touchpad's haptics, the
/// actuator of a macOS guest's Magic Trackpad).
pub const TRACKPAD_HAPTIC_STOP: u16 = 0x02;
pub const TRACKPAD_HAPTIC_CLICK: u16 = 0x03;
pub const TRACKPAD_HAPTIC_BUZZ: u16 = 0x04;
pub const TRACKPAD_HAPTIC_RUMBLE: u16 = 0x05;
pub const TRACKPAD_HAPTIC_PRESS: u16 = 0x06;
pub const TRACKPAD_HAPTIC_RELEASE: u16 = 0x07;

/// Instantiates a VirtioInputConfig object for a multi-finger trackpad, as evdev describes a
/// touchpad (Linux's hid-multitouch and libinput's): INPUT_PROP_POINTER and no buttons, so a click
/// is the guest's (a tap) -- the surface it stands for is a phone's screen, which cannot be pressed.
/// One MT slot per finger, BTN_TOUCH and BTN_TOOL_FINGER.. for the number of fingers down,
/// ABS_MT_POSITION_X/Y and ABS_X/Y at `res` units per millimetre, ABS_MT_TOOL_TYPE to mark a palm,
/// ABS_MT_TOUCH_MAJOR/MINOR only when `touch_size` says the host has them, MSC_TIMESTAMP for
/// when the host sampled each frame (they arrive batched), and with `haptics` the EV_FF waveforms
/// of its haptic feedback (TRACKPAD_HAPTIC_*).
#[allow(clippy::too_many_arguments)]
pub fn new_multi_finger_trackpad_config(
    idx: u32,
    width: u32,
    height: u32,
    res: u32,
    contacts: u32,
    touch_size: bool,
    haptics: bool,
    name: Option<&str>,
) -> VirtioInputConfig {
    let contacts = contacts.clamp(1, TRACKPAD_MAX_CONTACTS);
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Trackpad {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-trackpad-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_POINTER]),
        multi_finger_trackpad_events(contacts, touch_size, haptics),
        multi_finger_trackpad_absinfo(width, height, res, contacts, touch_size),
    )
}

fn multi_finger_trackpad_events(
    contacts: u32,
    touch_size: bool,
    haptics: bool,
) -> BTreeMap<u16, virtio_input_bitmap> {
    let tools = [
        BTN_TOOL_FINGER,
        BTN_TOOL_DOUBLETAP,
        BTN_TOOL_TRIPLETAP,
        BTN_TOOL_QUADTAP,
        BTN_TOOL_QUINTTAP,
    ];
    let mut keys = vec![BTN_TOUCH];
    keys.extend_from_slice(&tools[..contacts as usize]);
    let mut axes = vec![
        ABS_X,
        ABS_Y,
        ABS_MT_SLOT,
        ABS_MT_TRACKING_ID,
        ABS_MT_POSITION_X,
        ABS_MT_POSITION_Y,
        ABS_MT_TOOL_TYPE,
    ];
    if touch_size {
        axes.extend_from_slice(&[ABS_MT_TOUCH_MAJOR, ABS_MT_TOUCH_MINOR]);
    }
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(EV_KEY, virtio_input_bitmap::from_bits(&keys));
    supported_events.insert(EV_ABS, virtio_input_bitmap::from_bits(&axes));
    supported_events.insert(EV_MSC, virtio_input_bitmap::from_bits(&[MSC_TIMESTAMP]));
    if haptics {
        supported_events.insert(
            EV_FF,
            virtio_input_bitmap::from_bits(&[
                TRACKPAD_HAPTIC_STOP,
                TRACKPAD_HAPTIC_CLICK,
                TRACKPAD_HAPTIC_BUZZ,
                TRACKPAD_HAPTIC_RUMBLE,
                TRACKPAD_HAPTIC_PRESS,
                TRACKPAD_HAPTIC_RELEASE,
            ]),
        );
    }
    supported_events
}

fn multi_finger_trackpad_absinfo(
    width: u32,
    height: u32,
    res: u32,
    contacts: u32,
    touch_size: bool,
) -> BTreeMap<u16, virtio_input_absinfo> {
    let x = virtio_input_absinfo::new(0, width, 0, 0).with_res(res);
    let y = virtio_input_absinfo::new(0, height, 0, 0).with_res(res);
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    absinfo.insert(ABS_X, x);
    absinfo.insert(ABS_Y, y);
    absinfo.insert(
        ABS_MT_SLOT,
        virtio_input_absinfo::new(0, contacts - 1, 0, 0),
    );
    absinfo.insert(
        ABS_MT_TRACKING_ID,
        virtio_input_absinfo::new(0, 65535, 0, 0),
    );
    absinfo.insert(ABS_MT_POSITION_X, x);
    absinfo.insert(ABS_MT_POSITION_Y, y);
    // MT_TOOL_FINGER (0) up to MT_TOOL_PALM (2).
    absinfo.insert(ABS_MT_TOOL_TYPE, virtio_input_absinfo::new(0, 2, 0, 0));
    if touch_size {
        let size = virtio_input_absinfo::new(0, TRACKPAD_TOUCH_SIZE_MAX, 0, 0);
        absinfo.insert(ABS_MT_TOUCH_MAJOR, size);
        absinfo.insert(ABS_MT_TOUCH_MINOR, size);
    }
    absinfo
}

/// Instantiates a VirtioInputConfig object with the default configuration for a mouse.
/// It supports left, right and middle buttons, as wel as X, Y and wheel relative axes.
pub fn new_mouse_config(idx: u32, name: Option<&str>) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Mouse {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-mouse-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_mouse_events(),
        BTreeMap::new(),
    )
}

/// Instantiates a VirtioInputConfig object for an absolute-pointing mouse (the qemu usb-tablet
/// profile): ABS_X/ABS_Y positioning plus mouse buttons and a scroll wheel. Remote displays
/// (VNC) need absolute coordinates so the client cursor maps 1:1 onto the guest with no drift,
/// while the button/wheel set keeps full mouse semantics (hover, right-click, scroll).
///
/// `name` overrides the generated device name, exactly as it does for the touchscreen configs.
/// An absolute pointer's coordinates only mean anything against one output's geometry, and evdev
/// has no field saying which output that is -- every guest maps such a device to an output by its
/// name, so a caller creating one per output has to be able to say which one this is.
pub fn new_absolute_mouse_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Absolute Mouse {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-abs-mouse-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_absolute_mouse_events(),
        default_trackpad_absinfo(width, height),
    )
}

/// Instantiates a VirtioInputConfig object with the default configuration for a keyboard.
/// It supports every key code Linux defines for a keyboard (see `default_keyboard_events`) and
/// the CAPSLOCK, NUMLOCK and SCROLLLOCK leds.
pub fn new_keyboard_config(idx: u32, name: Option<&str>) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Keyboard {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-keyboard-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_keyboard_events(),
        BTreeMap::new(),
    )
}

/// Instantiates a VirtioInputConfig object with the default configuration for a collection of
/// switches.
pub fn new_switches_config(idx: u32) -> VirtioInputConfig {
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        format!("Crosvm Virtio Switches {idx}"),
        format!("virtio-switches-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_switch_events(),
        BTreeMap::new(),
    )
}

/// FF_RUMBLE from <linux/input.h>: the one effect a vibrator offers.
pub const FF_RUMBLE: u16 = 0x50;
/// The vibrator's ids (BUS_VIRTUAL and DroidVM's), by which a guest driver finds it: Linux's
/// virtio-input gives a device no force feedback of its own, so a guest that offers rumble on the
/// vibrator's behalf has nothing but the ids to know it by.
pub const VIBRATOR_BUSTYPE: u16 = 0x06;
pub const VIBRATOR_VENDOR: u16 = 0x4456;
pub const VIBRATOR_PRODUCT: u16 = 0x0001;

/// Instantiates a VirtioInputConfig object with the default configuration for a vibrator: a device
/// that only listens, declaring EV_FF with FF_RUMBLE. The guest drives it through the status queue,
/// one event per change: EV_FF, code FF_RUMBLE, value the strong magnitude in the high 16 bits and
/// the weak in the low (0..0xffff each, as an ff_rumble_effect has them; both 0 stops). The guest
/// times its effects itself (Linux's memless force feedback does), so the host only follows the
/// magnitude it is told. Everything the guest sends goes to the device's socket.
pub fn new_vibrator_config(idx: u32, name: Option<&str>) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Vibrator {idx}"));
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(EV_FF, virtio_input_bitmap::from_bits(&[FF_RUMBLE]));
    VirtioInputConfig::new(
        // new() takes the product before the vendor.
        virtio_input_device_ids::new(VIBRATOR_BUSTYPE, VIBRATOR_PRODUCT, VIBRATOR_VENDOR, 1),
        name,
        format!("virtio-vibrator-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        supported_events,
        BTreeMap::new(),
    )
}

/// Instantiates a VirtioInputConfig object with the default configuration for a collection of
/// rotary.
pub fn new_rotary_config(idx: u32) -> VirtioInputConfig {
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        format!("Crosvm Virtio Rotary {idx}"),
        format!("virtio-rotary-{idx}"),
        virtio_input_bitmap::new([0u8; 128]),
        default_rotary_events(),
        BTreeMap::new(),
    )
}

/// Units per g of the motion sensors' acceleration axes, and their bound (16 g).
pub const MOTION_ACCEL_PER_G: i32 = 256;
pub const MOTION_ACCEL_MAX: i32 = 16 * MOTION_ACCEL_PER_G;
/// Units per degree per second of the motion sensors' angular velocity axes, and their bound
/// (about 2048 degrees per second).
pub const MOTION_GYRO_PER_DEG_S: i32 = 16;
pub const MOTION_GYRO_MAX: i32 = 32767;

/// The magnetometer's axes on a motion-sensor device that has one: the magnetic field on the
/// first three hat axes (ABS_HAT0X, ABS_HAT0Y, ABS_HAT1X: evdev has no codes for a magnetic field,
/// and a hat is something no accelerometer has) in units per microtesla, and on the fourth
/// (ABS_HAT1Y) the heading: the angle from magnetic north to the device's Y axis, clockwise seen
/// from above, tilt-compensated with the acceleration (what Android's getOrientation calls the
/// azimuth), in hundredths of a degree. What an HID Compass 3D sensor reports, field and heading.
pub const MOTION_MAGN_FIRST_AXIS: u16 = ABS_HAT0X;
pub const MOTION_HEADING_AXIS: u16 = ABS_HAT1Y;
pub const MOTION_MAGN_PER_UT: i32 = 16;
pub const MOTION_MAGN_MAX: i32 = 32767;
pub const MOTION_HEADING_PER_DEG: i32 = 100;
pub const MOTION_HEADING_MAX: i32 = 360 * MOTION_HEADING_PER_DEG - 1;

/// Instantiates a VirtioInputConfig object with the default configuration for motion sensors, as
/// evdev describes them: one device marked INPUT_PROP_ACCELEROMETER with the acceleration on
/// ABS_X/Y/Z, the angular velocity on ABS_RX/RY/RZ and MSC_TIMESTAMP, in the frame of the device's
/// screen (X right, Y up, Z out of it). The acceleration is the gravity vector, as Linux desktops
/// read it (iio-sensor-proxy: Y negative is "normal", X positive "left-up", 1 g about 256): upright
/// and at rest, Y reads -1 g. The angular velocity is counter-clockwise positive about each axis.
/// The same as devices/tests/data/input/example_custom_motion_sensor_config.json.
///
/// With `magnetometer`, also the magnetic field and heading (MOTION_MAGN_FIRST_AXIS,
/// MOTION_HEADING_AXIS), in the same frame.
pub fn new_motion_config(idx: u32, name: Option<&str>, magnetometer: bool) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Motion Sensors {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-motion-sensors-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_ACCELEROMETER]),
        default_motion_events(magnetometer),
        default_motion_absinfo(magnetometer),
    )
}

fn default_motion_events(magnetometer: bool) -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    let mut axes = vec![ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ];
    if magnetometer {
        axes.extend([
            MOTION_MAGN_FIRST_AXIS,
            MOTION_MAGN_FIRST_AXIS + 1,
            MOTION_MAGN_FIRST_AXIS + 2,
            MOTION_HEADING_AXIS,
        ]);
    }
    supported_events.insert(EV_ABS, virtio_input_bitmap::from_bits(&axes));
    supported_events.insert(EV_MSC, virtio_input_bitmap::from_bits(&[MSC_TIMESTAMP]));
    supported_events
}

fn default_motion_absinfo(magnetometer: bool) -> BTreeMap<u16, virtio_input_absinfo> {
    let accel = virtio_input_absinfo::new(-MOTION_ACCEL_MAX as u32, MOTION_ACCEL_MAX as u32, 0, 0)
        .with_res(MOTION_ACCEL_PER_G as u32);
    let gyro =
        virtio_input_absinfo::new(-(MOTION_GYRO_MAX + 1) as u32, MOTION_GYRO_MAX as u32, 0, 0)
            .with_res(MOTION_GYRO_PER_DEG_S as u32);
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    for axis in [ABS_X, ABS_Y, ABS_Z] {
        absinfo.insert(axis, accel);
    }
    for axis in [ABS_RX, ABS_RY, ABS_RZ] {
        absinfo.insert(axis, gyro);
    }
    if magnetometer {
        let magn =
            virtio_input_absinfo::new(-(MOTION_MAGN_MAX + 1) as u32, MOTION_MAGN_MAX as u32, 0, 0)
                .with_res(MOTION_MAGN_PER_UT as u32);
        for axis in MOTION_MAGN_FIRST_AXIS..MOTION_MAGN_FIRST_AXIS + 3 {
            absinfo.insert(axis, magn);
        }
        absinfo.insert(
            MOTION_HEADING_AXIS,
            virtio_input_absinfo::new(0, MOTION_HEADING_MAX as u32, 0, 0)
                .with_res(MOTION_HEADING_PER_DEG as u32),
        );
    }
    absinfo
}

/// The pen's pressure range (12 bits, as most pen digitizers report it), its distance range above
/// the surface, and its tilt bound in degrees with the resolution evdev wants for tilt: units per
/// radian (180 / pi rounded, so one unit is one degree).
pub const STYLUS_PRESSURE_MAX: u32 = 4095;
pub const STYLUS_DISTANCE_MAX: u32 = 255;
pub const STYLUS_TILT_MAX: i32 = 90;
pub const STYLUS_TILT_PER_RADIAN: u32 = 57;
/// Units per millimetre of the pen's position. Its real size is not known; this is a screen of 160
/// dots per inch. libinput ignores a pen without it ("missing tablet capabilities: resolution").
pub const STYLUS_POSITION_PER_MM: u32 = 6;

/// Instantiates a VirtioInputConfig object with the default configuration for a pen over one
/// output, as evdev describes a pen tablet (Linux's wacom and hid-multitouch pens, libinput's
/// tablet tool): INPUT_PROP_DIRECT; BTN_TOOL_PEN or BTN_TOOL_RUBBER held while that end is in
/// range, BTN_TOUCH while it touches, BTN_STYLUS and BTN_STYLUS2 for the barrel buttons; ABS_X/Y,
/// ABS_PRESSURE, ABS_DISTANCE and ABS_TILT_X/Y (degrees from the normal, positive towards +X and
/// +Y).
pub fn new_stylus_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Stylus {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-stylus-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_DIRECT]),
        default_stylus_events(),
        default_stylus_absinfo(width, height),
    )
}

fn default_stylus_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_KEY,
        virtio_input_bitmap::from_bits(&[
            BTN_TOOL_PEN,
            BTN_TOOL_RUBBER,
            BTN_TOUCH,
            BTN_STYLUS,
            BTN_STYLUS2,
        ]),
    );
    supported_events.insert(
        EV_ABS,
        virtio_input_bitmap::from_bits(&[
            ABS_X,
            ABS_Y,
            ABS_PRESSURE,
            ABS_DISTANCE,
            ABS_TILT_X,
            ABS_TILT_Y,
        ]),
    );
    supported_events
}

fn default_stylus_absinfo(width: u32, height: u32) -> BTreeMap<u16, virtio_input_absinfo> {
    let tilt = virtio_input_absinfo::new(-STYLUS_TILT_MAX as u32, STYLUS_TILT_MAX as u32, 0, 0)
        .with_res(STYLUS_TILT_PER_RADIAN);
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    let position =
        |max| virtio_input_absinfo::new(0, max, 0, 0).with_res(STYLUS_POSITION_PER_MM);
    absinfo.insert(ABS_X, position(width));
    absinfo.insert(ABS_Y, position(height));
    absinfo.insert(
        ABS_PRESSURE,
        virtio_input_absinfo::new(0, STYLUS_PRESSURE_MAX, 0, 0),
    );
    absinfo.insert(
        ABS_DISTANCE,
        virtio_input_absinfo::new(0, STYLUS_DISTANCE_MAX, 0, 0),
    );
    absinfo.insert(ABS_TILT_X, tilt);
    absinfo.insert(ABS_TILT_Y, tilt);
    absinfo
}

/// Instantiates a VirtioInputConfig object with the default configuration for a touchscreen (no
/// multitouch support).
pub fn new_single_touch_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Touchscreen {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-touchscreen-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_DIRECT]),
        default_touchscreen_events(),
        default_touchscreen_absinfo(width, height),
    )
}

/// Instantiates a VirtioInputConfig object with the default configuration for a multitouch
/// touchscreen.
pub fn new_multi_touch_config(
    idx: u32,
    width: u32,
    height: u32,
    name: Option<&str>,
) -> VirtioInputConfig {
    let name = name
        .map(str::to_owned)
        .unwrap_or(format!("Crosvm Virtio Multitouch Touchscreen {idx}"));
    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        format!("virtio-touchscreen-{idx}"),
        virtio_input_bitmap::from_bits(&[INPUT_PROP_DIRECT]),
        default_multitouchscreen_events(),
        default_multitouchscreen_absinfo(width, height, 10, 10),
    )
}

/// Initializes a VirtioInputConfig object for a custom virtio-input device.
///
/// # Arguments
///
/// * `idx` - input device index
/// * `name` - input device name
/// * `serial_name` - input device serial name
/// * `properties` - input device properties
/// * `supported_events` - Event configuration provided by a configuration file
/// * `axis_info` - Device axis configuration
pub fn new_custom_config(
    idx: u32,
    name: &str,
    serial_name: &str,
    properties: virtio_input_bitmap,
    supported_events: BTreeMap<u16, virtio_input_bitmap>,
    axis_info: BTreeMap<u16, virtio_input_absinfo>,
) -> VirtioInputConfig {
    let name: String = format!("{name} {idx}");
    let serial_name = format!("{serial_name}-{idx}");
    if name.len() > 128 {
        warn!("name: {name} exceeds 128 bytes, will be truncated.");
    }
    if serial_name.len() > 128 {
        warn!("serial_name: {serial_name} exceeds 128 bytes, will be truncated.");
    }

    VirtioInputConfig::new(
        virtio_input_device_ids::new(0, 0, 0, 0),
        name,
        serial_name,
        properties,
        supported_events,
        axis_info,
    )
}

fn default_touchscreen_absinfo(width: u32, height: u32) -> BTreeMap<u16, virtio_input_absinfo> {
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    absinfo.insert(ABS_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(ABS_Y, virtio_input_absinfo::new(0, height, 0, 0));
    absinfo
}

fn default_touchscreen_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(EV_KEY, virtio_input_bitmap::from_bits(&[BTN_TOUCH]));
    supported_events.insert(EV_ABS, virtio_input_bitmap::from_bits(&[ABS_X, ABS_Y]));
    supported_events
}

fn default_multitouchscreen_absinfo(
    width: u32,
    height: u32,
    slot: u32,
    id: u32,
) -> BTreeMap<u16, virtio_input_absinfo> {
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    absinfo.insert(ABS_MT_SLOT, virtio_input_absinfo::new(0, slot, 0, 0));
    absinfo.insert(ABS_MT_TRACKING_ID, virtio_input_absinfo::new(0, id, 0, 0));
    absinfo.insert(ABS_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(ABS_Y, virtio_input_absinfo::new(0, height, 0, 0));
    absinfo.insert(ABS_MT_POSITION_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(
        ABS_MT_POSITION_Y,
        virtio_input_absinfo::new(0, height, 0, 0),
    );
    absinfo
}

fn default_multitouchscreen_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(EV_KEY, virtio_input_bitmap::from_bits(&[BTN_TOUCH]));
    supported_events.insert(
        EV_ABS,
        virtio_input_bitmap::from_bits(&[
            ABS_MT_SLOT,
            ABS_MT_TRACKING_ID,
            ABS_MT_POSITION_X,
            ABS_MT_POSITION_Y,
            ABS_X,
            ABS_Y,
        ]),
    );
    supported_events
}

fn default_multitouchpad_absinfo(
    width: u32,
    height: u32,
    slot: u32,
    id: u32,
) -> BTreeMap<u16, virtio_input_absinfo> {
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    absinfo.insert(ABS_MT_SLOT, virtio_input_absinfo::new(0, slot, 0, 0));
    absinfo.insert(ABS_MT_TRACKING_ID, virtio_input_absinfo::new(0, id, 0, 0));
    // TODO(b/347253952): make them configurable if necessary
    absinfo.insert(ABS_MT_PRESSURE, virtio_input_absinfo::new(0, 255, 0, 0));
    absinfo.insert(ABS_PRESSURE, virtio_input_absinfo::new(0, 255, 0, 0));
    absinfo.insert(ABS_MT_TOUCH_MAJOR, virtio_input_absinfo::new(0, 4095, 0, 0));
    absinfo.insert(ABS_MT_TOUCH_MINOR, virtio_input_absinfo::new(0, 4095, 0, 0));
    absinfo.insert(ABS_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(ABS_Y, virtio_input_absinfo::new(0, height, 0, 0));
    absinfo.insert(ABS_MT_POSITION_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(ABS_MT_TOOL_TYPE, virtio_input_absinfo::new(0, 2, 0, 0));
    absinfo.insert(
        ABS_MT_POSITION_Y,
        virtio_input_absinfo::new(0, height, 0, 0),
    );
    absinfo
}

fn default_multitouchpad_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_KEY,
        virtio_input_bitmap::from_bits(&[
            BTN_TOUCH,
            BTN_TOOL_FINGER,
            BTN_TOOL_DOUBLETAP,
            BTN_TOOL_TRIPLETAP,
            BTN_TOOL_QUADTAP,
            BTN_LEFT,
        ]),
    );
    supported_events.insert(
        EV_ABS,
        virtio_input_bitmap::from_bits(&[
            ABS_MT_SLOT,
            ABS_MT_TRACKING_ID,
            ABS_MT_POSITION_X,
            ABS_MT_POSITION_Y,
            ABS_MT_TOOL_TYPE,
            ABS_MT_PRESSURE,
            ABS_X,
            ABS_Y,
            ABS_PRESSURE,
            ABS_MT_TOUCH_MAJOR,
            ABS_MT_TOUCH_MINOR,
            ABS_PRESSURE,
        ]),
    );
    supported_events
}

fn default_trackpad_absinfo(width: u32, height: u32) -> BTreeMap<u16, virtio_input_absinfo> {
    let mut absinfo: BTreeMap<u16, virtio_input_absinfo> = BTreeMap::new();
    absinfo.insert(ABS_X, virtio_input_absinfo::new(0, width, 0, 0));
    absinfo.insert(ABS_Y, virtio_input_absinfo::new(0, height, 0, 0));
    absinfo
}

fn default_trackpad_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_KEY,
        virtio_input_bitmap::from_bits(&[BTN_TOOL_FINGER, BTN_TOUCH, BTN_LEFT, BTN_RIGHT]),
    );
    supported_events.insert(EV_ABS, virtio_input_bitmap::from_bits(&[ABS_X, ABS_Y]));
    supported_events
}

fn default_absolute_mouse_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_KEY,
        virtio_input_bitmap::from_bits(&[BTN_LEFT, BTN_RIGHT, BTN_MIDDLE]),
    );
    supported_events.insert(EV_ABS, virtio_input_bitmap::from_bits(&[ABS_X, ABS_Y]));
    // Advertise the horizontal wheel too so the guest keeps our REL_HWHEEL events (2D scrolling).
    supported_events.insert(
        EV_REL,
        virtio_input_bitmap::from_bits(&[REL_WHEEL, REL_HWHEEL]),
    );
    supported_events
}

fn default_mouse_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_KEY,
        virtio_input_bitmap::from_bits(&[BTN_LEFT, BTN_RIGHT, BTN_MIDDLE]),
    );
    // REL_HWHEEL: without it the guest drops horizontal-scroll events, so 2D/side scrolling
    // (two-finger pan sideways, tilt wheel) never reaches apps.
    supported_events.insert(
        EV_REL,
        virtio_input_bitmap::from_bits(&[REL_X, REL_Y, REL_WHEEL, REL_HWHEEL]),
    );
    supported_events
}

fn default_keyboard_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    // Every key code Linux gives a keyboard, KEY_ESC(1) through KEY_MICMUTE(248), rather than an
    // en-us subset. The bitmap is not decoration: a guest drops an event whose code the device
    // never advertised, so a key left out here cannot reach the guest by any route. The subset
    // this used to be had no KEY_LEFTMETA, which is the Super/Windows key, so Win- and Super-
    // shortcuts died in the guest's input core even when the host had forwarded them faithfully;
    // KEY_102ND, the F13-F24 block, the Japanese and Korean keys and the media keys went the same
    // way. A real USB keyboard advertises its whole range for the same reason, and the host is
    // free to send only what it has. It stops at 248 because 0x100 upwards is the BTN_* block --
    // mouse and gamepad buttons, which belong to the pointer devices, not here.
    let keys: Vec<u16> = (KEY_ESC..=KEY_MICMUTE).collect();
    supported_events.insert(EV_KEY, virtio_input_bitmap::from_bits(&keys));
    supported_events.insert(
        EV_REP,
        virtio_input_bitmap::from_bits(&[REP_DELAY, REP_PERIOD]),
    );
    supported_events.insert(
        EV_LED,
        virtio_input_bitmap::from_bits(&[LED_CAPSL, LED_NUML, LED_SCROLLL]),
    );
    supported_events
}

fn default_switch_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(
        EV_SW,
        virtio_input_bitmap::from_bits(&[
            SW_LID,
            SW_TABLET_MODE,
            SW_HEADPHONE_INSERT,
            SW_RFKILL_ALL,
            SW_MICROPHONE_INSERT,
            SW_DOCK,
            SW_LINEOUT_INSERT,
            SW_JACK_PHYSICAL_INSERT,
            SW_VIDEOOUT_INSERT,
            SW_CAMERA_LENS_COVER,
            SW_KEYPAD_SLIDE,
            SW_FRONT_PROXIMITY,
            SW_ROTATE_LOCK,
            SW_LINEIN_INSERT,
            SW_MUTE_DEVICE,
            SW_PEN_INSERTED,
            SW_MACHINE_COVER,
        ]),
    );
    supported_events
}

fn default_rotary_events() -> BTreeMap<u16, virtio_input_bitmap> {
    let mut supported_events: BTreeMap<u16, virtio_input_bitmap> = BTreeMap::new();
    supported_events.insert(EV_REL, virtio_input_bitmap::from_bits(&[REL_WHEEL]));
    supported_events
}

#[cfg(test)]
mod tests {
    use super::*;

    // libinput drops a pen whose position or tilt has no resolution.
    #[test]
    fn stylus_axes_have_resolutions() {
        let axes = new_stylus_config(0, 1280, 720, None).axis_info;
        for (code, max) in [(ABS_X, 1280), (ABS_Y, 720)] {
            assert_eq!(u32::from(axes[&code].max), max);
            assert_ne!(u32::from(axes[&code].res), 0);
        }
        for code in [ABS_TILT_X, ABS_TILT_Y] {
            assert_ne!(u32::from(axes[&code].res), 0);
        }
    }

    #[test]
    fn test_new_switches_config() {
        let config = new_switches_config(0);
        assert_eq!(config.serial_name, "virtio-switches-0");

        let events = config.supported_events;
        assert_eq!(events.len(), 1);
        assert_eq!(events.contains_key(&EV_SW), true);

        // The bitmap should contain SW_CNT=0x10+1=17 ones,
        // where each one is packed into the u8 bitmap.
        let mut expected_bitmap = [0_u8; 128];
        expected_bitmap[0] = 0b11111111u8;
        expected_bitmap[1] = 0b11111111u8;
        expected_bitmap[2] = 0b1u8;
        assert_eq!(events[&EV_SW].bitmap, expected_bitmap);
    }
}
