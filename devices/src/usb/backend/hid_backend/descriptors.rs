// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! What the emulated keyboard and mouse says it is.

/// The Linux Foundation's id for a composite gadget made of standard classes. Nothing matches on
/// it: every guest binds these interfaces by their class.
pub const VENDOR_ID: u16 = 0x1d6b;
pub const PRODUCT_ID: u16 = 0x0104;

/// Three interfaces, each with one interrupt IN endpoint numbered one above it.
///
/// The two pointers are interfaces of their own rather than two reports of one: Linux folds the
/// mice of one interface into one input device, and libinput refuses a device that is absolute
/// and relative at once.
pub const NUM_INTERFACES: usize = 3;
/// A boot keyboard: firmware can use it without reading its report descriptor.
pub const KEYBOARD_INTERFACE: usize = 0;
/// The absolute pointer, what QEMU's usb-tablet is.
pub const TABLET_INTERFACE: usize = 1;
/// The relative mouse, and the keyboard's media keys: a boot keyboard has no room for those.
pub const MOUSE_INTERFACE: usize = 2;

/// Report ids of the mouse interface; the other two have one report each and no id.
pub const REPORT_MOUSE: u8 = 1;
pub const REPORT_CONSUMER: u8 = 2;

/// The top of the absolute pointer's axes.
pub const TABLET_MAX: i32 = 0x7fff;
/// The highest usage of the media keys' report.
pub const CONSUMER_MAX: u16 = 0x3ff;

pub const DESCRIPTOR_TYPE_STRING: u8 = 0x03;
pub const DESCRIPTOR_TYPE_HID: u8 = 0x21;
pub const DESCRIPTOR_TYPE_REPORT: u8 = 0x22;

pub const CONFIGURATION_VALUE: u8 = 1;

#[rustfmt::skip]
pub const DEVICE_DESCRIPTOR: [u8; 18] = [
    18, 0x01,                   // bLength, bDescriptorType: DEVICE
    0x00, 0x02,                 // bcdUSB 2.00
    0, 0, 0,                    // class, subclass, protocol: each interface's own
    64,                         // bMaxPacketSize0
    VENDOR_ID as u8, (VENDOR_ID >> 8) as u8,
    PRODUCT_ID as u8, (PRODUCT_ID >> 8) as u8,
    0x00, 0x01,                 // bcdDevice 1.00
    1, 2, 0,                    // iManufacturer, iProduct, iSerialNumber
    1,                          // bNumConfigurations
];

const CONFIG_DESCRIPTOR_LEN: usize = 9 + NUM_INTERFACES * 25;

/// Configuration, then per interface: interface, HID, endpoint.
#[rustfmt::skip]
pub const CONFIG_DESCRIPTOR: [u8; CONFIG_DESCRIPTOR_LEN] = [
    9, 0x02,                    // bLength, bDescriptorType: CONFIGURATION
    CONFIG_DESCRIPTOR_LEN as u8, 0,
    NUM_INTERFACES as u8,
    CONFIGURATION_VALUE,
    0,                          // iConfiguration
    0x80,                       // bus powered, no remote wakeup
    50,                         // 100 mA

    9, 0x04, KEYBOARD_INTERFACE as u8, 0, 1,
    0x03, 0x01, 0x01, 0,        // HID, boot interface, keyboard
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, KEYBOARD_REPORT_DESCRIPTOR.len() as u8, 0,
    7, 0x05, 0x81, 0x03, 8, 0, 1,

    9, 0x04, TABLET_INTERFACE as u8, 0, 1,
    0x03, 0x00, 0x00, 0,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, TABLET_REPORT_DESCRIPTOR.len() as u8, 0,
    7, 0x05, 0x82, 0x03, 8, 0, 1,

    9, 0x04, MOUSE_INTERFACE as u8, 0, 1,
    0x03, 0x00, 0x00, 0,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, MOUSE_REPORT_DESCRIPTOR.len() as u8, 0,
    7, 0x05, 0x83, 0x03, 8, 0, 1,
];

/// Where interface `i`'s HID descriptor is inside the configuration descriptor.
pub fn hid_descriptor(interface: usize) -> &'static [u8] {
    let start = 9 + interface * 25 + 9;
    &CONFIG_DESCRIPTOR[start..start + 9]
}

pub fn report_descriptor(interface: usize) -> &'static [u8] {
    match interface {
        KEYBOARD_INTERFACE => &KEYBOARD_REPORT_DESCRIPTOR,
        TABLET_INTERFACE => &TABLET_REPORT_DESCRIPTOR,
        _ => &MOUSE_REPORT_DESCRIPTOR,
    }
}

/// Modifier bitmap, a reserved byte and six keys: the boot protocol's report, so the two protocols
/// are the same one. Out: num, caps, scroll, compose and kana lamps.
#[rustfmt::skip]
const KEYBOARD_REPORT_DESCRIPTOR: [u8; 65] = [
    0x05, 0x01,                 // Usage Page (Generic Desktop)
    0x09, 0x06,                 // Usage (Keyboard)
    0xa1, 0x01,                 // Collection (Application)
    0x05, 0x07,                 //   Usage Page (Keyboard/Keypad)
    0x19, 0xe0, 0x29, 0xe7,     //   Usage Minimum/Maximum (the modifiers)
    0x15, 0x00, 0x25, 0x01,     //   Logical Minimum (0), Maximum (1)
    0x75, 0x01, 0x95, 0x08,     //   Report Size (1), Count (8)
    0x81, 0x02,                 //   Input (Data, Variable, Absolute)
    0x75, 0x08, 0x95, 0x01,     //   Report Size (8), Count (1)
    0x81, 0x01,                 //   Input (Constant)
    0x05, 0x08,                 //   Usage Page (LEDs)
    0x19, 0x01, 0x29, 0x05,     //   Usage Minimum (Num Lock), Maximum (Kana)
    0x75, 0x01, 0x95, 0x05,     //   Report Size (1), Count (5)
    0x91, 0x02,                 //   Output (Data, Variable, Absolute)
    0x75, 0x03, 0x95, 0x01,     //   Report Size (3), Count (1)
    0x91, 0x01,                 //   Output (Constant)
    0x05, 0x07,                 //   Usage Page (Keyboard/Keypad)
    0x19, 0x00, 0x2a, 0xff, 0x00, // Usage Minimum (0), Maximum (255)
    0x15, 0x00, 0x26, 0xff, 0x00, // Logical Minimum (0), Maximum (255)
    0x75, 0x08, 0x95, 0x06,     //   Report Size (8), Count (6)
    0x81, 0x00,                 //   Input (Data, Array)
    0xc0,                       // End Collection
];

/// Buttons, X and Y in 0..=0x7fff, wheel and horizontal wheel.
#[rustfmt::skip]
const TABLET_REPORT_DESCRIPTOR: [u8; 79] = [
    0x05, 0x01,                 // Usage Page (Generic Desktop)
    0x09, 0x02,                 // Usage (Mouse)
    0xa1, 0x01,                 // Collection (Application)
    0x09, 0x01,                 //   Usage (Pointer)
    0xa1, 0x00,                 //   Collection (Physical)
    0x05, 0x09,                 //     Usage Page (Button)
    0x19, 0x01, 0x29, 0x05,     //     Usage Minimum (1), Maximum (5)
    0x15, 0x00, 0x25, 0x01,     //     Logical Minimum (0), Maximum (1)
    0x75, 0x01, 0x95, 0x05,     //     Report Size (1), Count (5)
    0x81, 0x02,                 //     Input (Data, Variable, Absolute)
    0x75, 0x03, 0x95, 0x01,     //     Report Size (3), Count (1)
    0x81, 0x01,                 //     Input (Constant)
    0x05, 0x01,                 //     Usage Page (Generic Desktop)
    0x09, 0x30, 0x09, 0x31,     //     Usage (X), Usage (Y)
    0x15, 0x00, 0x26, 0xff, 0x7f, //   Logical Minimum (0), Maximum (0x7fff)
    0x35, 0x00, 0x46, 0xff, 0x7f, //   Physical Minimum (0), Maximum (0x7fff)
    0x75, 0x10, 0x95, 0x02,     //     Report Size (16), Count (2)
    0x81, 0x02,                 //     Input (Data, Variable, Absolute)
    0x09, 0x38,                 //     Usage (Wheel)
    0x15, 0x81, 0x25, 0x7f,     //     Logical Minimum (-127), Maximum (127)
    0x35, 0x00, 0x45, 0x00,     //     Physical Minimum and Maximum: none, as the logical ones
    0x75, 0x08, 0x95, 0x01,     //     Report Size (8), Count (1)
    0x81, 0x06,                 //     Input (Data, Variable, Relative)
    0x05, 0x0c,                 //     Usage Page (Consumer)
    0x0a, 0x38, 0x02,           //     Usage (AC Pan)
    0x81, 0x06,                 //     Input (Data, Variable, Relative)
    0xc0, 0xc0,                 //   End Collection, End Collection
];

/// The relative mouse (report 1): buttons, X and Y, wheel and horizontal wheel. The media keys
/// (report 2): the one that is down.
#[rustfmt::skip]
const MOUSE_REPORT_DESCRIPTOR: [u8; 98] = [
    0x05, 0x01,                 // Usage Page (Generic Desktop)
    0x09, 0x02,                 // Usage (Mouse)
    0xa1, 0x01,                 // Collection (Application)
    0x85, REPORT_MOUSE,         //   Report ID
    0x09, 0x01,                 //   Usage (Pointer)
    0xa1, 0x00,                 //   Collection (Physical)
    0x05, 0x09,                 //     Usage Page (Button)
    0x19, 0x01, 0x29, 0x05,     //     Usage Minimum (1), Maximum (5)
    0x15, 0x00, 0x25, 0x01,     //     Logical Minimum (0), Maximum (1)
    0x75, 0x01, 0x95, 0x05,     //     Report Size (1), Count (5)
    0x81, 0x02,                 //     Input (Data, Variable, Absolute)
    0x75, 0x03, 0x95, 0x01,     //     Report Size (3), Count (1)
    0x81, 0x01,                 //     Input (Constant)
    0x05, 0x01,                 //     Usage Page (Generic Desktop)
    0x09, 0x30, 0x09, 0x31,     //     Usage (X), Usage (Y)
    0x16, 0x01, 0x80, 0x26, 0xff, 0x7f, // Logical Minimum (-32767), Maximum (32767)
    0x75, 0x10, 0x95, 0x02,     //     Report Size (16), Count (2)
    0x81, 0x06,                 //     Input (Data, Variable, Relative)
    0x09, 0x38,                 //     Usage (Wheel)
    0x15, 0x81, 0x25, 0x7f,     //     Logical Minimum (-127), Maximum (127)
    0x75, 0x08, 0x95, 0x01,     //     Report Size (8), Count (1)
    0x81, 0x06,                 //     Input (Data, Variable, Relative)
    0x05, 0x0c,                 //     Usage Page (Consumer)
    0x0a, 0x38, 0x02,           //     Usage (AC Pan)
    0x81, 0x06,                 //     Input (Data, Variable, Relative)
    0xc0, 0xc0,                 //   End Collection, End Collection
    0x05, 0x0c,                 // Usage Page (Consumer)
    0x09, 0x01,                 // Usage (Consumer Control)
    0xa1, 0x01,                 // Collection (Application)
    0x85, REPORT_CONSUMER,      //   Report ID
    0x19, 0x00, 0x2a, CONSUMER_MAX as u8, (CONSUMER_MAX >> 8) as u8, // Usage Minimum/Maximum
    0x15, 0x00, 0x26, CONSUMER_MAX as u8, (CONSUMER_MAX >> 8) as u8, // Logical Minimum/Maximum
    0x75, 0x10, 0x95, 0x01,     //   Report Size (16), Count (1)
    0x81, 0x00,                 //   Input (Data, Array)
    0xc0,                       // End Collection
];

/// String descriptor `index`, or None for one the device does not have.
pub fn string_descriptor(index: u8) -> Option<Vec<u8>> {
    let text = match index {
        // The languages the strings are in: English (United States).
        0 => return Some(vec![4, DESCRIPTOR_TYPE_STRING, 0x09, 0x04]),
        1 => "crosvm",
        2 => "USB Keyboard and Mouse",
        _ => return None,
    };
    let mut descriptor = vec![0, DESCRIPTOR_TYPE_STRING];
    descriptor.extend(text.encode_utf16().flat_map(u16::to_le_bytes));
    descriptor[0] = descriptor.len() as u8;
    Some(descriptor)
}
