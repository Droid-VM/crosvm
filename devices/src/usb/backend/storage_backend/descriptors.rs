// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! What the emulated optical drives say they are.

/// The Linux Foundation's id for a gadget made of standard classes, as the emulated keyboard and
/// mouse: every guest binds the interface by its class.
pub const VENDOR_ID: u16 = 0x1d6b;
pub const PRODUCT_ID: u16 = 0x0104;

pub const CONFIGURATION_VALUE: u8 = 1;
pub const BULK_IN: u8 = 0x81;
pub const BULK_OUT: u8 = 0x02;

pub const DESCRIPTOR_TYPE_STRING: u8 = 0x03;

#[rustfmt::skip]
pub const DEVICE_DESCRIPTOR: [u8; 18] = [
    18, 0x01,                   // bLength, bDescriptorType: DEVICE
    0x00, 0x02,                 // bcdUSB 2.00
    0, 0, 0,                    // class, subclass, protocol: the interface's own
    64,                         // bMaxPacketSize0
    VENDOR_ID as u8, (VENDOR_ID >> 8) as u8,
    PRODUCT_ID as u8, (PRODUCT_ID >> 8) as u8,
    0x00, 0x02,                 // bcdDevice 2.00: the keyboard and mouse is 1.00
    1, 2, 3,                    // iManufacturer, iProduct, iSerialNumber
    1,                          // bNumConfigurations
];

/// The packets of a bulk endpoint at high speed, the only size it may have.
const BULK_PACKET: u16 = 512;
const CONFIG_DESCRIPTOR_LEN: usize = 9 + 9 + 2 * 7;

#[rustfmt::skip]
pub const CONFIG_DESCRIPTOR: [u8; CONFIG_DESCRIPTOR_LEN] = [
    9, 0x02,                    // bLength, bDescriptorType: CONFIGURATION
    CONFIG_DESCRIPTOR_LEN as u8, 0,
    1,                          // bNumInterfaces
    CONFIGURATION_VALUE,
    0,                          // iConfiguration
    0x80,                       // bus powered, no remote wakeup
    50,                         // 100 mA

    9, 0x04, 0, 0, 2,
    0x08, 0x06, 0x50, 0,        // mass storage, transparent SCSI commands, bulk-only
    7, 0x05, BULK_IN, 0x02, BULK_PACKET as u8, (BULK_PACKET >> 8) as u8, 0,
    7, 0x05, BULK_OUT, 0x02, BULK_PACKET as u8, (BULK_PACKET >> 8) as u8, 0,
];

/// String descriptor `index`, or None for one the device does not have.
pub fn string_descriptor(index: u8) -> Option<Vec<u8>> {
    let text = match index {
        // The languages the strings are in: English (United States).
        0 => return Some(vec![4, DESCRIPTOR_TYPE_STRING, 0x09, 0x04]),
        1 => "crosvm",
        2 => "USB CD-ROM",
        // At least twelve hexadecimal digits, says the transport's specification.
        3 => "000000000001",
        _ => return None,
    };
    let mut descriptor = vec![0, DESCRIPTOR_TYPE_STRING];
    descriptor.extend(text.encode_utf16().flat_map(u16::to_le_bytes));
    descriptor[0] = descriptor.len() as u8;
    Some(descriptor)
}
