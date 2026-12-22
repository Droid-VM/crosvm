// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! An emulated USB keyboard and mouse: one composite HID device, so one root port and one device
//! slot, that every keyboard and mouse of the VM is muxed into. A guest needs nothing but the HID
//! class drivers it ships with, from its firmware's setup screens on -- which is what it is for:
//! a guest that has no virtio-input driver, or has none yet.

mod descriptors;
pub mod hid_device;
mod hid_input;
mod keymap;
pub mod transfer;

use std::io::Read;
use std::io::Write;

use base::AsRawDescriptor;

/// What an input source is, which decides what its events mean.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HidSourceKind {
    Keyboard,
    /// REL_X/REL_Y, buttons and wheels.
    RelativeMouse,
    /// ABS_X/ABS_Y in 0..=width and 0..=height, buttons and wheels.
    AbsoluteMouse {
        width: u32,
        height: u32,
    },
}

/// Where a source's `virtio_input_event`s come from, and where the keyboard's lamps go back to.
/// It has to be non-blocking: it is read, and written, on the xHCI's event loop.
pub trait HidChannel: Read + Write + AsRawDescriptor + Send {}
impl<T: Read + Write + AsRawDescriptor + Send> HidChannel for T {}

/// One of the inputs muxed into the emulated keyboard and mouse.
pub struct HidSource {
    pub kind: HidSourceKind,
    pub channel: Box<dyn HidChannel>,
}

impl HidSource {
    pub fn new(kind: HidSourceKind, channel: impl HidChannel + 'static) -> Self {
        HidSource {
            kind,
            channel: Box::new(channel),
        }
    }
}
