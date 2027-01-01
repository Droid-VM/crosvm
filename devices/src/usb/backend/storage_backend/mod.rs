// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! Emulated USB optical drives: one mass storage device, so one root port and one device slot,
//! whose logical units are the VM's CD and DVD images. A guest reads them with the class drivers
//! it ships with, which is what they are for: the installer of an operating system without virtio
//! drivers, Windows above all, finds neither itself nor a disc of drivers on a virtio-scsi drive.
//!
//! `cdrom` is what a drive answers to a SCSI command, `bulk_only` how the commands travel, and
//! `storage_device` the USB device around the two.

mod bulk_only;
mod cdrom;
mod descriptors;
pub mod storage_device;

/// The most drives the device can have: a logical unit number is four bits.
pub const MAX_DRIVES: usize = 16;
