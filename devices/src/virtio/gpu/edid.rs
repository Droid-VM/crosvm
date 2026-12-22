// Copyright 2022 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! Implementation of the EDID specification provided by software.
//! EDID spec: <https://glenwing.github.io/docs/VESA-EEDID-A2.pdf>

use std::fmt;
use std::fmt::Debug;

use base::info;
use base::warn;

use super::protocol::GpuResponse::*;
use super::protocol::VirtioGpuResult;
use crate::virtio::gpu::GpuDisplayParameters;

const EDID_DATA_LENGTH: usize = 128;
const DISPLAY_SERIAL_NUMBER: u32 = 2;
const DEFAULT_HORIZONTAL_BLANKING: u16 = 560;
const DEFAULT_VERTICAL_BLANKING: u16 = 50;
const DEFAULT_HORIZONTAL_FRONT_PORCH: u16 = 64;
const DEFAULT_VERTICAL_FRONT_PORCH: u16 = 1;
const DEFAULT_HORIZONTAL_SYNC_PULSE: u16 = 192;
const DEFAULT_VERTICAL_SYNC_PULSE: u16 = 3;
// VESA CVT reduced blanking (RBv2). Blanking means nothing for a virtual scanout, so this is only
// used when the default 560-pixel blanking pushes the pixel clock past what a detailed timing
// descriptor can carry (see `DisplayInfo::fit_pixel_clock`).
const REDUCED_HORIZONTAL_BLANKING: u16 = 80;
const REDUCED_HORIZONTAL_FRONT_PORCH: u16 = 8;
const REDUCED_HORIZONTAL_SYNC_PULSE: u16 = 32;
// The detailed timing pixel clock is a u16 in 10 kHz units, i.e. at most 655.35 MHz.
const MAX_PIXEL_CLOCK_10KHZ: u64 = u16::MAX as u64;
const MILLIMETERS_PER_INCH: f32 = 25.4;

/// This class is used to create the Extended Display Identification Data (EDID), which will be
/// exposed to the guest system.
///
/// We ignore most of the spec, the point here being for us to provide enough for graphics to work
/// and to allow us to configure the resolution and refresh rate (via the preferred timing mode
/// pixel clock).
///
/// The preferred mode uses a detailed timing descriptor. The base block also includes the
/// standard modes and the monitor name, range limits and a rotated timing.
#[repr(C)]
pub struct EdidBytes {
    bytes: [u8; EDID_DATA_LENGTH],
}

impl EdidBytes {
    /// Creates a virtual EDID block.
    pub fn new(info: &DisplayInfo) -> VirtioGpuResult {
        let mut edid: [u8; EDID_DATA_LENGTH] = [0; EDID_DATA_LENGTH];

        populate_header(&mut edid);
        populate_edid_version(&mut edid);
        populate_input_and_features(&mut edid);
        populate_size(&mut edid, info);
        populate_standard_timings(&mut edid)?;

        // 4 available descriptor blocks
        let block0 = &mut edid[54..72];
        populate_detailed_timing(block0, info);

        populate_display_name(&mut edid[72..90]);
        populate_range_limits(&mut edid[90..108], info);
        // A second detailed timing with the axes swapped. Windows only offers a display
        // orientation when a mode of the rotated size exists; without it the rotation
        // controls stay disabled, so the guest never tells the host its desktop is sideways.
        let mut portrait = *info;
        portrait.resolution = Resolution::new(info.height(), info.width());
        core::mem::swap(&mut portrait.width_millimeters, &mut portrait.height_millimeters);
        portrait.fit_pixel_clock();
        populate_detailed_timing(&mut edid[108..126], &portrait);

        calculate_checksum(&mut edid);

        Ok(OkEdid(Box::new(Self { bytes: edid })))
    }

    pub fn len(&self) -> usize {
        self.bytes.len()
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes
    }
}

impl Debug for EdidBytes {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        self.bytes[..].fmt(f)
    }
}

impl PartialEq for EdidBytes {
    fn eq(&self, other: &EdidBytes) -> bool {
        self.bytes[..] == other.bytes[..]
    }
}

#[derive(Copy, Clone)]
pub struct Resolution {
    width: u32,
    height: u32,
}

impl Resolution {
    fn new(width: u32, height: u32) -> Resolution {
        Resolution { width, height }
    }

    fn get_aspect_ratio(&self) -> (u32, u32) {
        let divisor = gcd(self.width, self.height);
        (self.width / divisor, self.height / divisor)
    }
}

fn gcd(x: u32, y: u32) -> u32 {
    match y {
        0 => x,
        _ => gcd(y, x % y),
    }
}

#[derive(Copy, Clone)]
pub struct DisplayInfo {
    resolution: Resolution,
    refresh_rate: u32,
    horizontal_blanking: u16,
    vertical_blanking: u16,
    horizontal_front: u16,
    vertical_front: u16,
    horizontal_sync: u16,
    vertical_sync: u16,
    width_millimeters: u16,
    height_millimeters: u16,
}

impl DisplayInfo {
    /// Only width, height and refresh rate are required for the graphics stack to work, so instead
    /// of pulling actual numbers from the system, we just use some typical values to populate other
    /// fields for now.
    pub fn new(params: &GpuDisplayParameters) -> Self {
        let (width, height) = params.get_virtual_display_size();

        let width_millimeters = if params.horizontal_dpi() != 0 {
            ((width as f32 / params.horizontal_dpi() as f32) * MILLIMETERS_PER_INCH) as u16
        } else {
            0
        };
        let height_millimeters = if params.vertical_dpi() != 0 {
            ((height as f32 / params.vertical_dpi() as f32) * MILLIMETERS_PER_INCH) as u16
        } else {
            0
        };

        let mut info = Self {
            resolution: Resolution::new(width, height),
            refresh_rate: params.refresh_rate,
            horizontal_blanking: DEFAULT_HORIZONTAL_BLANKING,
            vertical_blanking: DEFAULT_VERTICAL_BLANKING,
            horizontal_front: DEFAULT_HORIZONTAL_FRONT_PORCH,
            vertical_front: DEFAULT_VERTICAL_FRONT_PORCH,
            horizontal_sync: DEFAULT_HORIZONTAL_SYNC_PULSE,
            vertical_sync: DEFAULT_VERTICAL_SYNC_PULSE,
            width_millimeters,
            height_millimeters,
        };
        info.fit_pixel_clock();
        info
    }

    fn total_pixels(&self) -> u64 {
        let htotal = self.width() as u64 + self.horizontal_blanking as u64;
        let vtotal = self.height() as u64 + self.vertical_blanking as u64;
        htotal * vtotal
    }

    /// Pixel clock of the detailed timing in 10 kHz units (before rounding).
    fn pixel_clock_10khz(&self) -> u64 {
        self.refresh_rate as u64 * self.total_pixels() / 10000
    }

    fn encoded_pixel_clock_10khz(&self) -> u16 {
        ((self.pixel_clock_10khz() + 5) / 10 * 10).min(MAX_PIXEL_CLOCK_10KHZ) as u16
    }

    /// Keep the pixel clock inside the u16 the detailed timing descriptor has for it. With the
    /// default blanking a mode like 2772x1280@165 needs 731 MHz; the old u16 cast wrapped that to
    /// 75 MHz, which decodes to 17 Hz -- out of the guest KMD's accepted range, so it silently
    /// fell back to 60 Hz and Windows only ever offered 60 Hz. Blanking is meaningless for a
    /// virtual scanout, so first drop to CVT reduced blanking; only if the mode still doesn't fit
    /// (e.g. 4K@240) lower the refresh rate to the highest one that does.
    fn fit_pixel_clock(&mut self) {
        if self.pixel_clock_10khz() <= MAX_PIXEL_CLOCK_10KHZ {
            return;
        }
        let requested_mhz = self.pixel_clock_10khz() / 100;
        self.horizontal_blanking = REDUCED_HORIZONTAL_BLANKING;
        self.horizontal_front = REDUCED_HORIZONTAL_FRONT_PORCH;
        self.horizontal_sync = REDUCED_HORIZONTAL_SYNC_PULSE;
        if self.pixel_clock_10khz() <= MAX_PIXEL_CLOCK_10KHZ {
            info!(
                "EDID: {}x{}@{} Hz needs a {} MHz pixel clock with default blanking, above the \
                 655 MHz a detailed timing can carry; using reduced blanking",
                self.width(),
                self.height(),
                self.refresh_rate,
                requested_mhz
            );
            return;
        }
        let max_refresh_rate = (MAX_PIXEL_CLOCK_10KHZ * 10000 / self.total_pixels()) as u32;
        warn!(
            "EDID: {}x{}@{} Hz needs a {} MHz pixel clock, above the 655 MHz a detailed timing \
             can carry even with reduced blanking; advertising {} Hz instead",
            self.width(),
            self.height(),
            self.refresh_rate,
            requested_mhz,
            max_refresh_rate
        );
        self.refresh_rate = max_refresh_rate;
    }

    pub fn width(&self) -> u32 {
        self.resolution.width
    }

    pub fn height(&self) -> u32 {
        self.resolution.height
    }

    pub fn width_centimeters(&self) -> u8 {
        (self.width_millimeters / 10) as u8
    }

    pub fn height_centimeters(&self) -> u8 {
        (self.height_millimeters / 10) as u8
    }
}

fn populate_display_name(edid_block: &mut [u8]) {
    // Display Product Name String Descriptor Tag
    edid_block[0..5].clone_from_slice(&[0x00, 0x00, 0x00, 0xFC, 0x00]);
    edid_block[5..].clone_from_slice("CrosvmDisplay".as_bytes());
}

fn populate_range_limits(block: &mut [u8], info: &DisplayInfo) {
    let clock_10khz = info.encoded_pixel_clock_10khz() as u64;
    let horizontal_total = u64::from(info.width()) + u64::from(info.horizontal_blanking);

    // The limits include both the listed 60 Hz standard modes and the actual
    // advertised preferred mode, after the descriptor's clock rounding.
    let min_vertical = (clock_10khz * 10_000 / info.total_pixels()).clamp(1, 60);
    let max_vertical = (clock_10khz * 10_000).div_ceil(info.total_pixels()).clamp(60, 510);
    let min_horizontal = (clock_10khz * 10 / horizontal_total).clamp(1, 30);
    let max_horizontal = (clock_10khz * 10).div_ceil(horizontal_total).clamp(160, 510);
    let max_clock = clock_10khz.div_ceil(1_000).max(30); // 10 MHz units.

    block.fill(b' ');
    block[..5].copy_from_slice(&[0, 0, 0, 0xfd, 0]);
    block[5] = min_vertical as u8;
    block[7] = min_horizontal as u8;
    block[9] = max_clock as u8;
    block[10] = 1; // Range limits only. The virtual monitor lists discrete modes.
    block[11] = b'\n';
    if max_vertical > 255 {
        block[4] |= 1 << 1;
    }
    if max_horizontal > 255 {
        block[4] |= 1 << 3;
    }
    block[6] = (max_vertical - if max_vertical > 255 { 255 } else { 0 }) as u8;
    block[8] = (max_horizontal - if max_horizontal > 255 { 255 } else { 0 }) as u8;
}

fn populate_detailed_timing(edid_block: &mut [u8], info: &DisplayInfo) {
    assert_eq!(edid_block.len(), 18);

    // Detailed timings
    //
    // 18 Byte Descriptors - 72 Bytes
    // The 72 bytes in this section are divided into four data fields. Each of the four data fields
    // are 18 bytes in length. These 18 byte data fields shall contain either detailed timing data
    // as described in Section 3.10.2 or other types of data as described in Section 3.10.3. The
    // addresses and the contents of the four 18 byte descriptors are shown in Table 3.20.
    //
    // We leave the bottom 6 bytes of this block purposefully empty.
    let horizontal_blanking_lsb: u8 = (info.horizontal_blanking & 0xFF) as u8;
    let horizontal_blanking_msb: u8 = ((info.horizontal_blanking >> 8) & 0x0F) as u8;

    let vertical_blanking_lsb: u8 = (info.vertical_blanking & 0xFF) as u8;
    let vertical_blanking_msb: u8 = ((info.vertical_blanking >> 8) & 0x0F) as u8;

    // The pixel clock is what controls the refresh timing information.
    //
    // The formula for getting refresh rate out of this value is:
    //   refresh_rate = clk * 10000 / (htotal * vtotal)
    // Solving for clk:
    //   clk = (refresh_rate * htotal * votal) / 10000
    //
    // where:
    //   clk - The setting here
    //   vtotal - Total lines
    //   htotal - Total pixels per line
    //
    // Value here is pixel clock + 10,000, in 10khz steps.
    //
    // Pseudocode of kernel logic for vrefresh:
    //    vtotal := mode->vtotal;
    //    calc_val := (clock * 1000) / htotal
    //    refresh := (calc_val + vtotal / 2) / vtotal
    //    if flags & INTERLACE: refresh *= 2
    //    if flags & DBLSCAN: refresh /= 2
    //    if vscan > 1: refresh /= vscan
    //
    // Round to nearest 100khz. `DisplayInfo::fit_pixel_clock` already made sure the value fits
    // in the u16 field; the clamp only guards the rounding from pushing 65535 past the top.
    let clock = info.encoded_pixel_clock_10khz();
    edid_block[0..2].copy_from_slice(&clock.to_le_bytes());

    let width_lsb: u8 = (info.width() & 0xFF) as u8;
    let width_msb: u8 = ((info.width() >> 8) & 0x0F) as u8;

    // Horizointal Addressable Video in pixels.
    edid_block[2] = width_lsb;
    // Horizontal blanking in pixels.
    edid_block[3] = horizontal_blanking_lsb;
    // Upper bits of the two above vals.
    edid_block[4] = horizontal_blanking_msb | (width_msb << 4);

    let vertical_active: u32 = info.height();
    let vertical_active_lsb: u8 = (vertical_active & 0xFF) as u8;
    let vertical_active_msb: u8 = ((vertical_active >> 8) & 0x0F) as u8;

    // Vertical addressable video in *lines*
    edid_block[5] = vertical_active_lsb;
    // Vertical blanking in lines
    edid_block[6] = vertical_blanking_lsb;
    // Sigbits of the above.
    edid_block[7] = vertical_blanking_msb | (vertical_active_msb << 4);

    let horizontal_front_lsb: u8 = (info.horizontal_front & 0xFF) as u8; // least sig 8 bits
    let horizontal_front_msb: u8 = ((info.horizontal_front >> 8) & 0x03) as u8; // most sig 2 bits
    let horizontal_sync_lsb: u8 = (info.horizontal_sync & 0xFF) as u8; // least sig 8 bits
    let horizontal_sync_msb: u8 = ((info.horizontal_sync >> 8) & 0x03) as u8; // most sig 2 bits

    let vertical_front_lsb: u8 = (info.vertical_front & 0x0F) as u8; // least sig 4 bits
    let vertical_front_msb: u8 = ((info.vertical_front >> 4) & 0x03) as u8; // most sig 2 bits
    let vertical_sync_lsb: u8 = (info.vertical_sync & 0x0F) as u8; // least sig 4 bits
    let vertical_sync_msb: u8 = ((info.vertical_sync >> 4) & 0x03) as u8; // most sig 2 bits

    // Horizontal front porch in pixels.
    edid_block[8] = horizontal_front_lsb;
    // Horizontal sync pulse width in pixels.
    edid_block[9] = horizontal_sync_lsb;
    // LSB of vertical front porch and sync pulse
    edid_block[10] = vertical_sync_lsb | (vertical_front_lsb << 4);
    // Upper 2 bits of these values.
    edid_block[11] = vertical_sync_msb
        | (vertical_front_msb << 2)
        | (horizontal_sync_msb << 4)
        | (horizontal_front_msb << 6);

    let width_millimeters_lsb: u8 = (info.width_millimeters & 0xFF) as u8; // least sig 8 bits
    let width_millimeters_msb: u8 = ((info.width_millimeters >> 8) & 0xF) as u8; // most sig 4 bits

    let height_millimeters_lsb: u8 = (info.height_millimeters & 0xFF) as u8; // least sig 8 bits
    let height_millimeters_msb: u8 = ((info.height_millimeters >> 8) & 0xF) as u8; // most sig 4 bits

    edid_block[12] = width_millimeters_lsb;
    edid_block[13] = height_millimeters_lsb;
    edid_block[14] = height_millimeters_msb | (width_millimeters_msb << 4);

    // Signal definitions: digital separate sync, positive h/v polarity (same as a real digital
    // panel and QEMU's generator). A zero here means "analog composite sync", which newer guest
    // kernels reject outright -- dropping this (the preferred!) mode from the connector's list,
    // so the guest falls back to whichever standard timing is largest and renders at the wrong
    // aspect ratio.
    edid_block[17] = 0x1E;
}

// The EDID header. This is defined by the EDID spec.
fn populate_header(edid: &mut [u8]) {
    edid[0] = 0x00;
    edid[1] = 0xFF;
    edid[2] = 0xFF;
    edid[3] = 0xFF;
    edid[4] = 0xFF;
    edid[5] = 0xFF;
    edid[6] = 0xFF;
    edid[7] = 0x00;

    let manufacturer_name: [char; 3] = ['G', 'G', 'L'];
    // 00001 -> A, 00010 -> B, etc
    let manufacturer_id: u16 = manufacturer_name
        .iter()
        .map(|c| (*c as u8 - b'A' + 1) & 0x1F)
        .fold(0u16, |res, lsb| (res << 5) | (lsb as u16));
    edid[8..10].copy_from_slice(&manufacturer_id.to_be_bytes());

    let manufacture_product_id: u16 = 0x0D7D;
    edid[10..12].copy_from_slice(&manufacture_product_id.to_le_bytes());

    edid[12..16].copy_from_slice(&DISPLAY_SERIAL_NUMBER.to_le_bytes());

    let manufacture_week: u8 = 8;
    edid[16] = manufacture_week;

    let manufacture_year: u32 = 2022;
    edid[17] = (manufacture_year - 1990u32) as u8;
}

// The standard timings are 8 timing modes with a lower priority (and different data format)
// than the 4 detailed timing modes.
fn populate_standard_timings(edid: &mut [u8]) -> VirtioGpuResult {
    let resolutions = [
        Resolution::new(1920, 1080),
        Resolution::new(1280, 720),
        Resolution::new(1600, 900),
        Resolution::new(1920, 1200),
        Resolution::new(1680, 1050),
        Resolution::new(1440, 900),
        Resolution::new(1280, 1024),
        Resolution::new(800, 600),
    ];

    // Index 0 is horizontal pixels / 8 - 31
    // Index 1 is the aspect ratio in bits 7:6 and the refresh_rate - 60 in bits 5:0 (so we are
    // setting the refresh field to 0 = 60 Hz, for now).
    for (index, r) in resolutions.iter().enumerate() {
        edid[0x26 + (index * 2)] = (r.width / 8 - 31) as u8;
        let ar_bits: u8 = match r.get_aspect_ratio() {
            (8, 5) => 0x0,
            (4, 3) => 0x1,
            (5, 4) => 0x2,
            (16, 9) => 0x3,
            (x, y) => return Err(ErrEdid(format!("Unsupported aspect ratio: {} {}", x, y))),
        };
        // The aspect ratio lives in the TOP two bits; writing it to the low bits (a former bug)
        // declares every entry as 16:10 with a bogus 61-63 Hz refresh, which turns the whole
        // list into phantom modes (e.g. 1856x1160) the host never meant to advertise.
        edid[0x27 + (index * 2)] = ar_bits << 6;
    }
    Ok(OkNoData)
}

// Per the EDID spec, needs to be 1 and 4.
fn populate_edid_version(edid: &mut [u8]) {
    edid[18] = 1;
    edid[19] = 4;
}

// Video input definition (byte 20) and feature support (byte 24). We are a digital display (the
// detailed timing also declares digital separate sync) and the first detailed timing block is the
// native/preferred mode -- stating it explicitly keeps EDID 1.3-era parsers on the same page as
// the EDID 1.4 "first detailed timing is preferred" rule.
fn populate_input_and_features(edid: &mut [u8]) {
    edid[20] = 0x80; // digital input, bit depth/interface undefined
    edid[24] = 0x02; // preferred timing mode includes the native timing
}

fn populate_size(edid: &mut [u8], info: &DisplayInfo) {
    edid[21] = info.width_centimeters();
    edid[22] = info.height_centimeters();
}

fn calculate_checksum(edid: &mut [u8]) {
    let mut checksum: u8 = 0;
    for byte in edid.iter().take(EDID_DATA_LENGTH - 1) {
        checksum = checksum.wrapping_add(*byte);
    }

    if checksum != 0 {
        checksum = 255 - checksum + 1;
    }

    edid[127] = checksum;
}

#[test]
fn portrait_timing_has_valid_sync() {
    let mut info = DisplayInfo::new(&GpuDisplayParameters::default());
    info.resolution = Resolution::new(1280, 720);
    let Ok(OkEdid(block)) = EdidBytes::new(&info) else {
        panic!("missing EDID");
    };
    let timing = &block.as_bytes()[108..126];
    assert_eq!(u16::from(timing[2]) | (u16::from(timing[4] & 0xf0) << 4), 720);
    assert_eq!(u16::from(timing[5]) | (u16::from(timing[7] & 0xf0) << 4), 1280);
    assert_ne!((timing[10] & 15) | ((timing[11] & 3) << 4), 0);
    assert_eq!(block.as_bytes().iter().copied().fold(0u8, u8::wrapping_add), 0);
}
