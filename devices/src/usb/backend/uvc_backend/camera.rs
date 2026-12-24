// Copyright 2026 The crosvm Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! Host camera capture for the virtual UVC camera.
//!
//! On Android this delegates all Camera2 NDK access (`libcamera2ndk`,
//! `libmediandk`, `libbinder_ndk` thread pool, metadata tags, and capture
//! callbacks) to the in-repo [`android_camera`] crate. Non-Android targets
//! compile a lightweight no-op stub.

use std::sync::Arc;
use std::sync::Condvar;
use std::sync::Mutex;
use std::sync::OnceLock;
use std::time::Instant;

use base::info;

use crate::usb::backend::uvc_backend::descriptors;

/// How many host cameras one VM can expose as UVC devices.
pub const CAMERA_SLOTS: usize = 2;

/// Stream parameters negotiated by the guest via UVC COMMIT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StreamConfig {
    pub width: u16,
    pub height: u16,
    pub fps: i32,
}

/// Callback fired whenever a new JPEG frame is stored for a camera slot.
pub type FrameWakeCallback = Arc<dyn Fn() + Send + Sync>;

struct FrameSlot {
    seq: u64,
    frame: Option<Arc<Vec<u8>>>,
}

impl FrameSlot {
    const fn new() -> Self {
        Self {
            seq: 0,
            frame: None,
        }
    }
}

/// Newest JPEG frame and monotonic sequence number per camera slot.
static LATEST_FRAME: [Mutex<FrameSlot>; CAMERA_SLOTS] =
    [const { Mutex::new(FrameSlot::new()) }; CAMERA_SLOTS];

/// Wake callbacks registered by [`UvcDevice`] instances to drain parked bulk IN
/// transfers when a new frame arrives.
static FRAME_WAKE: [Mutex<Option<FrameWakeCallback>>; CAMERA_SLOTS] =
    [const { Mutex::new(None) }; CAMERA_SLOTS];

#[cfg_attr(not(target_os = "android"), allow(dead_code))]
struct SlotControl {
    wanted: Option<StreamConfig>,
    generation: u64,
    last_activity: Option<Instant>,
    pending_in: bool,
}

impl SlotControl {
    fn new() -> Self {
        Self {
            wanted: None,
            generation: 0,
            last_activity: None,
            pending_in: false,
        }
    }
}

static SLOT_CONTROLS: OnceLock<[(Mutex<SlotControl>, Condvar); CAMERA_SLOTS]> = OnceLock::new();

fn slot_control(camera_slot: usize) -> &'static (Mutex<SlotControl>, Condvar) {
    let controls = SLOT_CONTROLS.get_or_init(|| {
        std::array::from_fn(|_| (Mutex::new(SlotControl::new()), Condvar::new()))
    });
    &controls[camera_slot_of(camera_slot)]
}

/// Clamps a slot index coming from outside this module.
fn camera_slot_of(camera_slot: usize) -> usize {
    camera_slot.min(CAMERA_SLOTS - 1)
}

/// Registers or clears the callback invoked whenever a new frame is stored for
/// `camera_slot`.
pub fn set_frame_wake(camera_slot: usize, wake: Option<FrameWakeCallback>) {
    let index = camera_slot_of(camera_slot);
    if let Ok(mut slot) = FRAME_WAKE[index].lock() {
        *slot = wake;
    }
}

/// Returns the newest frame of `camera_slot` only if its sequence number
/// differs from `last_seq`, avoiding any clone when no newer frame is ready.
pub fn take_latest_frame_if_newer(
    camera_slot: usize,
    last_seq: u64,
) -> Option<(u64, Arc<Vec<u8>>)> {
    let index = camera_slot_of(camera_slot);
    let slot = LATEST_FRAME[index].lock().ok()?;
    if slot.seq == 0 || slot.seq == last_seq {
        return None;
    }
    let frame = slot.frame.as_ref()?;
    Some((slot.seq, Arc::clone(frame)))
}

#[cfg(target_os = "android")]
fn store_frame(camera_slot: usize, frame: Vec<u8>) {
    let index = camera_slot_of(camera_slot);
    if let Ok(mut slot) = LATEST_FRAME[index].lock() {
        let next_seq = slot.seq.wrapping_add(1);
        slot.seq = if next_seq == 0 { 1 } else { next_seq };
        slot.frame = Some(Arc::new(frame));
    }
    let wake = FRAME_WAKE[index]
        .lock()
        .ok()
        .and_then(|guard| guard.clone());
    if let Some(cb) = wake {
        cb();
    }
}

#[cfg(target_os = "android")]
fn clear_frame(camera_slot: usize) {
    let index = camera_slot_of(camera_slot);
    if let Ok(mut slot) = LATEST_FRAME[index].lock() {
        slot.frame = None;
    }
}

/// Called by the UVC device when the guest starts, reconfigures, or stops
/// streaming.
pub fn set_streaming(camera_slot: usize, config: Option<StreamConfig>) {
    let (lock, cond) = slot_control(camera_slot);
    if let Ok(mut ctrl) = lock.lock() {
        if ctrl.wanted != config {
            ctrl.generation = ctrl.generation.wrapping_add(1);
            ctrl.wanted = config;
        }
        if config.is_some() {
            ctrl.last_activity = Some(Instant::now());
        } else {
            ctrl.pending_in = false;
            info!("uvc: camera {camera_slot} stopped streaming");
        }
        cond.notify_all();
    }
}

/// Records bulk IN activity so an idle guest eventually releases the camera.
pub fn touch_activity(camera_slot: usize) {
    let (lock, _) = slot_control(camera_slot);
    if let Ok(mut ctrl) = lock.lock() {
        ctrl.last_activity = Some(Instant::now());
    }
}

/// Tracks whether the guest currently has bulk IN transfers parked waiting for
/// frames, so a slow camera open does not trip the idle-release timer.
pub fn set_pending_in(camera_slot: usize, pending: bool) {
    let (lock, cond) = slot_control(camera_slot);
    if let Ok(mut ctrl) = lock.lock() {
        ctrl.pending_in = pending;
        if pending {
            ctrl.last_activity = Some(Instant::now());
            cond.notify_all();
        }
    }
}

/// Returns the frame sizes `(width, height)` that should be advertised in the
/// UVC descriptors for `requested`, aligned with what the host camera supports.
#[cfg(target_os = "android")]
pub fn supported_frames(camera_slot: usize, requested: &str) -> Vec<(u16, u16)> {
    android::supported_frames(camera_slot, requested)
}

#[cfg(not(target_os = "android"))]
pub fn supported_frames(_camera_slot: usize, _requested: &str) -> Vec<(u16, u16)> {
    descriptors::DEFAULT_FRAMES.to_vec()
}

/// Spawns the background thread that streams frames into [`LATEST_FRAME`] while
/// the guest is streaming.
#[cfg(target_os = "android")]
pub fn spawn_camera(camera_slot: usize, camera_id: String) {
    let _ = std::thread::Builder::new()
        .name(format!("uvc-camera-{camera_slot}"))
        .spawn(move || {
            android::start_capture(camera_slot, camera_id);
        });
}

#[cfg(not(target_os = "android"))]
pub fn spawn_camera(_camera_slot: usize, _camera_id: String) {}

#[cfg(target_os = "android")]
mod android {
    use std::sync::atomic::AtomicBool;
    use std::sync::atomic::Ordering;
    use std::time::Duration;

    use android_camera::AeMode;
    use android_camera::Camera;
    use android_camera::CameraInfo;
    use android_camera::DeviceState;
    use android_camera::Frame;
    use android_camera::LensFacing;
    use android_camera::RequestUpdate;
    use android_camera::AIMAGE_FORMAT_JPEG;
    use android_camera::AIMAGE_FORMAT_YUV_420_888;
    use base::warn;

    use super::*;

    /// Hardware JPEG quality requested from the camera HAL.
    const HW_JPEG_QUALITY: u8 = 65;
    /// Software JPEG fallback quality when the camera only offers YUV for the
    /// negotiated size.
    const SW_JPEG_QUALITY: u8 = 75;
    /// Queue depth for `AImageReader` (>= 3 so `acquireLatestImage` can drop
    /// stale frames without stalling the camera).
    const READER_MAX_IMAGES: i32 = 4;
    /// Release the host camera if the guest stops submitting bulk IN URBs for
    /// this long without sending a stop control request.
    const IDLE_RELEASE_TIMEOUT: Duration = Duration::from_secs(3);

    fn select_camera<'a>(
        cameras: &'a [CameraInfo],
        camera_slot: usize,
        requested: &str,
    ) -> Option<&'a CameraInfo> {
        let want = requested.trim().to_ascii_lowercase();
        match want.as_str() {
            "" => cameras.get(camera_slot),
            "back" | "rear" => cameras
                .iter()
                .find(|c| c.facing == LensFacing::Back)
                .or_else(|| cameras.first()),
            "front" | "selfie" => cameras
                .iter()
                .find(|c| c.facing == LensFacing::Front)
                .or_else(|| cameras.iter().find(|c| c.id == "1"))
                .or_else(|| cameras.get(1)),
            other => cameras
                .iter()
                .find(|c| c.id == other)
                .or_else(|| other.parse::<usize>().ok().and_then(|i| cameras.get(i)))
                .or_else(|| cameras.get(camera_slot)),
        }
    }

    pub(super) fn supported_frames(camera_slot: usize, requested: &str) -> Vec<(u16, u16)> {
        let cameras = match android_camera::list_cameras() {
            Ok(list) => list,
            Err(e) => {
                warn!("uvc: list_cameras failed while building descriptors: {e}");
                return descriptors::DEFAULT_FRAMES.to_vec();
            }
        };
        let Some(info) = select_camera(&cameras, camera_slot, requested) else {
            return descriptors::DEFAULT_FRAMES.to_vec();
        };

        // Prefer sizes supported directly in hardware JPEG, falling back to YUV.
        let mut matched: Vec<(u16, u16)> = descriptors::DEFAULT_FRAMES
            .iter()
            .copied()
            .filter(|&(w, h)| info.jpeg_sizes.contains(&(w as i32, h as i32)))
            .collect();
        if matched.is_empty() {
            matched = descriptors::DEFAULT_FRAMES
                .iter()
                .copied()
                .filter(|&(w, h)| info.yuv_sizes.contains(&(w as i32, h as i32)))
                .collect();
        }
        if !matched.is_empty() {
            return matched;
        }

        // Camera offers none of the standard sizes: pick up to 3 even sizes up
        // to 1920x1080 so advertised and captured sizes still match exactly.
        let source = if !info.jpeg_sizes.is_empty() {
            &info.jpeg_sizes
        } else {
            &info.yuv_sizes
        };
        let mut fallback: Vec<(u16, u16)> = source
            .iter()
            .copied()
            .filter(|&(w, h)| w > 0 && h > 0 && w <= 1920 && h <= 1080 && w % 2 == 0 && h % 2 == 0)
            .take(3)
            .map(|(w, h)| (w as u16, h as u16))
            .collect();
        fallback.sort_unstable_by_key(|&(w, h)| (w as u32) * (h as u32));
        if fallback.is_empty() {
            descriptors::DEFAULT_FRAMES.to_vec()
        } else {
            fallback
        }
    }

    fn wanted_stream(camera_slot: usize) -> Option<(u64, StreamConfig)> {
        let (lock, _) = slot_control(camera_slot);
        let ctrl = lock.lock().ok()?;
        let cfg = ctrl.wanted?;
        if ctrl.pending_in {
            return Some((ctrl.generation, cfg));
        }
        let active = ctrl
            .last_activity
            .map(|at| at.elapsed() < IDLE_RELEASE_TIMEOUT)
            .unwrap_or(false);
        active.then_some((ctrl.generation, cfg))
    }

    fn wait_for_stream(camera_slot: usize) -> (u64, StreamConfig) {
        let (lock, cond) = slot_control(camera_slot);
        let mut ctrl = lock.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if let Some(cfg) = ctrl.wanted {
                let active = ctrl.pending_in
                    || ctrl
                        .last_activity
                        .map(|at| at.elapsed() < IDLE_RELEASE_TIMEOUT)
                        .unwrap_or(false);
                if active {
                    return (ctrl.generation, cfg);
                }
            }
            let (guard, _) = cond
                .wait_timeout(ctrl, Duration::from_secs(1))
                .unwrap_or_else(|e| e.into_inner());
            ctrl = guard;
        }
    }

    /// Selects a supported `CONTROL_AE_TARGET_FPS_RANGE` matching `target_fps`.
    fn choose_fps_range(ranges: &[(i32, i32)], target_fps: i32) -> Option<(i32, i32)> {
        if ranges.is_empty() {
            return None;
        }
        // Prefer ranges whose max matches target_fps (highest min first for steady rate).
        if let Some(&best) = ranges
            .iter()
            .filter(|&&(_, max)| max == target_fps)
            .max_by_key(|&&(min, _)| min)
        {
            return Some(best);
        }
        // Otherwise the highest max <= target_fps, or the highest range available.
        ranges
            .iter()
            .filter(|&&(_, max)| max <= target_fps)
            .max_by_key(|&&(min, max)| (max, min))
            .copied()
            .or_else(|| ranges.iter().max_by_key(|&&(min, max)| (max, min)).copied())
    }

    /// Drops APP0-APP15 and COM metadata segments (e.g. multi-hundred-KB EXIF
    /// blobs) from a hardware-encoded JPEG before sending it over USB.
    fn slim_jpeg(data: &[u8]) -> Vec<u8> {
        if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
            return data.to_vec();
        }
        let mut out = Vec::with_capacity(data.len());
        out.extend_from_slice(&data[0..2]);
        let mut index = 2;
        while index + 3 < data.len() {
            if data[index] != 0xFF {
                out.extend_from_slice(&data[index..]);
                return out;
            }
            let marker = data[index + 1];
            if marker == 0xDA {
                out.extend_from_slice(&data[index..]);
                return out;
            }
            let length = ((data[index + 2] as usize) << 8) | data[index + 3] as usize;
            if length < 2 || index + 2 + length > data.len() {
                return data.to_vec();
            }
            if !matches!(marker, 0xE0..=0xEF | 0xFE) {
                out.extend_from_slice(&data[index..index + 2 + length]);
            }
            index += 2 + length;
        }
        out
    }

    fn copy_plane(frame: &Frame<'_>, index: usize, width: usize, height: usize) -> Option<Vec<u8>> {
        let plane = frame.planes.get(index)?;
        let source = frame.plane_data(index);
        if plane.row_stride <= 0 || plane.pixel_stride <= 0 || source.is_empty() {
            return None;
        }
        let row_stride = plane.row_stride as usize;
        let pixel_stride = plane.pixel_stride as usize;
        if pixel_stride == 1 && row_stride == width && source.len() >= width * height {
            return Some(source[..width * height].to_vec());
        }
        let mut packed = vec![0u8; width * height];
        for y in 0..height {
            for x in 0..width {
                let offset = y * row_stride + x * pixel_stride;
                if offset < source.len() {
                    packed[y * width + x] = source[offset];
                }
            }
        }
        Some(packed)
    }

    fn encode_frame(frame: &Frame<'_>, hw_jpeg: bool, log_first: bool) -> Option<Vec<u8>> {
        if hw_jpeg {
            if frame.planes.is_empty() {
                return None;
            }
            let raw = frame.plane_data(0);
            if raw.is_empty() {
                return None;
            }
            let slim = slim_jpeg(raw);
            if log_first {
                info!(
                    "uvc: capture jpeg {}x{} raw={} slim={} bytes",
                    frame.width,
                    frame.height,
                    raw.len(),
                    slim.len()
                );
            }
            return Some(slim);
        }

        if frame.width <= 0 || frame.height <= 0 || frame.planes.len() < 3 {
            return None;
        }
        let width = frame.width as usize;
        let height = frame.height as usize;
        let y = copy_plane(frame, 0, width, height)?;
        let u = copy_plane(frame, 1, width / 2, height / 2)?;
        let v = copy_plane(frame, 2, width / 2, height / 2)?;
        crate::usb::backend::uvc_backend::jpeg::encode_yuv420(
            width,
            height,
            SW_JPEG_QUALITY,
            &y,
            width,
            &u,
            width / 2,
            &v,
            width / 2,
        )
    }

    pub(super) fn start_capture(camera_slot: usize, requested: String) {
        let cameras = match android_camera::list_cameras() {
            Ok(list) => list,
            Err(e) => {
                warn!("uvc: camera {camera_slot} list_cameras failed: {e}");
                return;
            }
        };
        let ids: Vec<&str> = cameras.iter().map(|c| c.id.as_str()).collect();
        let Some(info) = select_camera(&cameras, camera_slot, &requested).cloned() else {
            warn!(
                "uvc: camera {camera_slot} has no host camera (requested={requested:?}, available={ids:?})"
            );
            return;
        };
        info!(
            "uvc: camera {camera_slot} ready (host id={} facing={:?} available={ids:?})",
            info.id, info.facing
        );

        loop {
            let (generation, config) = wait_for_stream(camera_slot);
            stream_once(camera_slot, &info, generation, config);
            clear_frame(camera_slot);
            // Brief pause before retrying if the stream is still wanted after an
            // error or disconnect.
            if wanted_stream(camera_slot) == Some((generation, config)) {
                std::thread::sleep(Duration::from_millis(200));
            }
        }
    }

    fn stream_once(
        camera_slot: usize,
        info: &CameraInfo,
        generation: u64,
        config: StreamConfig,
    ) {
        let req_size = (config.width as i32, config.height as i32);
        let (format, hw_jpeg) = if info.jpeg_sizes.contains(&req_size) {
            (AIMAGE_FORMAT_JPEG, true)
        } else if info.yuv_sizes.contains(&req_size) {
            (AIMAGE_FORMAT_YUV_420_888, false)
        } else {
            warn!(
                "uvc: camera {} does not support requested {}x{}",
                info.id, config.width, config.height
            );
            return;
        };

        let mut initial = RequestUpdate::new().ae_mode(AeMode::On);
        if let Some((min_fps, max_fps)) = choose_fps_range(&info.fps_ranges, config.fps) {
            initial = initial.fps_range(min_fps, max_fps);
        }
        if hw_jpeg {
            initial = initial
                .jpeg_quality(HW_JPEG_QUALITY)
                .jpeg_thumbnail_size(0, 0);
        }

        let device_lost = Arc::new(AtomicBool::new(false));
        let mut camera = None;
        for attempt in 0..10 {
            if wanted_stream(camera_slot) != Some((generation, config)) {
                return;
            }
            let lost_flag = Arc::clone(&device_lost);
            let on_state = Box::new(move |state: DeviceState| {
                warn!("uvc: camera {camera_slot} device state: {state:?}");
                lost_flag.store(true, Ordering::Release);
            });
            match Camera::open_format(
                &info.id,
                req_size.0,
                req_size.1,
                format,
                READER_MAX_IMAGES,
                Some(on_state),
                None,
                &initial,
            ) {
                Ok(cam) => {
                    camera = Some(cam);
                    break;
                }
                Err(e) => {
                    if attempt == 0 || attempt == 9 {
                        warn!(
                            "uvc: camera {} open {}x{} (jpeg={hw_jpeg}) attempt {} failed: {e}",
                            info.id,
                            req_size.0,
                            req_size.1,
                            attempt + 1
                        );
                    }
                    std::thread::sleep(Duration::from_millis(500));
                }
            }
        }
        let Some(camera) = camera else {
            return;
        };
        info!(
            "uvc: camera {} streaming {}x{} @ {}fps (hw_jpeg={hw_jpeg})",
            info.id, config.width, config.height, config.fps
        );

        let mut frames = 0u64;
        let mut last_frame = Instant::now();
        let mut stats_frames = 0u64;
        let mut stats_bytes = 0u64;
        let mut stats_at = Instant::now();

        loop {
            if device_lost.load(Ordering::Acquire) {
                info!("uvc: camera {} lost, releasing", info.id);
                break;
            }
            if wanted_stream(camera_slot) != Some((generation, config)) {
                info!("uvc: camera {} releasing (stream stopped or reconfigured)", info.id);
                break;
            }

            match camera.next_frame_latest(Duration::from_millis(100)) {
                Ok(Some(frame)) => {
                    if let Some(jpeg) = encode_frame(&frame, hw_jpeg, frames == 0) {
                        frames += 1;
                        let size = jpeg.len();
                        last_frame = Instant::now();
                        store_frame(camera_slot, jpeg);
                        stats_frames += 1;
                        stats_bytes += size as u64;
                        if frames == 1 || frames % 300 == 0 {
                            info!("uvc: camera {} frame {frames} jpeg={size} bytes", info.id);
                        }
                        let elapsed = stats_at.elapsed().as_secs_f64();
                        if elapsed >= 5.0 {
                            info!(
                                "uvc: camera {} stats fps={:.1} avg_frame={} bytes",
                                info.id,
                                stats_frames as f64 / elapsed,
                                stats_bytes / stats_frames.max(1),
                            );
                            stats_frames = 0;
                            stats_bytes = 0;
                            stats_at = Instant::now();
                        }
                    }
                }
                Ok(None) => {
                    if last_frame.elapsed() > Duration::from_secs(5) {
                        warn!("uvc: camera {} no frames for 5s, reopening", info.id);
                        break;
                    }
                }
                Err(e) => {
                    warn!("uvc: camera {} frame acquire failed: {e}", info.id);
                    break;
                }
            }
        }
        info!("uvc: camera {} released", info.id);
    }
}
