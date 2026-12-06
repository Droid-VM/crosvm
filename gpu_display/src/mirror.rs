// Copyright 2026 DroidVM contributors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! One screen, several sinks: a presenter that paces the guest and network taps beside it.
//!
//! The `GpuDisplay` the producer talks to stays the presenter's. Taps are further `GpuDisplay`s
//! hanging off it, each with its own surfaces and imports, and every call the producer makes on
//! the presenter is repeated on them with the ids translated. Doing it here rather than in the
//! producer is what leaves virtio-gpu's flush paths and the simplefb loop untouched: they still
//! see one display.
//!
//! The rules that make it safe to put a network sink beside the one that paces the guest:
//!
//! * Only the presenter's answers reach the producer: `next_buffer_in_use`, the flip completion
//!   fence, `close_requested`. A tap that is busy or slow drops its frame; it never holds the
//!   guest back.
//! * Taps are fed BEFORE the presenter flips. The VNC and WebRTC sinks have finished reading the
//!   source when `flip_to`/`present_frame` returns, so once the presenter's flip is issued nothing
//!   of the taps still references the guest's buffer.
//! * A sink nobody is watching is skipped, presenter included. The CPU bytes then go straight to a
//!   tap's framebuffer, so a screen watched only over the network costs one copy, not two.
//! * A tap's runtime failure removes that tap and nothing else.

use std::collections::BTreeMap;

use anyhow::anyhow;
use base::warn;
use base::VolatileSlice;
use sync::Waitable;

use crate::Damage;
use crate::DisplayEventToken;
use crate::DisplayExternalResourceImport;
use crate::GpuDisplay;
use crate::GpuDisplayFramebuffer;
use crate::GpuDisplayResult;
use crate::PresentOutcome;
use crate::ScanoutFrame;

/// One extra sink bound to the same screen as the display that owns it.
pub(crate) struct DisplayTap {
    name: String,
    display: GpuDisplay,
    /// Presenter surface id -> this tap's surface id.
    surfaces: BTreeMap<u32, u32>,
    /// Presenter import id -> this tap's import id.
    imports: BTreeMap<u32, u32>,
    flip_failures: u64,
}

/// Which sink handed out the framebuffer the producer is writing into.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Source {
    Presenter,
    Tap(usize),
}

/// A framebuffer handed out by `framebuffer()` and not flipped yet.
///
/// Raw parts rather than the `GpuDisplayFramebuffer`, whose borrow ends when `framebuffer()`
/// returns. The memory stays valid until that sink's `flip`: the Android sink keeps its window
/// buffer locked until then, the network sinks own theirs outright. It cannot be fetched again at
/// flip time instead -- a second `framebuffer()` on the Android sink locks the NEXT window buffer.
struct HandedOut {
    source: Source,
    ptr: *mut u8,
    len: usize,
    stride: u32,
    bytes_per_pixel: u32,
    fourcc: u32,
}

#[derive(Default)]
pub(crate) struct DisplayMirror {
    /// `None` once a tap has failed; the slot stays so the event tokens keep their index.
    taps: Vec<Option<DisplayTap>>,
    handed_out: BTreeMap<u32, HandedOut>,
    /// Presenter surface id -> (width, height), for describing a handed-out framebuffer as a frame.
    sizes: BTreeMap<u32, (u32, u32)>,
    /// (has_consumer, consumer_generation) per sink as last seen by `take_consumer_arrival`:
    /// index 0 is the presenter, then the taps in order.
    seen: Vec<(bool, u64)>,
}

impl DisplayMirror {
    pub(crate) fn is_active(&self) -> bool {
        self.taps.iter().any(Option::is_some)
    }
}

impl GpuDisplay {
    /// Binds `tap` to this display's screen: from now on every frame this display is given is also
    /// offered to `tap` whenever something is watching it. `name` is only for the log.
    ///
    /// Must be called before the first surface is created, which is when the producer starts
    /// talking to the display; a tap added later would have no surface to put frames on.
    pub fn add_tap(&mut self, name: &str, tap: GpuDisplay) -> GpuDisplayResult<()> {
        if !self.surfaces.is_empty() {
            warn!("display tap {name} added after surfaces were created; it shows nothing");
        }
        let tap_index = self.mirror.taps.len() as u32;
        self.wait_ctx.add(&tap, DisplayEventToken::Tap { tap_index })?;
        self.mirror.taps.push(Some(DisplayTap {
            name: name.to_string(),
            display: tap,
            surfaces: BTreeMap::new(),
            imports: BTreeMap::new(),
            flip_failures: 0,
        }));
        base::info!("display: {name} mirrors this screen as a tap");
        Ok(())
    }

    pub(crate) fn drop_tap(&mut self, index: usize, why: &str) {
        if let Some(tap) = self.mirror.taps.get_mut(index).and_then(Option::take) {
            let _ = self.wait_ctx.delete(&tap.display);
            base::error!("display tap {} removed: {}", tap.name, why);
        }
    }

    pub(crate) fn dispatch_tap_events(&mut self, index: usize) {
        let result = match self.mirror.taps.get_mut(index) {
            Some(Some(tap)) => tap.display.dispatch_events(),
            _ => return,
        };
        if let Err(e) = result {
            self.drop_tap(index, &format!("dispatching its events failed: {e}"));
        }
    }

    /// Whether any sink of this screen -- presenter or tap -- has someone watching.
    pub(crate) fn any_consumer(&self) -> bool {
        self.inner.has_consumer()
            || self
                .mirror
                .taps
                .iter()
                .flatten()
                .any(|t| t.display.has_consumer())
    }

    /// Every sink's generation and consumer flag folded into one number that moves whenever any
    /// of them does. See `DisplayT::consumer_generation`.
    pub(crate) fn mirrored_consumer_generation(&self) -> u64 {
        let mut h = self.inner.consumer_generation() ^ (self.inner.has_consumer() as u64);
        for tap in self.mirror.taps.iter().flatten() {
            h = h.wrapping_mul(0x0100_0000_01b3)
                ^ tap.display.consumer_generation()
                ^ ((tap.display.has_consumer() as u64) << 63);
        }
        h
    }

    /// Whether a consumer arrived at any sink since the last call: one went from nobody watching
    /// to somebody, or a watched sink's generation moved (a different client arrived).
    ///
    /// For a producer driven by the guest, which skips frames nobody watches and therefore has to
    /// present the current one again when that changes -- the guest may never flush again.
    pub fn take_consumer_arrival(&mut self) -> bool {
        let mut now = Vec::with_capacity(1 + self.mirror.taps.len());
        now.push((self.inner.has_consumer(), self.inner.consumer_generation()));
        for tap in &self.mirror.taps {
            now.push(match tap {
                Some(t) => (t.display.has_consumer(), t.display.consumer_generation()),
                None => (false, 0),
            });
        }
        let arrived = now.iter().enumerate().any(|(i, &(has, gen))| match self.mirror.seen.get(i) {
            Some(&(had, prev)) => has && (!had || gen != prev),
            None => has,
        });
        self.mirror.seen = now;
        arrived
    }

    /// Whether the CPU paths write to the presenter: when it is watched, or when nothing is (so a
    /// display with no consumer anywhere behaves exactly as it did before taps existed).
    fn presenter_wanted(&self) -> bool {
        self.inner.has_consumer()
            || !self
                .mirror
                .taps
                .iter()
                .flatten()
                .any(|t| t.display.has_consumer())
    }

    /// Indices of taps that are watched and have a surface for `surface_id`.
    fn watched_taps(&self, surface_id: u32) -> Vec<(usize, u32)> {
        self.mirror
            .taps
            .iter()
            .enumerate()
            .filter_map(|(i, t)| {
                let t = t.as_ref()?;
                if !t.display.has_consumer() {
                    return None;
                }
                Some((i, *t.surfaces.get(&surface_id)?))
            })
            .collect()
    }

    pub(crate) fn mirror_create_surface(
        &mut self,
        surface_id: u32,
        parent_surface_id: Option<u32>,
        scanout_id: Option<u32>,
        display_params: &vm_control::gpu::DisplayParameters,
        surf_type: crate::SurfaceType,
    ) {
        self.mirror
            .sizes
            .insert(surface_id, display_params.get_virtual_display_size());
        for tap in self.mirror.taps.iter_mut().flatten() {
            let parent = match parent_surface_id {
                Some(p) => match tap.surfaces.get(&p) {
                    Some(&tp) => Some(tp),
                    None => continue,
                },
                None => None,
            };
            match tap
                .display
                .create_surface(parent, scanout_id, display_params, surf_type)
            {
                Ok(tap_surface) => {
                    tap.surfaces.insert(surface_id, tap_surface);
                }
                Err(e) => warn!("display tap {}: creating a surface failed: {}", tap.name, e),
            }
        }
    }

    pub(crate) fn mirror_release_surface(&mut self, surface_id: u32) {
        self.mirror.sizes.remove(&surface_id);
        self.mirror.handed_out.remove(&surface_id);
        for tap in self.mirror.taps.iter_mut().flatten() {
            if let Some(tap_surface) = tap.surfaces.remove(&surface_id) {
                tap.display.release_surface(tap_surface);
            }
        }
    }

    /// Repeats a per-surface setting on every tap that has the surface. Errors are the tap's.
    pub(crate) fn mirror_each_surface(
        &mut self,
        surface_id: u32,
        mut f: impl FnMut(&mut GpuDisplay, u32) -> GpuDisplayResult<()>,
    ) {
        for tap in self.mirror.taps.iter_mut().flatten() {
            if let Some(&tap_surface) = tap.surfaces.get(&surface_id) {
                let _ = f(&mut tap.display, tap_surface);
            }
        }
    }

    pub(crate) fn mirror_next_buffer_in_use(&self, surface_id: u32) -> bool {
        self.presenter_wanted()
            && self
                .surfaces
                .get(&surface_id)
                .map(|s| s.next_buffer_in_use())
                .unwrap_or(false)
    }

    pub(crate) fn mirror_framebuffer(&mut self, surface_id: u32) -> Option<GpuDisplayFramebuffer> {
        // A framebuffer handed out and never flipped is abandoned by the producer; forget it.
        self.mirror.handed_out.remove(&surface_id);
        let source = if self.presenter_wanted() {
            Source::Presenter
        } else {
            match self.watched_taps(surface_id).first() {
                Some(&(i, _)) => Source::Tap(i),
                None => Source::Presenter,
            }
        };
        let (ptr, len, stride, bytes_per_pixel, fourcc) = {
            let fb = match source {
                Source::Presenter => self.surfaces.get_mut(&surface_id)?.framebuffer()?,
                Source::Tap(i) => {
                    let tap = self.mirror.taps[i].as_mut()?;
                    let tap_surface = *tap.surfaces.get(&surface_id)?;
                    tap.display.framebuffer(tap_surface)?
                }
            };
            (
                fb.framebuffer.as_mut_ptr(),
                fb.framebuffer.size(),
                fb.stride,
                fb.bytes_per_pixel,
                fb.fourcc,
            )
        };
        self.mirror.handed_out.insert(
            surface_id,
            HandedOut {
                source,
                ptr,
                len,
                stride,
                bytes_per_pixel,
                fourcc,
            },
        );
        Some(GpuDisplayFramebuffer::new(
            // SAFETY: the sink handed this memory out just above and keeps it valid until the
            // surface is flipped or released; the returned framebuffer borrows `self` mutably, so
            // neither can happen while it is alive.
            unsafe { VolatileSlice::from_raw_parts(ptr, len) },
            stride,
            bytes_per_pixel,
            fourcc,
        ))
    }

    pub(crate) fn mirror_flip(&mut self, surface_id: u32) {
        let Some(handed) = self.mirror.handed_out.remove(&surface_id) else {
            // Flipped without a framebuffer: nothing new to copy, only the flips to repeat.
            if let Some(surface) = self.surfaces.get_mut(&surface_id) {
                surface.flip();
            }
            for (i, tap_surface) in self.watched_taps(surface_id) {
                if let Some(tap) = self.mirror.taps[i].as_mut() {
                    tap.display.flip(tap_surface);
                }
            }
            return;
        };
        let (width, height) = self
            .mirror
            .sizes
            .get(&surface_id)
            .copied()
            .unwrap_or((handed.stride / handed.bytes_per_pixel.max(1), 0));
        // SAFETY: see `HandedOut`: the source sink keeps this memory valid until its flip below.
        let bytes = unsafe { std::slice::from_raw_parts(handed.ptr as *const u8, handed.len) };
        let frame = ScanoutFrame {
            bytes,
            stride: handed.stride,
            width,
            height,
            fourcc: handed.fourcc,
            damage: Damage::Full,
        };
        for (i, tap_surface) in self.watched_taps(surface_id) {
            if handed.source == Source::Tap(i) {
                continue;
            }
            if let Some(tap) = self.mirror.taps[i].as_mut() {
                let _ = tap.display.present_frame(tap_surface, &frame);
            }
        }
        if handed.source != Source::Presenter && self.inner.has_consumer() {
            let _ = self.present_frame_presenter(surface_id, &frame);
        }
        match handed.source {
            Source::Presenter => {
                if let Some(surface) = self.surfaces.get_mut(&surface_id) {
                    surface.flip();
                }
            }
            Source::Tap(i) => {
                if let Some(tap) = self.mirror.taps[i].as_mut() {
                    if let Some(&tap_surface) = tap.surfaces.get(&surface_id) {
                        tap.display.flip(tap_surface);
                    }
                }
            }
        }
    }

    pub(crate) fn mirror_present_frame(
        &mut self,
        surface_id: u32,
        frame: &ScanoutFrame,
    ) -> PresentOutcome {
        let mut flipped = false;
        let taps = self.watched_taps(surface_id);
        for &(i, tap_surface) in &taps {
            if let Some(tap) = self.mirror.taps[i].as_mut() {
                if let PresentOutcome::Flipped = tap.display.present_frame(tap_surface, frame) {
                    flipped = true;
                }
            }
        }
        if self.inner.has_consumer() || taps.is_empty() {
            if let PresentOutcome::Flipped = self.present_frame_presenter(surface_id, frame) {
                flipped = true;
            }
        }
        if flipped {
            PresentOutcome::Flipped
        } else {
            PresentOutcome::NoFramebuffer
        }
    }

    /// Imports into every tap first, then the presenter, all under the presenter's import id.
    /// One sink refusing fails the whole import, so the producer falls back to a CPU copy for
    /// everyone rather than leaving a tap with no way to get this resource's frames.
    pub(crate) fn mirror_import_resource(
        &mut self,
        surface_id: u32,
        resource: DisplayExternalResourceImport,
    ) -> anyhow::Result<u32> {
        let import_id = self.next_id;
        let mut done: Vec<usize> = Vec::new();
        let mut failure = None;
        for (i, slot) in self.mirror.taps.iter_mut().enumerate() {
            let Some(tap) = slot.as_mut() else { continue };
            let Some(&tap_surface) = tap.surfaces.get(&surface_id) else {
                failure = Some(anyhow!("display tap {} has no surface for this scanout", tap.name));
                break;
            };
            let copy = match reborrow_import(&resource) {
                Some(copy) => copy,
                None => {
                    failure = Some(anyhow!("display taps cannot import this kind of resource"));
                    break;
                }
            };
            match tap.display.import_resource(tap_surface, copy) {
                Ok(tap_import) => {
                    tap.imports.insert(import_id, tap_import);
                    done.push(i);
                }
                Err(e) => {
                    failure = Some(e.context(format!("display tap {}", tap.name)));
                    break;
                }
            }
        }
        let result = match failure {
            Some(e) => Err(e),
            None => self.inner.import_resource(import_id, surface_id, resource),
        };
        if let Err(e) = result {
            for i in done {
                self.mirror_release_tap_import(i, import_id, surface_id);
            }
            return Err(e);
        }
        self.next_id += 1;
        Ok(import_id)
    }

    fn mirror_release_tap_import(&mut self, index: usize, import_id: u32, surface_id: u32) {
        if let Some(Some(tap)) = self.mirror.taps.get_mut(index) {
            if let Some(tap_import) = tap.imports.remove(&import_id) {
                let tap_surface = tap.surfaces.get(&surface_id).copied().unwrap_or(0);
                tap.display.release_import(tap_import, tap_surface);
            }
        }
    }

    pub(crate) fn mirror_release_import(&mut self, import_id: u32, surface_id: u32) {
        for i in 0..self.mirror.taps.len() {
            self.mirror_release_tap_import(i, import_id, surface_id);
        }
    }

    pub(crate) fn mirror_is_dmabuf_import_supported(&mut self) -> bool {
        self.mirror
            .taps
            .iter_mut()
            .flatten()
            .all(|t| t.display.is_dmabuf_import_supported())
    }

    /// Feeds the watched taps from the imported buffer. Returns whether the presenter should
    /// flip too: it is skipped only when nobody watches it and some tap was fed.
    pub(crate) fn mirror_flip_to_taps(&mut self, surface_id: u32, import_id: u32) -> bool {
        let taps = self.watched_taps(surface_id);
        for &(i, tap_surface) in &taps {
            let Some(tap) = self.mirror.taps[i].as_mut() else { continue };
            let Some(&tap_import) = tap.imports.get(&import_id) else { continue };
            // No timepoints: a tap reads the buffer synchronously and has nothing to wait for
            // beyond what the presenter's own acquire already implies.
            if let Err(e) = tap.display.flip_to(tap_surface, tap_import, None, None, None) {
                tap.flip_failures += 1;
                if tap.flip_failures <= 3 || tap.flip_failures % 600 == 0 {
                    warn!(
                        "display tap {}: flip failed ({} so far): {:#}",
                        tap.name, tap.flip_failures, e
                    );
                }
            }
        }
        self.inner.has_consumer() || taps.is_empty()
    }

    pub(crate) fn skipped_presenter_flip() -> anyhow::Result<Waitable> {
        Ok(Waitable::signaled())
    }
}

/// A second view of an import description, for handing the same buffer to another sink.
///
/// `None` for a Vulkan image: its metadata is not copyable and no tap imports one.
fn reborrow_import<'b>(
    resource: &'b DisplayExternalResourceImport<'_>,
) -> Option<DisplayExternalResourceImport<'b>> {
    match resource {
        DisplayExternalResourceImport::Dmabuf {
            descriptor,
            offset,
            stride,
            modifiers,
            linear_layout_verified,
            width,
            height,
            fourcc,
        } => Some(DisplayExternalResourceImport::Dmabuf {
            descriptor: *descriptor,
            offset: *offset,
            stride: *stride,
            modifiers: *modifiers,
            linear_layout_verified: *linear_layout_verified,
            width: *width,
            height: *height,
            fourcc: *fourcc,
        }),
        DisplayExternalResourceImport::VulkanTimelineSemaphore { descriptor } => {
            Some(DisplayExternalResourceImport::VulkanTimelineSemaphore {
                descriptor: *descriptor,
            })
        }
        DisplayExternalResourceImport::VulkanImage { .. } => None,
    }
}
