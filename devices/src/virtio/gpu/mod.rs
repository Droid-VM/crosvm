// Copyright 2018 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

mod edid;
mod boot_pool;
mod parameters;
mod protocol;
mod snapshot;
mod virtio_gpu;

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::Read;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering;
use std::sync::mpsc;
use std::sync::Arc;
use std::time::Duration;

use ::snapshot::AnySnapshot;
use anyhow::anyhow;
use anyhow::Context;
use base::custom_serde::deserialize_map_from_kv_vec;
use base::custom_serde::serialize_map_as_kv_vec;
use base::debug;
use base::error;
use base::info;
#[cfg(any(target_os = "android", target_os = "linux"))]
use base::linux::move_task_to_cgroup;
#[cfg(any(target_os = "android", target_os = "linux"))]
use base::set_rt_fifo;
#[cfg(any(target_os = "android", target_os = "linux"))]
use base::set_rt_prio_limit;
use base::warn;
use base::AsRawDescriptor;
use base::Event;
use base::EventToken;
use base::RawDescriptor;
use base::ReadNotifier;
#[cfg(windows)]
use base::RecvTube;
use base::Result;
use base::SafeDescriptor;
use base::SendTube;
use base::Tube;
use base::VmEventType;
use base::WaitContext;
use base::WorkerThread;
use data_model::*;
pub use gpu_display::EventDevice;
use gpu_display::*;
use hypervisor::MemCacheType;
pub use parameters::AudioDeviceMode;
pub use parameters::GpuParameters;
pub use parameters::VramExceedPolicy;
use rutabaga_gfx::*;
use serde::Deserialize;
use serde::Serialize;
use sync::Mutex;
pub use vm_control::gpu::DisplayMode as GpuDisplayMode;
pub use vm_control::gpu::DisplayParameters as GpuDisplayParameters;
use vm_control::gpu::GpuControlCommand;
use vm_control::gpu::GpuControlResult;
pub use vm_control::gpu::MouseMode as GpuMouseMode;
pub use vm_control::gpu::DEFAULT_DISPLAY_HEIGHT;
pub use vm_control::gpu::DEFAULT_DISPLAY_WIDTH;
pub use vm_control::gpu::DEFAULT_REFRESH_RATE;
#[cfg(windows)]
use vm_control::ModifyWaitContext;
use vm_memory::GuestAddress;
use vm_memory::GuestMemory;
use zerocopy::IntoBytes;

pub use self::protocol::virtio_gpu_config;
pub use self::protocol::VIRTIO_GPU_F_CONTEXT_INIT;
pub use self::protocol::VIRTIO_GPU_F_CREATE_GUEST_HANDLE;
pub use self::protocol::VIRTIO_GPU_F_EDID;
pub use self::protocol::VIRTIO_GPU_F_RESOURCE_BLOB;
pub use self::protocol::VIRTIO_GPU_F_RESOURCE_UUID;
pub use self::protocol::VIRTIO_GPU_F_VIRGL;
pub use self::protocol::VIRTIO_GPU_MAX_SCANOUTS;
pub use self::protocol::VIRTIO_GPU_SHM_ID_HOST_VISIBLE;
use self::protocol::*;
use self::virtio_gpu::to_rutabaga_descriptor;
pub use self::virtio_gpu::ProcessDisplayResult;
use self::virtio_gpu::VirtioGpu;
use self::virtio_gpu::VirtioGpuSnapshot;
use super::copy_config;
use super::resource_bridge::ResourceRequest;
use super::DescriptorChain;
use super::DeviceType;
use super::Interrupt;
use super::Queue;
use super::Reader;
use super::SharedMemoryMapper;
use super::SharedMemoryPrepareType;
use super::SharedMemoryRegion;
use super::VirtioDevice;
use super::Writer;
use crate::PciAddress;

// First queue is for virtio gpu commands. Second queue is for cursor commands, which we expect
// there to be fewer of.
const QUEUE_SIZES: &[u16] = &[512, 16];

/// Most `virtio_gpu_mem_entry` records this will build a list from in one command.
///
/// `nr_entries` arrives as a raw Le32 in the command header and is not validated anywhere
/// upstream: the sites below used it directly as a `Vec::with_capacity`, before reading a single
/// entry. Two things follow from that, and both need bounding.
///
/// The obvious one -- a guest claiming 0xFFFFFFFF entries while supplying none -- is less bad than
/// it looks: `with_capacity` reserves without touching, and the first short read drops the Vec. It
/// still has to go, because `Vec::with_capacity` is infallible, so a refused reservation is
/// `handle_alloc_error()` and the GPU device runs in-process: that aborts the VM.
///
/// The one that actually costs memory needs no lying at all. The ctrl queue has 512 descriptors
/// and the chain walk only stops at `count >= queue_size` -- it does not require the descriptors to
/// be distinct -- so 512 of them may all point at one guest buffer. A guest can then honestly
/// present ~4 GiB of readable payload (the chain length is summed into a u32, which is the only
/// existing ceiling) out of ~8 MiB of its own memory, with every entry naming the same valid page.
/// Every read succeeds, and the result is RETAINED in `resource.backing_iovecs` until detach or
/// unref -- twice, once here and once in rutabaga. That is ~8.5 GB of host heap per resource id
/// for 8 MiB of guest memory, repeatable, and it never exceeds the guest's own memory quota.
///
/// 1M entries is a 16 MiB Vec, enough to describe a 4 GiB scatter-gather list of 4 KiB pages, so
/// it bounds the retained cost without rejecting anything a real driver produces.
const MAX_MEM_ENTRIES: usize = 1 << 20;

/// Entries the guest actually presented, or an error. Clamping to `available_bytes` is what kills
/// the over-reservation: capacity can no longer exceed the bytes really in the chain.
fn checked_entry_count(
    nr_entries: u32,
    available_bytes: usize,
) -> std::result::Result<usize, GpuResponse> {
    let n = nr_entries as usize;
    if n > MAX_MEM_ENTRIES || n > available_bytes / size_of::<virtio_gpu_mem_entry>() {
        return Err(GpuResponse::ErrUnspec);
    }
    Ok(n)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GpuMode {
    #[serde(rename = "2d", alias = "2D")]
    Mode2D,
    #[cfg(feature = "virgl_renderer")]
    #[serde(rename = "virglrenderer", alias = "3d", alias = "3D")]
    ModeVirglRenderer,
    #[cfg(feature = "gfxstream")]
    #[serde(rename = "gfxstream")]
    ModeGfxstream,
}

impl Default for GpuMode {
    fn default() -> Self {
        #[cfg(all(windows, feature = "gfxstream"))]
        return GpuMode::ModeGfxstream;

        #[cfg(all(unix, feature = "virgl_renderer"))]
        return GpuMode::ModeVirglRenderer;

        #[cfg(not(any(
            all(windows, feature = "gfxstream"),
            all(unix, feature = "virgl_renderer"),
        )))]
        return GpuMode::Mode2D;
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum GpuWsi {
    #[serde(alias = "vk")]
    Vulkan,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct VirtioScanoutBlobData {
    pub width: u32,
    pub height: u32,
    pub drm_format: DrmFormat,
    pub strides: [u32; 4],
    pub offsets: [u32; 4],
    pub rotation: u32,
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
enum VirtioGpuRing {
    Global,
    ContextSpecific { ctx_id: u32, ring_idx: u8 },
}

struct FenceDescriptor {
    ring: VirtioGpuRing,
    fence_id: u64,
    desc_chain: DescriptorChain,
    len: u32,
}

#[derive(Default)]
pub struct FenceState {
    descs: Vec<FenceDescriptor>,
    completed_fences: BTreeMap<VirtioGpuRing, u64>,
    // Renderer IDs must not be reused when a guest resets its fence counters.
    // Response headers still carry the guest's original fence ID.
    last_fence_id: u64,
}

#[derive(Serialize, Deserialize)]
struct FenceStateSnapshot {
    #[serde(default)]
    last_fence_id: u64,
    // Customize serialization to avoid errors when trying to use objects as keys in JSON
    // dictionaries.
    #[serde(
        serialize_with = "serialize_map_as_kv_vec",
        deserialize_with = "deserialize_map_from_kv_vec"
    )]
    completed_fences: BTreeMap<VirtioGpuRing, u64>,
}

impl FenceState {
    fn allocate_fence_id(&mut self, ring: &VirtioGpuRing) -> Option<u64> {
        let id = self.last_fence_id.checked_add(1)?;
        // The legacy virgl global-fence callback carries only 32 bits. Never
        // wrap it into an ID that could refer to another queue generation.
        if *ring == VirtioGpuRing::Global && id > u32::MAX as u64 {
            return None;
        }
        self.last_fence_id = id;
        Some(id)
    }

    fn reset(&mut self) {
        self.descs.clear();
        self.completed_fences.clear();
        // Keep last_fence_id: a renderer callback may arrive after reactivation.
    }

    fn snapshot(&self) -> FenceStateSnapshot {
        assert!(self.descs.is_empty(), "can't snapshot with pending fences");
        FenceStateSnapshot {
            last_fence_id: self.last_fence_id,
            completed_fences: self.completed_fences.clone(),
        }
    }

    fn restore(&mut self, snapshot: FenceStateSnapshot) {
        assert!(self.descs.is_empty(), "can't restore activated device");
        self.completed_fences = snapshot.completed_fences;
        self.last_fence_id = self
            .last_fence_id
            .max(snapshot.last_fence_id)
            .max(self.completed_fences.values().copied().max().unwrap_or(0));
    }
}

pub trait QueueReader {
    fn pop(&self) -> Option<DescriptorChain>;
    fn add_used(&self, desc_chain: DescriptorChain, len: u32);
    fn signal_used(&self);
}

struct LocalQueueReader {
    queue: RefCell<Queue>,
}

impl LocalQueueReader {
    fn new(queue: Queue) -> Self {
        Self {
            queue: RefCell::new(queue),
        }
    }
}

impl QueueReader for LocalQueueReader {
    fn pop(&self) -> Option<DescriptorChain> {
        self.queue.borrow_mut().pop()
    }

    fn add_used(&self, desc_chain: DescriptorChain, len: u32) {
        self.queue.borrow_mut().add_used(desc_chain, len)
    }

    fn signal_used(&self) {
        self.queue.borrow_mut().trigger_interrupt();
    }
}

#[derive(Clone)]
struct SharedQueueReader {
    queue: Arc<Mutex<Queue>>,
}

impl SharedQueueReader {
    fn new(queue: Queue) -> Self {
        Self {
            queue: Arc::new(Mutex::new(queue)),
        }
    }
}

impl QueueReader for SharedQueueReader {
    fn pop(&self) -> Option<DescriptorChain> {
        self.queue.lock().pop()
    }

    fn add_used(&self, desc_chain: DescriptorChain, len: u32) {
        self.queue.lock().add_used(desc_chain, len)
    }

    fn signal_used(&self) {
        self.queue.lock().trigger_interrupt();
    }
}

/// Initializes the virtio_gpu state tracker.
fn build(
    display_backends: &[DisplayBackend],
    display_taps: &[DisplayTapBackend],
    display_params: Vec<GpuDisplayParameters>,
    display_event: Arc<AtomicBool>,
    rutabaga: Rutabaga,
    mapper: Arc<Mutex<Option<Box<dyn SharedMemoryMapper>>>>,
    external_blob: bool,
    fixed_blob_mapping: bool,
    #[cfg(windows)] wndproc_thread: &mut Option<WindowProcedureThread>,
    udmabuf: bool,
    #[cfg(windows)] gpu_display_wait_descriptor_ctrl_wr: SendTube,
    snapshot_scratch_directory: Option<PathBuf>,
    dmabuf_import_capped: bool,
) -> Option<VirtioGpu> {
    // `display_backends` is a try-in-turn chain, so a backend declining is how it is meant to
    // work, not a fault: `--gpu` on an Android host carries an X entry that no Android host has
    // ever been able to open. Reporting each refusal at error level as it happened made the
    // ordinary case read as a failure -- "failed to open display: unsupported by the
    // implementation" on every single boot -- while saying nothing about what did open. Collect
    // them instead and report once, below, where the outcome is known.
    let mut display_opt = None;
    let mut declined: Vec<String> = Vec::new();
    for display_backend in display_backends {
        match display_backend.build(
            #[cfg(windows)]
            wndproc_thread,
            #[cfg(windows)]
            gpu_display_wait_descriptor_ctrl_wr
                .try_clone()
                .expect("failed to clone wait context ctrl channel"),
        ) {
            Ok(c) => {
                display_opt = Some((display_backend, c));
                break;
            }
            // A backend that could not take its configured address is not declining, so it does
            // not go on the list that the loop shrugs at and moves past: the next backend in the
            // chain is a fallback for "this host has no such display", not for "the display this
            // VM was configured with is unreachable". Fail here instead, which reaches
            // Worker::new's caller and stops the VM coming up at all.
            Err(e @ GpuDisplayError::Listen(_)) => {
                error!("{}: {}", display_backend.name(), e);
                return None;
            }
            Err(e) => declined.push(format!("{}: {}", display_backend.name(), e)),
        };
    }

    let (chosen, mut display) = match display_opt {
        Some(d) => d,
        None => {
            error!("failed to open any display backend ({})", declined.join("; "));
            return None;
        }
    };

    // The ceiling the exporter bound to this device's screen was configured with. Applied before
    // anything asks the display what it can do, so `try_import_resource_to_display`'s probe sees a
    // display that refuses dmabufs and caches `CpuFallback` on the first resource, exactly as it
    // does against a sink that genuinely has no GPU half.
    if dmabuf_import_capped {
        info!("gpu: transport capped to cpu copy on this screen (transport-cap=cpu)");
        display.cap_transport_to_cpu();
    }

    // The screen's further sinks, opened beside the one the chain chose. Opened here, before the
    // display reaches `VirtioGpu` and any surface exists, because a tap only mirrors surfaces
    // created after it was added. A tap that cannot listen stops the VM for the same reason the
    // chain does; one that fails otherwise is reported and the screen goes on without it.
    #[cfg(any(target_os = "android", target_os = "linux"))]
    for tap in display_taps {
        match tap.backend.build() {
            Ok(mut tap_display) => {
                if tap.capped {
                    tap_display.cap_transport_to_cpu();
                }
                if let Err(e) = display.add_tap(tap.backend.name(), tap_display) {
                    error!("gpu: display tap {} could not be added: {}", tap.backend.name(), e);
                }
            }
            Err(e @ GpuDisplayError::Listen(_)) => {
                error!("{}: {}", tap.backend.name(), e);
                return None;
            }
            Err(e) => error!("gpu: display tap {} failed to open: {}", tap.backend.name(), e),
        }
    }
    #[cfg(windows)]
    let _ = display_taps;

    // One line, and it names the outcome rather than the attempts. Landing on the stub is the
    // case worth spelling out: it is what a GPU device does when no exporter is bound to its
    // screen, which is a legitimate configuration -- the picture is somebody else's, the simplefb
    // screen's or nobody's -- and it used to be indistinguishable from a broken display. Whatever
    // was declined on the way is carried in the same line so a bound exporter that failed to open
    // still reports its reason here.
    let declined = if declined.is_empty() {
        String::new()
    } else {
        format!(" (after {})", declined.join("; "))
    };
    match chosen {
        DisplayBackend::Stub => info!(
            "gpu: no exporter opened this device's screen; rendering to the stub display, where \
             frames are discarded{}",
            declined
        ),
        _ => info!("gpu: display backend {} opened{}", chosen.name(), declined),
    }

    VirtioGpu::new(
        display,
        display_params,
        display_event,
        rutabaga,
        mapper,
        external_blob,
        fixed_blob_mapping,
        udmabuf,
        snapshot_scratch_directory,
    )
}

/// Resources used by the fence handler.
pub struct FenceHandlerActivationResources<Q>
where
    Q: QueueReader + Send + Clone + 'static,
{
    pub mem: GuestMemory,
    pub ctrl_queue: Q,
}

/// Create a handler that writes into the completed fence queue
pub fn create_fence_handler<Q>(
    fence_handler_resources: Arc<Mutex<Option<FenceHandlerActivationResources<Q>>>>,
    fence_state: Arc<Mutex<FenceState>>,
) -> RutabagaFenceHandler
where
    Q: QueueReader + Send + Clone + 'static,
{
    RutabagaFenceHandler::new(move |completed_fence: RutabagaFence| {
        let mut signal = false;

        if let Some(ref fence_handler_resources) = *fence_handler_resources.lock() {
            // Limits the lifetime of `fence_state`:
            {
                let ring = match completed_fence.flags & VIRTIO_GPU_FLAG_INFO_RING_IDX {
                    0 => VirtioGpuRing::Global,
                    _ => VirtioGpuRing::ContextSpecific {
                        ctx_id: completed_fence.ctx_id,
                        ring_idx: completed_fence.ring_idx,
                    },
                };

                let mut fence_state = fence_state.lock();
                // TODO(dverkamp): use `drain_filter()` when it is stabilized
                let mut i = 0;
                while i < fence_state.descs.len() {
                    if fence_state.descs[i].ring == ring
                        && fence_state.descs[i].fence_id <= completed_fence.fence_id
                    {
                        let completed_desc = fence_state.descs.remove(i);
                        fence_handler_resources
                            .ctrl_queue
                            .add_used(completed_desc.desc_chain, completed_desc.len);
                        signal = true;
                    } else {
                        i += 1;
                    }
                }

                // Update the last completed fence for this context
                let last_completed = fence_state
                    .completed_fences
                    .entry(ring)
                    .or_default();
                *last_completed = (*last_completed).max(completed_fence.fence_id);
            }

            if signal {
                fence_handler_resources.ctrl_queue.signal_used();
            }
        }
    })
}

pub struct ReturnDescriptor {
    pub desc_chain: DescriptorChain,
    pub len: u32,
}

#[cfg(test)]
mod pool_driver_tests {
    use super::*;

    #[test]
    fn only_a_driver_without_the_pools_misses_them() {
        let linux = 1u64 << VIRTIO_GPU_F_VIRGL
            | 1 << VIRTIO_GPU_F_EDID
            | 1 << VIRTIO_GPU_F_RESOURCE_UUID
            | 1 << VIRTIO_GPU_F_RESOURCE_BLOB
            | 1 << VIRTIO_GPU_F_CONTEXT_INIT;
        let droidvm = linux | 1 << VIRTIO_GPU_F_CREATE_GUEST_HANDLE;
        assert!(driver_misses_pools(droidvm, linux));
        assert!(!driver_misses_pools(droidvm, droidvm));
        // Without the offer there is no telling, so nothing changes.
        assert!(!driver_misses_pools(linux, linux));
    }
}

#[cfg(test)]
mod fence_reset_tests {
    use super::*;
    use crate::virtio::descriptor_utils::create_descriptor_chain;
    use crate::virtio::descriptor_utils::DescriptorType;
    use std::sync::atomic::AtomicUsize;
    use vm_memory::GuestAddress;

    #[derive(Clone, Default)]
    struct TestQueue(Arc<AtomicUsize>);

    impl QueueReader for TestQueue {
        fn pop(&self) -> Option<DescriptorChain> {
            None
        }
        fn add_used(&self, _: DescriptorChain, _: u32) {
            self.0.fetch_add(1, Ordering::SeqCst);
        }
        fn signal_used(&self) {}
    }

    #[test]
    fn reset_drops_old_descriptors_and_late_callbacks_cannot_complete_new_work() {
        for ring in [
            VirtioGpuRing::Global,
            VirtioGpuRing::ContextSpecific { ctx_id: 9, ring_idx: 1 },
        ] {
            let mem = GuestMemory::new(&[(GuestAddress(0), 0x1000)]).unwrap();
            let queue = TestQueue::default();
            let resources = Arc::new(Mutex::new(Some(FenceHandlerActivationResources {
                mem: mem.clone(),
                ctrl_queue: queue.clone(),
            })));
            let state = Arc::new(Mutex::new(FenceState::default()));
            let handler = create_fence_handler(resources.clone(), state.clone());
            let enqueue = || {
                let mut state = state.lock();
                let id = state.allocate_fence_id(&ring).unwrap();
                state.descs.push(FenceDescriptor {
                    ring: ring.clone(),
                    fence_id: id,
                    desc_chain: create_descriptor_chain(
                        &mem,
                        GuestAddress(0x100),
                        GuestAddress(0x400),
                        vec![(DescriptorType::Writable, 24)],
                        0,
                    ).unwrap(),
                    len: 24,
                });
                id
            };
            let complete = |fence_id| {
                let (flags, ctx_id, ring_idx) = match ring {
                    VirtioGpuRing::Global => (0, 0, 0),
                    VirtioGpuRing::ContextSpecific { ctx_id, ring_idx } =>
                        (VIRTIO_GPU_FLAG_INFO_RING_IDX, ctx_id, ring_idx),
                };
                handler.call(RutabagaFence { flags, fence_id, ctx_id, ring_idx });
            };
            let old = enqueue();
            resources.lock().take();
            state.lock().reset();
            *resources.lock() = Some(FenceHandlerActivationResources {
                mem: mem.clone(),
                ctrl_queue: queue.clone(),
            });
            let new = enqueue();
            complete(old);
            assert_eq!(queue.0.load(Ordering::SeqCst), 0);
            complete(new);
            complete(old);
            complete(new);
            assert_eq!(queue.0.load(Ordering::SeqCst), 1);
            assert_eq!(state.lock().completed_fences[&ring], new);
        }
    }

    #[test]
    fn snapshot_preserves_ids_and_legacy_snapshot_uses_completed_watermark() {
        let mut state = FenceState::default();
        let first = state.allocate_fence_id(&VirtioGpuRing::Global).unwrap();
        let snapshot = state.snapshot();
        state.reset();
        state.restore(snapshot);
        assert!(state.allocate_fence_id(&VirtioGpuRing::Global).unwrap() > first);
        state.restore(FenceStateSnapshot {
            last_fence_id: 0,
            completed_fences: BTreeMap::from([(VirtioGpuRing::Global, 100)]),
        });
        assert_eq!(state.allocate_fence_id(&VirtioGpuRing::Global), Some(101));
    }

    #[test]
    fn fence_ids_never_wrap_in_renderer_callbacks() {
        let mut state = FenceState { last_fence_id: u32::MAX as u64, ..Default::default() };
        assert_eq!(state.allocate_fence_id(&VirtioGpuRing::Global), None);
        let ring = VirtioGpuRing::ContextSpecific { ctx_id: 9, ring_idx: 1 };
        assert_eq!(state.allocate_fence_id(&ring), Some(u32::MAX as u64 + 1));
        state.last_fence_id = u64::MAX;
        assert_eq!(state.allocate_fence_id(&ring), None);
    }
}

/// A RESOURCE_FLUSH whose virtio fence completion is parked on a display fence: the zero-copy
/// flip handed back a sync_file that signals when the display has finished reading the flipped
/// buffer, and the guest (which dma_fence-waits this virtio fence in its plane update) must not
/// reuse the dmabuf before then.  The descriptor itself already sits in `fence_state.descs`;
/// this records what to complete and when to give up.
struct PendingFlipFence {
    ring: VirtioGpuRing,
    fence_id: u64,
    fence: SafeDescriptor,
    /// Diagnostic deadline. Expiry never releases the guest source while the blit may read it.
    deadline: std::time::Instant,
    /// Whether the fd has been added to the worker's WaitContext yet.
    registered: bool,
}

/// Poll periodically even if WaitContext registration fails. A delayed fence must not tell
/// the guest that it can recycle pages which the host GPU is still reading.
const FLIP_FENCE_TIMEOUT: Duration = Duration::from_secs(5);

pub struct Frontend {
    fence_state: Arc<Mutex<FenceState>>,
    virtio_gpu: VirtioGpu,
    pending_flip_fences: Vec<PendingFlipFence>,
}

impl Frontend {
    fn new(virtio_gpu: VirtioGpu, fence_state: Arc<Mutex<FenceState>>) -> Frontend {
        Frontend {
            fence_state,
            virtio_gpu,
            pending_flip_fences: Vec::new(),
        }
    }

    /// Registers any not-yet-registered flip fences with the worker's WaitContext so their
    /// signal wakes the worker exactly when the display is done, rather than on the timeout.
    fn register_flip_fences(&mut self, wait_ctx: &WaitContext<WorkerToken>) {
        for pending in self.pending_flip_fences.iter_mut() {
            if !pending.registered {
                // Registration failure is not fatal: the deadline path polls the fd again.
                if let Err(e) = wait_ctx.add(&pending.fence, WorkerToken::FlipFence) {
                    base::warn!("failed to register flip fence, falling back to polling: {}", e);
                }
                pending.registered = true;
            }
        }
    }

    /// The nearest deadline among pending flip fences, if any -- the worker bounds its wait by
    /// this so registration failures still get polled and stalled flips get diagnosed.
    fn next_flip_fence_deadline(&self) -> Option<std::time::Instant> {
        self.pending_flip_fences.iter().map(|f| f.deadline).min()
    }

    /// Completes every pending flip fence that has signaled. Returns
    /// whether any completion was delivered (the caller then signals the ctrl queue).
    fn complete_flip_fences(
        &mut self,
        ctrl_queue: &dyn QueueReader,
        wait_ctx: &WaitContext<WorkerToken>,
    ) -> bool {
        let now = std::time::Instant::now();
        let mut any = false;
        let mut i = 0;
        while i < self.pending_flip_fences.len() {
            let pending = &self.pending_flip_fences[i];
            // A sync_file reads as POLLIN once its fence signals.
            let mut pfd = libc::pollfd {
                fd: pending.fence.as_raw_descriptor(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: pfd points at a valid pollfd for the duration of the call.
            let signaled = unsafe { libc::poll(&mut pfd, 1, 0) } > 0
                && pfd.revents & (libc::POLLIN | libc::POLLERR) != 0;
            if !signaled && now < pending.deadline {
                i += 1;
                continue;
            }
            if !signaled {
                base::warn!(
                    "flip fence {} still pending after {:?}; retaining guest source",
                    pending.fence_id,
                    FLIP_FENCE_TIMEOUT
                );
                self.pending_flip_fences[i].deadline = now + FLIP_FENCE_TIMEOUT;
                i += 1;
                continue;
            }
            let pending = self.pending_flip_fences.remove(i);
            if pending.registered {
                let _ = wait_ctx.delete(&pending.fence);
            }
            // Mirror create_fence_handler: deliver every descriptor at or below this fence on
            // the same ring, then advance the ring's completed counter.
            let mut fence_state = self.fence_state.lock();
            let mut j = 0;
            while j < fence_state.descs.len() {
                if fence_state.descs[j].ring == pending.ring
                    && fence_state.descs[j].fence_id <= pending.fence_id
                {
                    let completed = fence_state.descs.remove(j);
                    ctrl_queue.add_used(completed.desc_chain, completed.len);
                    any = true;
                } else {
                    j += 1;
                }
            }
            let completed = fence_state
                .completed_fences
                .entry(pending.ring.clone())
                .or_insert(0);
            if pending.fence_id > *completed {
                *completed = pending.fence_id;
            }
        }
        any
    }

    /// Returns the internal connection to the compositor and its associated state.
    pub fn display(&mut self) -> &Rc<RefCell<GpuDisplay>> {
        self.virtio_gpu.display()
    }

    /// Processes the internal `display` events and returns `true` if any display was closed.
    pub fn process_display(&mut self) -> ProcessDisplayResult {
        self.virtio_gpu.process_display()
    }

    /// Processes incoming requests on `resource_bridge`.
    pub fn process_resource_bridge(&mut self, resource_bridge: &Tube) -> anyhow::Result<()> {
        let response = match resource_bridge.recv() {
            Ok(ResourceRequest::GetBuffer { id }) => self.virtio_gpu.export_resource(id),
            Ok(ResourceRequest::GetFence { seqno }) => self.virtio_gpu.export_fence(seqno),
            Err(e) => return Err(e).context("Error receiving resource bridge request"),
        };

        resource_bridge
            .send(&response)
            .context("Error sending resource bridge response")?;

        Ok(())
    }

    /// Processes the GPU control command and returns the result with a bool indicating if the
    /// GPU device's config needs to be updated.
    pub fn process_gpu_control_command(&mut self, cmd: GpuControlCommand) -> GpuControlResult {
        self.virtio_gpu.process_gpu_control_command(cmd)
    }

    fn process_gpu_command(
        &mut self,
        mem: &GuestMemory,
        cmd: GpuCommand,
        reader: &mut Reader,
    ) -> VirtioGpuResult {
        self.virtio_gpu.force_ctx_0();

        match cmd {
            GpuCommand::GetDisplayInfo(_) => Ok(GpuResponse::OkDisplayInfo(
                self.virtio_gpu.display_info().to_vec(),
            )),
            GpuCommand::ResourceCreate2d(info) => {
                let resource_id = info.resource_id.to_native();

                let resource_create_3d = ResourceCreate3D {
                    target: RUTABAGA_PIPE_TEXTURE_2D,
                    format: info.format.to_native(),
                    bind: RUTABAGA_PIPE_BIND_RENDER_TARGET,
                    width: info.width.to_native(),
                    height: info.height.to_native(),
                    depth: 1,
                    array_size: 1,
                    last_level: 0,
                    nr_samples: 0,
                    flags: 0,
                };

                self.virtio_gpu
                    .resource_create_2d(resource_id, resource_create_3d)
            }
            GpuCommand::ResourceUnref(info) => {
                self.virtio_gpu
                    .unref_resource(mem, info.resource_id.to_native())
            }
            GpuCommand::SetScanout(info) => self.virtio_gpu.set_scanout(
                info.r,
                info.scanout_id.to_native(),
                info.resource_id.to_native(),
                None,
            ),
            GpuCommand::ResourceFlush(info) => {
                self.virtio_gpu.flush_resource(info.resource_id.to_native())
            }
            GpuCommand::TransferToHost2d(info) => {
                let resource_id = info.resource_id.to_native();
                let transfer = Transfer3D::new_2d(
                    info.r.x.to_native(),
                    info.r.y.to_native(),
                    info.r.width.to_native(),
                    info.r.height.to_native(),
                    info.offset.to_native(),
                );
                self.virtio_gpu.transfer_write(0, resource_id, transfer)
            }
            GpuCommand::ResourceAttachBacking(info) => {
                let available_bytes = reader.available_bytes();
                if available_bytes != 0 {
                    let resource_id = info.resource_id.to_native();
                    let nr_entries = info.nr_entries.to_native();
                    let entry_count = checked_entry_count(nr_entries, available_bytes)?;
                    let mut vecs = Vec::with_capacity(entry_count);
                    for _ in 0..entry_count {
                        match reader.read_obj::<virtio_gpu_mem_entry>() {
                            Ok(entry) => {
                                let addr = GuestAddress(entry.addr.to_native());
                                let len = entry.length.to_native() as usize;
                                vecs.push((addr, len))
                            }
                            Err(_) => return Err(GpuResponse::ErrUnspec),
                        }
                    }
                    // The generic command-failure log carries no resource id, so a
                    // rejected attach cannot be tied to a resource. Report the id,
                    // the requested and accepted entry counts, and the first entry
                    // so a guest-side page list can be checked against the guest's
                    // own record of what it sent.
                    let first = vecs.first().map(|&(a, l)| (a.0, l));
                    let result = self.virtio_gpu.attach_backing(resource_id, mem, vecs);
                    match &result {
                        Ok(_) => info!(
                            "GPU RESOURCE_ATTACH_BACKING complete id={} nr_entries={} first_entry={:?}",
                            resource_id, entry_count, first
                        ),
                        Err(response) => {
                            error!(
                                "GPU RESOURCE_ATTACH_BACKING failed id={} nr_entries={} accepted={} \
                                 available_bytes={} first_entry={:?} result={}",
                                resource_id, nr_entries, entry_count, available_bytes, first, response
                            );
                        }
                    }
                    result
                } else {
                    error!("missing data for command {:?}", cmd);
                    Err(GpuResponse::ErrUnspec)
                }
            }
            GpuCommand::ResourceDetachBacking(info) => {
                let resource_id = info.resource_id.to_native();
                let result = self.virtio_gpu.detach_backing(resource_id);
                match &result {
                    Ok(_) => info!("GPU RESOURCE_DETACH_BACKING complete id={}", resource_id),
                    Err(response) => error!(
                        "GPU RESOURCE_DETACH_BACKING failed id={} result={}",
                        resource_id, response
                    ),
                }
                result
            }
            // pos is the guest's crtc_x/crtc_y for the cursor plane -- the image's top-left corner,
            // already hotspot-compensated, and SIGNED. Reading it unsigned turns a pointer against
            // the left edge into a position near 4.29e9.
            GpuCommand::UpdateCursor(info) => self.virtio_gpu.update_cursor(
                info.resource_id.to_native(),
                info.pos.scanout_id.to_native(),
                info.pos.x.to_native() as i32,
                info.pos.y.to_native() as i32,
                info.hot_x.into(),
                info.hot_y.into(),
            ),
            GpuCommand::MoveCursor(info) => self.virtio_gpu.move_cursor(
                info.pos.scanout_id.to_native(),
                info.pos.x.to_native() as i32,
                info.pos.y.to_native() as i32,
            ),
            GpuCommand::ResourceAssignUuid(info) => {
                let resource_id = info.resource_id.to_native();
                self.virtio_gpu.resource_assign_uuid(resource_id)
            }
            GpuCommand::GetCapsetInfo(info) => self
                .virtio_gpu
                .get_capset_info(info.capset_index.to_native()),
            GpuCommand::GetCapset(info) => self
                .virtio_gpu
                .get_capset(info.capset_id.to_native(), info.capset_version.to_native()),
            GpuCommand::CtxCreate(info) => {
                let context_name: Option<String> = String::from_utf8(info.debug_name.to_vec()).ok();
                self.virtio_gpu.create_context(
                    info.hdr.ctx_id.to_native(),
                    info.context_init.to_native(),
                    context_name.as_deref(),
                )
            }
            GpuCommand::CtxDestroy(info) => {
                self.virtio_gpu.destroy_context(info.hdr.ctx_id.to_native())
            }
            GpuCommand::CtxAttachResource(info) => self
                .virtio_gpu
                .context_attach_resource(info.hdr.ctx_id.to_native(), info.resource_id.to_native()),
            GpuCommand::CtxDetachResource(info) => self
                .virtio_gpu
                .context_detach_resource(info.hdr.ctx_id.to_native(), info.resource_id.to_native()),
            GpuCommand::ResourceCreate3d(info) => {
                let resource_id = info.resource_id.to_native();
                let resource_create_3d = ResourceCreate3D {
                    target: info.target.to_native(),
                    format: info.format.to_native(),
                    bind: info.bind.to_native(),
                    width: info.width.to_native(),
                    height: info.height.to_native(),
                    depth: info.depth.to_native(),
                    array_size: info.array_size.to_native(),
                    last_level: info.last_level.to_native(),
                    nr_samples: info.nr_samples.to_native(),
                    flags: info.flags.to_native(),
                };

                info!(
                    "GPU RESOURCE_CREATE_3D request id={} target={} format={} bind=0x{:08x} dims={}x{}x{} array={} last={} samples={} flags=0x{:08x}",
                    resource_id,
                    resource_create_3d.target,
                    resource_create_3d.format,
                    resource_create_3d.bind,
                    resource_create_3d.width,
                    resource_create_3d.height,
                    resource_create_3d.depth,
                    resource_create_3d.array_size,
                    resource_create_3d.last_level,
                    resource_create_3d.nr_samples,
                    resource_create_3d.flags,
                );
                let result = self
                    .virtio_gpu
                    .resource_create_3d(resource_id, resource_create_3d);
                match &result {
                    Ok(response) => info!(
                        "GPU RESOURCE_CREATE_3D response id={} result={}",
                        resource_id, response
                    ),
                    Err(response) => error!(
                        "GPU RESOURCE_CREATE_3D response id={} result={}",
                        resource_id, response
                    ),
                }
                result
            }
            GpuCommand::TransferToHost3d(info) => {
                let ctx_id = info.hdr.ctx_id.to_native();
                let resource_id = info.resource_id.to_native();

                let transfer = Transfer3D {
                    x: info.box_.x.to_native(),
                    y: info.box_.y.to_native(),
                    z: info.box_.z.to_native(),
                    w: info.box_.w.to_native(),
                    h: info.box_.h.to_native(),
                    d: info.box_.d.to_native(),
                    level: info.level.to_native(),
                    stride: info.stride.to_native(),
                    layer_stride: info.layer_stride.to_native(),
                    offset: info.offset.to_native(),
                };

                self.virtio_gpu
                    .transfer_write(ctx_id, resource_id, transfer)
            }
            GpuCommand::TransferFromHost3d(info) => {
                let ctx_id = info.hdr.ctx_id.to_native();
                let resource_id = info.resource_id.to_native();

                let transfer = Transfer3D {
                    x: info.box_.x.to_native(),
                    y: info.box_.y.to_native(),
                    z: info.box_.z.to_native(),
                    w: info.box_.w.to_native(),
                    h: info.box_.h.to_native(),
                    d: info.box_.d.to_native(),
                    level: info.level.to_native(),
                    stride: info.stride.to_native(),
                    layer_stride: info.layer_stride.to_native(),
                    offset: info.offset.to_native(),
                };

                self.virtio_gpu
                    .transfer_read(ctx_id, resource_id, transfer, None)
            }
            GpuCommand::CmdSubmit3d(info) => {
                if reader.available_bytes() != 0 {
                    let num_in_fences = info.num_in_fences.to_native() as usize;
                    let cmd_size = info.size.to_native() as usize;
                    // Same shape as nr_entries above: both are guest u32s used as an allocation
                    // size before anything is read. This one is transient rather than retained,
                    // but `vec![0; n]` writes, so it is the one that actually touches the pages.
                    let avail = reader.available_bytes();
                    if cmd_size > avail || num_in_fences > avail / size_of::<Le64>() {
                        return Err(GpuResponse::ErrUnspec);
                    }
                    let mut cmd_buf = vec![0; cmd_size];
                    let mut fence_ids: Vec<u64> = Vec::with_capacity(num_in_fences);
                    let ctx_id = info.hdr.ctx_id.to_native();

                    for _ in 0..num_in_fences {
                        match reader.read_obj::<Le64>() {
                            Ok(fence_id) => {
                                fence_ids.push(fence_id.to_native());
                            }
                            Err(_) => return Err(GpuResponse::ErrUnspec),
                        }
                    }

                    if reader.read_exact(&mut cmd_buf[..]).is_ok() {
                        self.virtio_gpu
                            .submit_command(ctx_id, &mut cmd_buf[..], &fence_ids[..])
                    } else {
                        Err(GpuResponse::ErrInvalidParameter)
                    }
                } else {
                    // Silently accept empty command buffers to allow for
                    // benchmarking.
                    Ok(GpuResponse::OkNoData)
                }
            }
            GpuCommand::ResourceCreateBlob(info) => {
                let resource_id = info.resource_id.to_native();
                let ctx_id = info.hdr.ctx_id.to_native();

                let resource_create_blob = ResourceCreateBlob {
                    blob_mem: info.blob_mem.to_native(),
                    blob_flags: info.blob_flags.to_native(),
                    blob_id: info.blob_id.to_native(),
                    size: info.size.to_native(),
                };

                let entry_count = info.nr_entries.to_native();
                if reader.available_bytes() == 0 && entry_count > 0 {
                    return Err(GpuResponse::ErrUnspec);
                }
                let entry_count = checked_entry_count(entry_count, reader.available_bytes())?;

                let mut vecs = Vec::with_capacity(entry_count);
                for _ in 0..entry_count {
                    match reader.read_obj::<virtio_gpu_mem_entry>() {
                        Ok(entry) => {
                            let addr = GuestAddress(entry.addr.to_native());
                            let len = entry.length.to_native() as usize;
                            vecs.push((addr, len))
                        }
                        Err(_) => return Err(GpuResponse::ErrUnspec),
                    }
                }

                self.virtio_gpu.resource_create_blob(
                    ctx_id,
                    resource_id,
                    resource_create_blob,
                    vecs,
                    mem,
                )
            }
            GpuCommand::SetScanoutBlob(info) => {
                let scanout_id = info.scanout_id.to_native();
                let resource_id = info.resource_id.to_native();
                let virtio_gpu_format = info.format.to_native();
                let width = info.width.to_native();
                let height = info.height.to_native();
                let mut strides: [u32; 4] = [0; 4];
                let mut offsets: [u32; 4] = [0; 4];

                // As of v4.19, virtio-gpu kms only really uses these formats.  If that changes,
                // the following may have to change too.
                let drm_format = match virtio_gpu_format {
                    VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM => DrmFormat::new(b'X', b'R', b'2', b'4'),
                    VIRTIO_GPU_FORMAT_B8G8R8A8_UNORM => DrmFormat::new(b'A', b'R', b'2', b'4'),
                    VIRTIO_GPU_FORMAT_R8G8B8A8_UNORM => DrmFormat::new(b'A', b'B', b'2', b'4'),
                    VIRTIO_GPU_FORMAT_R16G16B16A16_FLOAT_DROIDVM => DrmFormat::new(b'A', b'B', b'4', b'H'),
                    _ => {
                        error!("unrecognized virtio-gpu format {}", virtio_gpu_format);
                        return Err(GpuResponse::ErrUnspec);
                    }
                };

                for plane_index in 0..PLANE_INFO_MAX_COUNT {
                    offsets[plane_index] = info.offsets[plane_index].to_native();
                    strides[plane_index] = info.strides[plane_index].to_native();
                }

                let scanout = VirtioScanoutBlobData {
                    width,
                    height,
                    drm_format,
                    strides,
                    offsets,
                    rotation: match info.padding.to_native() {
                        n @ 0x4456_5201..=0x4456_5203 => n & 3,
                        _ => 0,
                    },
                };

                self.virtio_gpu
                    .set_scanout(info.r, scanout_id, resource_id, Some(scanout))
            }
            GpuCommand::ResourceMapBlob(info) => {
                let resource_id = info.resource_id.to_native();
                let offset = info.offset.to_native();
                self.virtio_gpu.resource_map_blob(resource_id, offset)
            }
            GpuCommand::ResourceUnmapBlob(info) => {
                let resource_id = info.resource_id.to_native();
                self.virtio_gpu.resource_unmap_blob(resource_id)
            }
            GpuCommand::GetEdid(info) => self.virtio_gpu.get_edid(info.scanout.to_native()),
        }
    }

    /// Processes virtio messages on `queue`.
    pub fn process_queue(&mut self, mem: &GuestMemory, queue: &dyn QueueReader) -> bool {
        let mut signal_used = false;
        while let Some(desc) = queue.pop() {
            if let Some(ret_desc) = self.process_descriptor(mem, desc) {
                queue.add_used(ret_desc.desc_chain, ret_desc.len);
                signal_used = true;
            }
        }

        signal_used
    }

    fn process_descriptor(
        &mut self,
        mem: &GuestMemory,
        mut desc_chain: DescriptorChain,
    ) -> Option<ReturnDescriptor> {
        let reader = &mut desc_chain.reader;
        let writer = &mut desc_chain.writer;
        let mut resp = Err(GpuResponse::ErrUnspec);
        let mut gpu_cmd = None;
        let mut len = 0;
        match GpuCommand::decode(reader) {
            Ok(cmd) => {
                resp = self.process_gpu_command(mem, cmd, reader);
                gpu_cmd = Some(cmd);
            }
            Err(e) => debug!("descriptor decode error: {}", e),
        }

        let mut gpu_response = match resp {
            Ok(gpu_response) => gpu_response,
            Err(gpu_response) => {
                if let Some(gpu_cmd) = gpu_cmd {
                    // Detaching a resource from a context that is already gone is what teardown
                    // looks like, not a fault: the guest driver destroys the context and frees
                    // its id in postclose, and resources of that context are detached as their
                    // GEM handles go away, which can land either side of it. The resource is
                    // being torn down regardless, so nothing is lost -- but at error level it
                    // fills the log with 732 lines per session that read like a real failure.
                    let expected_during_teardown = matches!(
                        (&gpu_cmd, &gpu_response),
                        (
                            GpuCommand::CtxDetachResource(_),
                            GpuResponse::ErrRutabaga(RutabagaError::InvalidContextId)
                        )
                    );
                    // A display with nowhere to put pixels refuses the cursor plane, and a guest
                    // moving its pointer asks again for every motion sample. The stub backend --
                    // where a GPU device lands when no exporter is bound to its screen -- returns
                    // `Unsupported` from `create_surface` for any parented surface, so a VM whose
                    // picture is somebody else's (the simplefb screen's, or nobody's) printed one
                    // ERROR per pointer sample for as long as it ran. The response the guest gets
                    // is unchanged, and the guest does not read it: cursor commands ride the
                    // cursor queue, which the driver posts to without inspecting the reply. What
                    // changes is that the log stops describing a working configuration as broken;
                    // the one INFO line at display-open already said there is no screen here.
                    let cursor_on_a_screenless_display = matches!(
                        (&gpu_cmd, &gpu_response),
                        (
                            GpuCommand::UpdateCursor(_) | GpuCommand::MoveCursor(_),
                            GpuResponse::ErrDisplay(GpuDisplayError::Unsupported)
                        )
                    );
                    if expected_during_teardown {
                        debug!(
                            "gpu command {:?} arrived after its context went away: {:?}",
                            gpu_cmd, gpu_response
                        );
                    } else if cursor_on_a_screenless_display {
                        debug!(
                            "gpu command {:?}: this display has no plane to put a cursor on",
                            gpu_cmd
                        );
                    } else {
                        error!(
                            "error processing gpu command {:?}: {:?}",
                            gpu_cmd, gpu_response
                        );
                    }
                }
                gpu_response
            }
        };

        // A flush that performed a zero-copy flip parks its display completion fence in
        // virtio_gpu; collect it here regardless of FLAG_FENCE so a stale fence can never leak
        // onto a later, unrelated command.  Without FLAG_FENCE it is dropped -- closed without
        // waiting, which is the pre-fence behaviour the legacy guest path expects.
        let flip_fence = self.virtio_gpu.take_pending_flip_fence();

        if writer.available_bytes() != 0 {
            let mut fence_id = 0;
            let mut renderer_fence_id = 0;
            let mut ctx_id = 0;
            let mut flags = 0;
            let mut ring_idx = 0;
            // Whether a fence was actually created in rutabaga. We only defer the
            // descriptor to wait for a fence if one truly exists. A failed
            // create_fence (e.g. a context-specific fence targeting a context that
            // was invalidated/detached during churn -> ErrRutabaga(InvalidContextId))
            // must NOT leave the guest blocked on a fence that will never complete:
            // that strands the descriptor forever and hard-hangs the whole VM
            // (all vCPUs idle waiting on a GPU fence). Respond with the error instead.
            let mut fence_created = false;
            // A fenced flush with a display fence skips rutabaga entirely: its virtio fence
            // completes when the display fence fires (see complete_flip_fences), not when the
            // renderer is done.  This is what backpressures the guest compositor to the display.
            let mut deferred_flip: Option<SafeDescriptor> = None;
            if let Some(cmd) = gpu_cmd {
                let ctrl_hdr = cmd.ctrl_hdr();
                if ctrl_hdr.flags.to_native() & VIRTIO_GPU_FLAG_FENCE != 0 {
                    flags = ctrl_hdr.flags.to_native();
                    fence_id = ctrl_hdr.fence_id.to_native();
                    ctx_id = ctrl_hdr.ctx_id.to_native();
                    ring_idx = ctrl_hdr.ring_idx;

                    let ring = match flags & VIRTIO_GPU_FLAG_INFO_RING_IDX {
                        0 => VirtioGpuRing::Global,
                        _ => VirtioGpuRing::ContextSpecific { ctx_id, ring_idx },
                    };
                    let allocated_id = self.fence_state.lock().allocate_fence_id(&ring);
                    if let Some(id) = allocated_id {
                        renderer_fence_id = id;
                    }

                    if allocated_id.is_none() {
                        gpu_response = GpuResponse::ErrUnspec;
                    } else if let Some(fence) = flip_fence {
                        deferred_flip = Some(fence);
                    } else {
                        let fence = RutabagaFence {
                            flags,
                            fence_id: renderer_fence_id,
                            ctx_id,
                            ring_idx,
                        };
                        gpu_response = match self.virtio_gpu.create_fence(fence) {
                            Ok(_) => {
                                fence_created = true;
                                gpu_response
                            }
                            Err(fence_resp) => {
                                warn!("create_fence {} -> {:?}", fence_id, fence_resp);
                                fence_resp
                            }
                        };
                    }
                }
            }

            // Prepare the response now, even if it is going to wait until
            // fence is complete.
            match gpu_response.encode(flags, fence_id, ctx_id, ring_idx, writer) {
                Ok(l) => len = l,
                Err(e) => debug!("ctrl queue response encode error: {}", e),
            }

            if let Some(fence) = deferred_flip {
                let ring = match flags & VIRTIO_GPU_FLAG_INFO_RING_IDX {
                    0 => VirtioGpuRing::Global,
                    _ => VirtioGpuRing::ContextSpecific { ctx_id, ring_idx },
                };
                self.fence_state.lock().descs.push(FenceDescriptor {
                    ring: ring.clone(),
                    fence_id: renderer_fence_id,
                    desc_chain,
                    len,
                });
                self.pending_flip_fences.push(PendingFlipFence {
                    ring,
                    fence_id: renderer_fence_id,
                    fence,
                    deadline: std::time::Instant::now() + FLIP_FENCE_TIMEOUT,
                    registered: false,
                });
                return None;
            }

            if fence_created {
                let ring = match flags & VIRTIO_GPU_FLAG_INFO_RING_IDX {
                    0 => VirtioGpuRing::Global,
                    _ => VirtioGpuRing::ContextSpecific { ctx_id, ring_idx },
                };

                // In case the fence is signaled immediately after creation, don't add a return
                // FenceDescriptor.
                let mut fence_state = self.fence_state.lock();
                if renderer_fence_id > *fence_state.completed_fences.get(&ring).unwrap_or(&0) {
                    fence_state.descs.push(FenceDescriptor {
                        ring,
                        fence_id: renderer_fence_id,
                        desc_chain,
                        len,
                    });

                    return None;
                }
            }

            // No fence (or already completed fence), respond now.
        }
        Some(ReturnDescriptor { desc_chain, len })
    }

    pub fn event_poll(&self) {
        self.virtio_gpu.event_poll();
    }
}

#[derive(EventToken, PartialEq, Eq, Clone, Copy, Debug)]
enum WorkerToken {
    CtrlQueue,
    CursorQueue,
    Display,
    GpuControl,
    Sleep,
    Kill,
    ResourceBridge {
        index: usize,
    },
    VirtioGpuPoll,
    /// A zero-copy flip's completion fence signaled; one token covers every pending fence and
    /// the handler polls each to find the signaled ones (they are few and short-lived).
    FlipFence,
    #[cfg(windows)]
    DisplayDescriptorRequest,
}

struct EventManager<'a> {
    pub wait_ctx: WaitContext<WorkerToken>,
    events: Vec<(&'a dyn AsRawDescriptor, WorkerToken)>,
}

impl<'a> EventManager<'a> {
    pub fn new() -> Result<EventManager<'a>> {
        Ok(EventManager {
            wait_ctx: WaitContext::new()?,
            events: vec![],
        })
    }

    pub fn build_with(
        triggers: &[(&'a dyn AsRawDescriptor, WorkerToken)],
    ) -> Result<EventManager<'a>> {
        let mut manager = EventManager::new()?;
        manager.wait_ctx.add_many(triggers)?;

        for (descriptor, token) in triggers {
            manager.events.push((*descriptor, *token));
        }
        Ok(manager)
    }

    pub fn add(&mut self, descriptor: &'a dyn AsRawDescriptor, token: WorkerToken) -> Result<()> {
        self.wait_ctx.add(descriptor, token)?;
        self.events.push((descriptor, token));
        Ok(())
    }

    pub fn delete(&mut self, token: WorkerToken) {
        self.events.retain(|event| {
            if event.1 == token {
                self.wait_ctx.delete(event.0).ok();
                return false;
            }
            true
        });
    }
}

#[derive(Serialize, Deserialize)]
struct WorkerSnapshot {
    fence_state_snapshot: FenceStateSnapshot,
    virtio_gpu_snapshot: VirtioGpuSnapshot,
}

struct WorkerActivateRequest {
    resources: GpuActivationResources,
    hide_venus: bool,
}

/// Whether the guest's driver does not know about blobs in a pool that was shared at boot.
///
/// The answer to RESOURCE_MAP_BLOB for such a blob is an offset into the pool
/// (VIRTIO_GPU_MAP_INFO_POOL). Linux's own driver does not look at that and lets the program map
/// the BAR, where nothing is: the first access is a SIGBUS. DroidVM's driver takes
/// VIRTIO_GPU_F_CREATE_GUEST_HANDLE, which Linux's doesn't have. Not offered, it says nothing.
fn driver_misses_pools(offered: u64, acked: u64) -> bool {
    let known = 1u64 << VIRTIO_GPU_F_CREATE_GUEST_HANDLE;
    offered & known != 0 && acked & known == 0
}

enum WorkerRequest {
    Activate(WorkerActivateRequest),
    Suspend,
    Reset,
    Snapshot,
    Restore(WorkerSnapshot),
}

enum WorkerResponse {
    Ok,
    Suspend(GpuDeactivationResources),
    Snapshot(WorkerSnapshot),
}

struct GpuActivationResources {
    mem: GuestMemory,
    interrupt: Interrupt,
    ctrl_queue: SharedQueueReader,
    cursor_queue: LocalQueueReader,
}

struct GpuDeactivationResources {
    queues: Option<Vec<Queue>>,
}

const BOOT_FRAME_INTERVAL: Duration = Duration::from_millis(66);

struct BootFramebuffer {
    memory: GuestMemory,
    address: GuestAddress,
    width: u32,
    height: u32,
    stride: u32,
    pixels: Vec<u8>,
    last_present: Option<std::time::Instant>,
}

struct Worker {
    request_receiver: mpsc::Receiver<WorkerRequest>,
    response_sender: mpsc::Sender<anyhow::Result<WorkerResponse>>,
    exit_evt_wrtube: SendTube,
    gpu_control_tube: Tube,
    resource_bridges: ResourceBridges,
    suspend_evt: Event,
    kill_evt: Event,
    state: Frontend,
    fence_state: Arc<Mutex<FenceState>>,
    fence_handler_resources: Arc<Mutex<Option<FenceHandlerActivationResources<SharedQueueReader>>>>,
    #[cfg(windows)]
    gpu_display_wait_descriptor_ctrl_rd: RecvTube,
    activation_resources: Option<GpuActivationResources>,
    boot_framebuffer: Option<BootFramebuffer>,
    boot_fb_mem: Option<GuestMemory>,
}

#[derive(Copy, Clone)]
enum WorkerStopReason {
    Sleep,
    Kill,
}

enum WorkerState {
    Inactive,
    Active,
    Error,
}

impl Worker {
    fn new(
        rutabaga_builder: RutabagaBuilder,
        rutabaga_server_descriptor: Option<RutabagaDescriptor>,
        display_backends: Vec<DisplayBackend>,
        display_taps: Vec<DisplayTapBackend>,
        display_params: Vec<GpuDisplayParameters>,
        display_event: Arc<AtomicBool>,
        mapper: Arc<Mutex<Option<Box<dyn SharedMemoryMapper>>>>,
        event_devices: Vec<EventDevice>,
        external_blob: bool,
        fixed_blob_mapping: bool,
        udmabuf: bool,
        request_receiver: mpsc::Receiver<WorkerRequest>,
        response_sender: mpsc::Sender<anyhow::Result<WorkerResponse>>,
        exit_evt_wrtube: SendTube,
        gpu_control_tube: Tube,
        resource_bridges: ResourceBridges,
        suspend_evt: Event,
        kill_evt: Event,
        #[cfg(windows)] mut wndproc_thread: Option<WindowProcedureThread>,
        #[cfg(windows)] gpu_display_wait_descriptor_ctrl_rd: RecvTube,
        #[cfg(windows)] gpu_display_wait_descriptor_ctrl_wr: SendTube,
        snapshot_scratch_directory: Option<PathBuf>,
        dmabuf_import_capped: bool,
        boot_framebuffer: Option<BootFramebuffer>,
    ) -> anyhow::Result<Worker> {
        let fence_state = Arc::new(Mutex::new(Default::default()));
        let fence_handler_resources = Arc::new(Mutex::new(None));
        let fence_handler =
            create_fence_handler(fence_handler_resources.clone(), fence_state.clone());
        let rutabaga = rutabaga_builder.build(fence_handler, rutabaga_server_descriptor)?;
        let mut virtio_gpu = build(
            &display_backends,
            &display_taps,
            display_params,
            display_event,
            rutabaga,
            mapper,
            external_blob,
            fixed_blob_mapping,
            #[cfg(windows)]
            &mut wndproc_thread,
            udmabuf,
            #[cfg(windows)]
            gpu_display_wait_descriptor_ctrl_wr,
            snapshot_scratch_directory,
            dmabuf_import_capped,
        )
        .ok_or_else(|| anyhow!("failed to build virtio gpu"))?;

        for event_device in event_devices {
            virtio_gpu
                .import_event_device(event_device)
                // We lost the `EventDevice`, so fail hard.
                .context("failed to import event device")?;
        }

        Ok(Worker {
            request_receiver,
            response_sender,
            exit_evt_wrtube,
            gpu_control_tube,
            resource_bridges,
            suspend_evt,
            kill_evt,
            state: Frontend::new(virtio_gpu, fence_state.clone()),
            fence_state,
            fence_handler_resources,
            #[cfg(windows)]
            gpu_display_wait_descriptor_ctrl_rd,
            activation_resources: None,
            boot_framebuffer,
            boot_fb_mem: None,
        })
    }

    fn boot_frame_pending(&self) -> bool {
        self.boot_framebuffer.is_some() && self.state.virtio_gpu.boot_surface_available()
    }

    fn present_boot_frame(state: &mut Frontend, boot_framebuffer: &mut Option<BootFramebuffer>) {
        let Some(fb) = boot_framebuffer.as_mut() else { return };
        if !state.virtio_gpu.boot_surface_available() {
            return;
        }
        let now = std::time::Instant::now();
        if fb.last_present.is_some_and(|last| now - last < BOOT_FRAME_INTERVAL) {
            return;
        }
        fb.last_present = Some(now);
        let result = fb.memory.read_exact_at_addr(&mut fb.pixels, fb.address)
            .context("reading GPU boot framebuffer")
            .and_then(|()| {
                state.virtio_gpu.present_boot_frame(&ScanoutFrame {
                    bytes: &fb.pixels,
                    stride: fb.stride,
                    width: fb.width,
                    height: fb.height,
                    fourcc: DRM_FORMAT_XRGB8888,
                    damage: Damage::Full,
                }).context("presenting GPU boot framebuffer")
            });
        if let Err(err) = result {
            warn!("{err:#}");
            *boot_framebuffer = None;
        }
    }

    fn run(&mut self) {
        // This loop effectively only runs while the worker is inactive. Once activated via
        // a `WorkerRequest::Activate`, the worker will remain in `run_until_sleep_or_exit()`
        // until suspended via `kill_evt` or `suspend_evt` being signaled.
        //
        // A guest with no virtio-gpu driver resets the device on its way out of the firmware and
        // never activates it again -- Windows, whose Basic Display Driver only knows the linear
        // framebuffer the firmware left behind. This thread then parks here for the rest of the
        // VM's life, which is correct: that guest is painting the simplefb screen, and the
        // simplefb screen has its own exporter to paint it on. This device's screen keeps the
        // last frame the firmware put there, and nothing about that is this thread's to fix.
        loop {
            let request = if self.boot_frame_pending() {
                Self::present_boot_frame(&mut self.state, &mut self.boot_framebuffer);
                match self.request_receiver.recv_timeout(BOOT_FRAME_INTERVAL) {
                    Ok(request) => request,
                    Err(mpsc::RecvTimeoutError::Timeout) => {
                        if matches!(self.state.process_display(), ProcessDisplayResult::CloseRequested) {
                            let _ = self.exit_evt_wrtube.send::<VmEventType>(&VmEventType::Exit);
                        }
                        continue;
                    }
                    Err(mpsc::RecvTimeoutError::Disconnected) => return,
                }
            } else if self.state.virtio_gpu.has_boot_linear_fb() {
                match self
                    .request_receiver
                    .recv_timeout(self.state.virtio_gpu.boot_linear_fb_poll_interval())
                {
                    Ok(r) => r,
                    Err(mpsc::RecvTimeoutError::Timeout) => {
                        if let Some(mem) = &self.boot_fb_mem {
                            self.state.virtio_gpu.poll_boot_linear_fb(mem);
                            let _ = self.state.virtio_gpu.process_display();
                        }
                        continue;
                    }
                    Err(mpsc::RecvTimeoutError::Disconnected) => {
                        info!("virtio gpu worker connection ended, exiting.");
                        return;
                    }
                }
            } else {
                match self.request_receiver.recv() {
                    Ok(r) => r,
                    Err(_) => {
                        info!("virtio gpu worker connection ended, exiting.");
                        return;
                    }
                }
            };

            match request {
                WorkerRequest::Activate(request) => {
                    let response = self.on_activate(request).map(|_| WorkerResponse::Ok);
                    self.response_sender
                        .send(response)
                        .expect("failed to send gpu worker response for activate");

                    let stop_reason = self
                        .run_until_sleep_or_exit()
                        .expect("failed to run gpu worker processing");

                    if let WorkerStopReason::Kill = stop_reason {
                        break;
                    }
                }
                WorkerRequest::Suspend => {
                    let response = self.on_suspend().map(WorkerResponse::Suspend);
                    self.response_sender
                        .send(response)
                        .expect("failed to send gpu worker response for suspend");
                }
                WorkerRequest::Reset => {
                    let response = self.on_reset().map(|_| WorkerResponse::Ok);
                    self.response_sender
                        .send(response)
                        .expect("failed to send gpu worker response for reset");
                }
                WorkerRequest::Snapshot => {
                    let response = self.on_snapshot().map(WorkerResponse::Snapshot);
                    self.response_sender
                        .send(response)
                        .expect("failed to send gpu worker response for snapshot");
                }
                WorkerRequest::Restore(snapshot) => {
                    let response = self.on_restore(snapshot).map(|_| WorkerResponse::Ok);
                    self.response_sender
                        .send(response)
                        .expect("failed to send gpu worker response for restore");
                }
            }
        }
    }

    fn on_activate(&mut self, request: WorkerActivateRequest) -> anyhow::Result<()> {
        self.state.virtio_gpu.stop_boot_linear_fb();
        self.state.virtio_gpu.hide_venus(request.hide_venus);
        self.boot_fb_mem = None;
        self.fence_handler_resources
            .lock()
            .replace(FenceHandlerActivationResources {
                mem: request.resources.mem.clone(),
                ctrl_queue: request.resources.ctrl_queue.clone(),
            });

        self.state
            .virtio_gpu
            .resume(&request.resources.mem)
            .context("gpu worker failed to activate virtio frontend")?;

        self.activation_resources = Some(request.resources);

        Ok(())
    }

    fn on_suspend(&mut self) -> anyhow::Result<GpuDeactivationResources> {
        self.state
            .virtio_gpu
            .suspend()
            .context("failed to suspend VirtioGpu")?;

        self.fence_handler_resources.lock().take();

        let queues = if let Some(activation_resources) = self.activation_resources.take() {
            Some(vec![
                match Arc::try_unwrap(activation_resources.ctrl_queue.queue) {
                    Ok(x) => x.into_inner(),
                    Err(_) => panic!("too many refs on ctrl_queue"),
                },
                activation_resources.cursor_queue.queue.into_inner(),
            ])
        } else {
            None
        };

        Ok(GpuDeactivationResources { queues })
    }

    fn on_reset(&mut self) -> anyhow::Result<()> {
        // Retain GuestMemory for post-ExitBootServices boot linear FB polling (if active).
        self.boot_fb_mem = self.activation_resources.as_ref().map(|r| r.mem.clone());
        // Deactivate without tearing down: release the virtqueues/interrupt and the fence
        // handler's activation resources, but keep the worker thread + rutabaga/render server
        // alive so the next activate() succeeds. (rutabaga is intentionally NOT suspended here --
        // on_activate() resumes unconditionally, which already happens on the very first activate,
        // so an unpaired resume is safe.)
        self.fence_handler_resources.lock().take();
        self.activation_resources = None;
        // Descriptors and display fences belong to the queues being reset.
        // Never return them through the replacement control queue. Renderer
        // IDs keep increasing so late callbacks cannot retire new submissions.
        self.fence_state.lock().reset();
        self.state.pending_flip_fences.clear();
        // Drop all guest resources/contexts so the next guest (e.g. the OS after UEFI firmware
        // used then reset the device) can recreate resource ids from a clean slate.
        self.state
            .virtio_gpu
            .reset()
            .context("failed to reset VirtioGpu")?;
        Ok(())
    }

    fn on_snapshot(&mut self) -> anyhow::Result<WorkerSnapshot> {
        Ok(WorkerSnapshot {
            fence_state_snapshot: self.fence_state.lock().snapshot(),
            virtio_gpu_snapshot: self
                .state
                .virtio_gpu
                .snapshot()
                .context("failed to snapshot VirtioGpu")?,
        })
    }

    fn on_restore(&mut self, snapshot: WorkerSnapshot) -> anyhow::Result<()> {
        self.fence_state
            .lock()
            .restore(snapshot.fence_state_snapshot);

        self.state
            .virtio_gpu
            .restore(snapshot.virtio_gpu_snapshot)
            .context("failed to restore VirtioGpu")?;

        Ok(())
    }

    fn run_until_sleep_or_exit(&mut self) -> anyhow::Result<WorkerStopReason> {
        let activation_resources = self
            .activation_resources
            .as_ref()
            .context("virtio gpu worker missing activation resources")?;

        let display_desc =
            SafeDescriptor::try_from(&*self.state.display().borrow() as &dyn AsRawDescriptor)
                .context("failed getting event descriptor for display")?;

        let ctrl_evt = activation_resources
            .ctrl_queue
            .queue
            .lock()
            .event()
            .try_clone()
            .context("failed to clone queue event")?;
        let cursor_evt = activation_resources
            .cursor_queue
            .queue
            .borrow()
            .event()
            .try_clone()
            .context("failed to clone queue event")?;

        let mut event_manager = EventManager::build_with(&[
            (&ctrl_evt, WorkerToken::CtrlQueue),
            (&cursor_evt, WorkerToken::CursorQueue),
            (&display_desc, WorkerToken::Display),
            (
                self.gpu_control_tube.get_read_notifier(),
                WorkerToken::GpuControl,
            ),
            (&self.suspend_evt, WorkerToken::Sleep),
            (&self.kill_evt, WorkerToken::Kill),
            #[cfg(windows)]
            (
                self.gpu_display_wait_descriptor_ctrl_rd.get_read_notifier(),
                WorkerToken::DisplayDescriptorRequest,
            ),
        ])
        .context("failed creating gpu worker WaitContext")?;

        let poll_desc: SafeDescriptor;
        if let Some(desc) = self.state.virtio_gpu.poll_descriptor() {
            poll_desc = desc;
            event_manager
                .add(&poll_desc, WorkerToken::VirtioGpuPoll)
                .context("failed adding poll event to WaitContext")?;
        }

        self.resource_bridges
            .add_to_wait_context(&mut event_manager.wait_ctx);

        // TODO(davidriley): The entire main loop processing is somewhat racey and incorrect with
        // respect to cursor vs control queue processing.  As both currently and originally
        // written, while the control queue is only processed/read from after the the cursor queue
        // is finished, the entire queue will be processed at that time.  The end effect of this
        // racyiness is that control queue descriptors that are issued after cursors descriptors
        // might be handled first instead of the other way around.  In practice, the cursor queue
        // isn't used so this isn't a huge issue.

        let (mut last_has_consumer, mut last_consumer_gen) =
            self.state.virtio_gpu.display_consumer_state();

        loop {
            // A pending flip fence bounds the wait: its fd wakes us the moment the display is
            // done, and the deadline turns a fence that never fires into a bounded hiccup
            // instead of a frozen guest compositor.
            Self::present_boot_frame(&mut self.state, &mut self.boot_framebuffer);
            let mut deadline = self.state.next_flip_fence_deadline();
            if self.boot_framebuffer.is_some() && self.state.virtio_gpu.boot_surface_available() {
                let boot_deadline = std::time::Instant::now() + BOOT_FRAME_INTERVAL;
                deadline = Some(deadline.map_or(boot_deadline, |deadline| deadline.min(boot_deadline)));
            }
            let events = match deadline {
                Some(deadline) => {
                    let timeout = deadline
                        .saturating_duration_since(std::time::Instant::now())
                        .max(Duration::from_millis(1));
                    event_manager
                        .wait_ctx
                        .wait_timeout(timeout)
                        .context("failed polling for gpu worker events")?
                }
                None => event_manager
                    .wait_ctx
                    .wait()
                    .context("failed polling for gpu worker events")?,
            };

            let mut signal_used_cursor = false;
            let mut signal_used_ctrl = false;
            let mut ctrl_available = false;
            let mut display_available = false;
            let mut needs_config_interrupt = false;

            // Remove event triggers that have been hung-up to prevent unnecessary worker wake-ups
            // (see b/244486346#comment62 for context).  FlipFence fds are exempt: their
            // completion sweep below owns their registration lifecycle.
            for event in events
                .iter()
                .filter(|e| e.is_hungup && !matches!(e.token, WorkerToken::FlipFence))
            {
                error!(
                    "unhandled virtio-gpu worker event hang-up detected: {:?}",
                    event.token
                );
                event_manager.delete(event.token);
            }

            for event in events.iter().filter(|e| e.is_readable) {
                match event.token {
                    WorkerToken::CtrlQueue => {
                        let _ = ctrl_evt.wait();
                        // Set flag that control queue is available to be read, but defer reading
                        // until rest of the events are processed.
                        ctrl_available = true;
                    }
                    WorkerToken::CursorQueue => {
                        let _ = cursor_evt.wait();
                        if self.state.process_queue(
                            &activation_resources.mem,
                            &activation_resources.cursor_queue,
                        ) {
                            signal_used_cursor = true;
                        }
                    }
                    WorkerToken::Display => {
                        // We only need to process_display once-per-wake, regardless of how many
                        // WorkerToken::Display events are received.
                        display_available = true;
                    }
                    #[cfg(windows)]
                    WorkerToken::DisplayDescriptorRequest => {
                        if let Ok(req) = self
                            .gpu_display_wait_descriptor_ctrl_rd
                            .recv::<ModifyWaitContext>()
                        {
                            match req {
                                ModifyWaitContext::Add(desc) => {
                                    if let Err(e) =
                                        event_manager.wait_ctx.add(&desc, WorkerToken::Display)
                                    {
                                        error!(
                                            "failed to add extra descriptor from display \
                                             to GPU worker wait context: {:?}",
                                            e
                                        )
                                    }
                                }
                            }
                        } else {
                            error!("failed to receive ModifyWaitContext request.")
                        }
                    }
                    WorkerToken::GpuControl => {
                        let req = self
                            .gpu_control_tube
                            .recv()
                            .context("failed to recv from gpu control socket")?;
                        let resp = self.state.process_gpu_control_command(req);

                        if let GpuControlResult::DisplaysUpdated = resp {
                            needs_config_interrupt = true;
                        }

                        self.gpu_control_tube
                            .send(&resp)
                            .context("failed to send gpu control socket response")?;
                    }
                    WorkerToken::ResourceBridge { index } => {
                        self.resource_bridges.set_should_process(index);
                    }
                    WorkerToken::VirtioGpuPoll => {
                        self.state.event_poll();
                    }
                    WorkerToken::FlipFence => {
                        // Handled by the completion sweep after queue processing; the wake-up
                        // itself is all this event needed to accomplish.
                    }
                    WorkerToken::Sleep => {
                        return Ok(WorkerStopReason::Sleep);
                    }
                    WorkerToken::Kill => {
                        return Ok(WorkerStopReason::Kill);
                    }
                }
            }

            if display_available {
                match self.state.process_display() {
                    ProcessDisplayResult::CloseRequested => {
                        let _ = self.exit_evt_wrtube.send::<VmEventType>(&VmEventType::Exit);
                    }
                    ProcessDisplayResult::Error(_e) => {
                        base::error!("Display processing failed, disabling display event handler.");
                        event_manager.delete(WorkerToken::Display);
                    }
                    ProcessDisplayResult::Success => (),
                };
            }

            // Re-present active scanouts when a display consumer attaches (woken via
            // WorkerToken::Display's Event in wait_ctx, with zero polling while idle).
            // When `display_available` was set, `process_display()` already checked
            // `take_consumer_arrival()` and called `represent_scanouts()`.
            let (has_consumer, consumer_gen) = self.state.virtio_gpu.display_consumer_state();
            let consumer_reattached =
                has_consumer && (!last_has_consumer || consumer_gen != last_consumer_gen);
            last_has_consumer = has_consumer;
            last_consumer_gen = consumer_gen;
            if consumer_reattached && !display_available {
                self.state.virtio_gpu.re_present_scanouts();
            }

            if ctrl_available
                && self
                    .state
                    .process_queue(&activation_resources.mem, &activation_resources.ctrl_queue)
            {
                signal_used_ctrl = true;
            }

            // Process the entire control queue before the resource bridge in case a resource is
            // created or destroyed by the control queue. Processing the resource bridge first may
            // lead to a race condition.
            // TODO(davidriley): This is still inherently racey if both the control queue request
            // and the resource bridge request come in at the same time after the control queue is
            // processed above and before the corresponding bridge is processed below.
            self.resource_bridges
                .process_resource_bridges(&mut self.state, &mut event_manager.wait_ctx);

            // Flip fences: register the ones queue processing just parked, then complete every
            // one that signaled (or expired).  Runs every iteration -- the wait above was woken
            // either by the fence fd itself or bounded by its deadline.
            self.state.register_flip_fences(&event_manager.wait_ctx);
            if self
                .state
                .complete_flip_fences(&activation_resources.ctrl_queue, &event_manager.wait_ctx)
            {
                signal_used_ctrl = true;
            }

            if signal_used_ctrl {
                activation_resources.ctrl_queue.signal_used();
            }

            if signal_used_cursor {
                activation_resources.cursor_queue.signal_used();
            }

            if needs_config_interrupt {
                activation_resources.interrupt.signal_config_changed();
            }
        }
    }
}

/// Indicates a backend that should be tried for the gpu to use for display.
///
/// Several instances of this enum are used in an ordered list to give the gpu device many backends
/// to use as fallbacks in case some do not work.
#[derive(Clone)]
pub enum DisplayBackend {
    #[cfg(any(target_os = "android", target_os = "linux"))]
    /// Use the wayland backend with the given socket path if given.
    Wayland(Option<PathBuf>),
    #[cfg(any(target_os = "android", target_os = "linux"))]
    /// Open a connection to the X server at the given display if given.
    X(Option<String>),
    /// Emulate a display without actually displaying it.
    Stub,
    #[cfg(windows)]
    /// Open a window using WinAPI.
    WinApi,
    #[cfg(feature = "android_display")]
    /// The display buffer is backed by an Android surface. The surface is set via an AIDL service
    /// that the backend hosts. Currently, the AIDL service is registered to the service manager
    /// using the name given here. The entity holding the surface is expected to locate the service
    /// via this name, and pass the surface to it.
    Android(String),
    #[cfg(feature = "kms_display")]
    Kms { card: PathBuf, split: bool },
    #[cfg(feature = "vnc")]
    /// Start a VNC server for remote display access on a TCP address.
    ///
    /// Named fields rather than a tuple: the list is long enough that "which of these is which" at
    /// the call site is exactly the kind of question a struct answers for free.
    VncTcp {
        addr: String,
        width: u32,
        height: u32,
        password: Option<String>,
        /// Whether this binding may run the hardware H.264 encoder and serve the stream to RFB
        /// clients that ask for encoding 50. Resolved by the caller from the transport ceiling
        /// (see `VncConfig::h264_enabled`); there is no port, the stream rides `addr`.
        hw_encode: bool,
        /// This binding's own absolute pointer and keyboard, parked until the sink is built.
        ///
        /// Behind an `Arc<Mutex<..>>` because of what this enum is: a CLONEABLE entry in a
        /// try-in-turn chain whose `build` takes `&self`. An `EventDevice` owns a socket and can be
        /// neither cloned nor moved out of a `&self`, so the devices are parked here and taken by
        /// whichever `build` call succeeds. The chain stops at the first success, so they are taken
        /// at most once; if this entry declines, the next backend leaves them alone and they are
        /// dropped with the config.
        ///
        /// Empty inside means `view-only=true` -- a binding that was given no input devices -- which
        /// is a different thing from devices already taken, but neither can reach a second `build`.
        /// The lock is an artifact of `&self`, not of sharing: after `build`, one thread owns them.
        vnc_input: Arc<Mutex<VncBindingInput>>,
    },
    #[cfg(feature = "webrtc")]
    /// Serve the screen to browsers over WebRTC, hardware-encoded; `addr` is the plain-HTTP
    /// listener for the viewer page and the offer/answer exchange.
    WebRtc {
        addr: String,
        width: u32,
        height: u32,
        token: Option<String>,
        stun: Vec<String>,
        /// Whether H.265 is offered next to H.264 (`codec=auto`).
        allow_h265: bool,
        /// `bitrate=`, in bits per second: the encoder's fixed rate and REMB ceiling.
        bitrate_bps: Option<u32>,
        /// `adapt=`: whether REMB may lower the rate.
        adapt: bool,
        /// The screen's refresh rate, declared to the encoder.
        frame_rate: u32,
        /// Parked exactly as for `VncTcp`, for the same reason: the input devices are the same
        /// per-screen tablet and keyboard, only the transport carrying the events differs.
        input: Arc<Mutex<VncBindingInput>>,
    },
}

/// A display bound to the same screen as the device's own and fed every frame it is: a network
/// viewer beside the presenter. See `GpuDisplay::add_tap`.
#[derive(Clone)]
pub struct DisplayTapBackend {
    pub backend: DisplayBackend,
    /// Whether this tap's binding capped its transport to a CPU copy. Per tap, because the ceiling
    /// belongs to the binding, and the presenter's own is `Gpu::cap_transport_to_cpu`.
    pub capped: bool,
}

impl DisplayBackend {
    /// What this entry is called when the chain reports which of them opened and which declined.
    ///
    /// Deliberately not the `Debug` derive: the Android and VNC variants carry a service name and
    /// a listen address, and a log line about which backend opened is not the place to repeat
    /// either. What a reader needs is which kind it was.
    fn name(&self) -> &'static str {
        match self {
            #[cfg(any(target_os = "android", target_os = "linux"))]
            DisplayBackend::Wayland(_) => "wayland",
            #[cfg(any(target_os = "android", target_os = "linux"))]
            DisplayBackend::X(_) => "x",
            DisplayBackend::Stub => "stub",
            #[cfg(feature = "kms_display")]
            DisplayBackend::Kms { .. } => "kms",
            #[cfg(windows)]
            DisplayBackend::WinApi => "winapi",
            #[cfg(feature = "android_display")]
            DisplayBackend::Android(_) => "android",
            #[cfg(feature = "vnc")]
            DisplayBackend::VncTcp { .. } => "vnc",
            #[cfg(feature = "webrtc")]
            DisplayBackend::WebRtc { .. } => "webrtc",
        }
    }

    fn build(
        &self,
        #[cfg(windows)] wndproc_thread: &mut Option<WindowProcedureThread>,
        #[cfg(windows)] gpu_display_wait_descriptor_ctrl: SendTube,
    ) -> std::result::Result<GpuDisplay, GpuDisplayError> {
        match self {
            #[cfg(any(target_os = "android", target_os = "linux"))]
            DisplayBackend::Wayland(path) => GpuDisplay::open_wayland(path.as_ref()),
            #[cfg(any(target_os = "android", target_os = "linux"))]
            DisplayBackend::X(display) => GpuDisplay::open_x(display.as_deref()),
            DisplayBackend::Stub => GpuDisplay::open_stub(),
            #[cfg(feature = "kms_display")]
            DisplayBackend::Kms { card, split } => GpuDisplay::open_kms(card, *split),
            #[cfg(windows)]
            DisplayBackend::WinApi => match wndproc_thread.take() {
                Some(wndproc_thread) => GpuDisplay::open_winapi(
                    wndproc_thread,
                    /* win_metrics= */ None,
                    gpu_display_wait_descriptor_ctrl,
                    None,
                ),
                None => {
                    error!("wndproc_thread is none");
                    Err(GpuDisplayError::Allocate)
                }
            },
            #[cfg(feature = "android_display")]
            DisplayBackend::Android(service_name) => GpuDisplay::open_android(service_name),
            #[cfg(feature = "vnc")]
            DisplayBackend::VncTcp {
                addr,
                width,
                height,
                password,
                hw_encode,
                vnc_input,
            } => {
                let input = std::mem::take(&mut *vnc_input.lock());
                GpuDisplay::open_vnc_tcp(
                    addr,
                    *width,
                    *height,
                    password.clone(),
                    *hw_encode,
                    input.tablet,
                    input.keyboard,
                )
            }
            #[cfg(feature = "webrtc")]
            DisplayBackend::WebRtc {
                addr,
                width,
                height,
                token,
                stun,
                allow_h265,
                bitrate_bps,
                adapt,
                frame_rate,
                input,
            } => {
                let input = std::mem::take(&mut *input.lock());
                GpuDisplay::open_webrtc(
                    addr,
                    *width,
                    *height,
                    token.clone(),
                    stun.clone(),
                    *allow_h265,
                    *bitrate_bps,
                    *adapt,
                    *frame_rate,
                    input.tablet,
                    input.keyboard,
                )
            }
        }
    }
}

pub struct Gpu {
    boot_drm_pool: Option<[u8; boot_pool::CONFIG_SIZE]>,
    vram_budget: Option<[u8; boot_pool::VRAM_CONFIG_SIZE]>,
    exit_evt_wrtube: SendTube,
    pub gpu_control_tube: Option<Tube>,
    mapper: Arc<Mutex<Option<Box<dyn SharedMemoryMapper>>>>,
    resource_bridges: Option<ResourceBridges>,
    event_devices: Option<Vec<EventDevice>>,
    worker_suspend_evt: Option<Event>,
    worker_request_sender: Option<mpsc::Sender<WorkerRequest>>,
    worker_response_receiver: Option<mpsc::Receiver<anyhow::Result<WorkerResponse>>>,
    worker_state: WorkerState,
    worker_thread: Option<WorkerThread<()>>,
    display_backends: Vec<DisplayBackend>,
    /// Further sinks of this device's screen; see `set_display_taps`.
    display_taps: Vec<DisplayTapBackend>,
    display_params: Vec<GpuDisplayParameters>,
    /// What the guest is told in `virtio_gpu_config.num_scanouts`. Zero means render-only.
    num_scanouts: u32,
    display_event: Arc<AtomicBool>,
    rutabaga_builder: RutabagaBuilder,
    pci_address: Option<PciAddress>,
    pci_bar_size: u64,
    external_blob: bool,
    fixed_blob_mapping: bool,
    rutabaga_component: RutabagaComponentType,
    #[cfg(windows)]
    wndproc_thread: Option<WindowProcedureThread>,
    base_features: u64,
    udmabuf: bool,
    rutabaga_server_descriptor: Option<SafeDescriptor>,
    #[cfg(windows)]
    /// Because the Windows GpuDisplay can't expose an epollfd, it has to inform the GPU worker
    /// which descriptors to add to its wait context. That's what this Tube is used for (it is
    /// provided to each display backend.
    gpu_display_wait_descriptor_ctrl_wr: SendTube,
    #[cfg(windows)]
    /// The GPU worker uses this Tube to receive the descriptors that should be added to its wait
    /// context.
    gpu_display_wait_descriptor_ctrl_rd: Option<RecvTube>,
    capset_mask: u64,
    /// What the guest's driver took of `features()`, since the last reset.
    acked_features: u64,
    #[cfg(any(target_os = "android", target_os = "linux"))]
    gpu_cgroup_path: Option<PathBuf>,
    snapshot_scratch_directory: Option<PathBuf>,
    /// Whether the exporter bound to this device's screen capped its transport to a CPU copy.
    ///
    /// Not a `GpuParameters` field, and that is the point: the ceiling belongs to the *binding*
    /// between one exporter and one screen (`--vnc-server ...,transport-cap=`, `
    /// --android-display-service ...,transport-cap=`), not to the GPU device, which has no opinion
    /// about how its frames leave. Set after construction because that is where a caller can read
    /// the binding -- `Gpu::new` takes the display backends but not the config they came from.
    dmabuf_import_capped: bool,
    boot_framebuffer: Option<BootFramebuffer>,
    boot_framebuffer_offset: Option<u64>,
}

/// Default real time priority for the virtio-gpu worker thread.
///
/// The worker sits between a guest that is blocked on a fence and a GPU that has already finished:
/// every millisecond it spends waiting for a timeslice is a millisecond added to frame latency. It
/// is also, unlike a vcpu, guaranteed to block rather than spin -- its whole loop is
/// `WaitContext::wait()` plus blocking KGSL ioctls -- so a high priority costs nothing when there is
/// no work and cannot monopolize a CPU when there is.
#[cfg(any(target_os = "android", target_os = "linux"))]
const DEFAULT_GPU_RT_LEVEL: u16 = 97;

/// Promotes the calling thread to `SCHED_FIFO` for the virtio-gpu worker.
///
/// `CROSVM_GPU_RT_PRIO` overrides the level; `0`/`off` opts out entirely. Failure is not fatal --
/// without `CAP_SYS_NICE` or a high enough `RLIMIT_RTPRIO` the worker simply stays on CFS, which is
/// the pre-existing behaviour.
///
/// Call this *after* renderer and display init. The FIFO policy is inherited by threads created
/// afterwards, and init is what spawns the LibVNCServer event loop -- a CPU-hungry encode thread
/// that must not land on RT.
#[cfg(any(target_os = "android", target_os = "linux"))]
fn set_gpu_worker_rt_prio() {
    let prio = match std::env::var("CROSVM_GPU_RT_PRIO") {
        Ok(v) => {
            let v = v.trim().to_lowercase();
            if v == "off" || v == "false" {
                0
            } else {
                match v.parse::<u16>() {
                    Ok(p) if p <= 99 => p,
                    _ => {
                        warn!(
                            "invalid CROSVM_GPU_RT_PRIO={:?}, using default {}",
                            v, DEFAULT_GPU_RT_LEVEL
                        );
                        DEFAULT_GPU_RT_LEVEL
                    }
                }
            }
        }
        // Absent -> do not set real-time scheduling at all. RT is opt-in: the daemon only exports
        // CROSVM_GPU_RT_PRIO when the graphics tab's switch is on. (An explicit "off"/"0" also
        // disables it; an explicit level sets SCHED_FIFO at that level.)
        Err(_) => 0,
    };

    if prio == 0 {
        info!("v_gpu: real time scheduling disabled by CROSVM_GPU_RT_PRIO");
        return;
    }

    // RLIMIT_RTPRIO is per-process and only consulted for callers without CAP_SYS_NICE; raising it
    // is what lets an unprivileged crosvm reach `prio` at all. A failure here is not itself fatal,
    // so keep going and let sched_setscheduler render the verdict.
    if let Err(e) = set_rt_prio_limit(u64::from(prio)) {
        warn!("v_gpu: failed to raise RLIMIT_RTPRIO to {}: {}", prio, e);
    }

    match set_rt_fifo(i32::from(prio)) {
        Ok(()) => info!("v_gpu: running at SCHED_FIFO {}", prio),
        Err(e) => warn!(
            "v_gpu: failed to set SCHED_FIFO {} (staying on CFS): {}",
            prio, e
        ),
    }
}

/// DroidVM default host3d VRAM budget (MiB) when neither `--gpu vram-mb=`
/// nor `DROIDVM_VRAM_MB` is specified.
const DEFAULT_VRAM_MB: u64 = 2048;

impl Gpu {
    pub fn reserve_boot_framebuffer_bar_tail(&mut self, region_size: usize) {
        self.boot_framebuffer_offset = self.pci_bar_size.checked_next_power_of_two()
            .and_then(|bar_size| super::gpu_boot_framebuffer_offset(bar_size, region_size as u64));
    }

    pub fn set_boot_framebuffer(
        &mut self,
        memory: GuestMemory,
        address: GuestAddress,
        width: u32,
        height: u32,
        stride: u32,
        region_size: usize,
    ) -> anyhow::Result<()> {
        let length = (stride as usize).checked_mul(height as usize)
            .filter(|&length| length != 0 && length <= region_size)
            .context("invalid GPU boot framebuffer size")?;
        anyhow::ensure!(width != 0 && width.checked_mul(4).is_some_and(|bytes| bytes <= stride),
            "invalid GPU boot framebuffer stride");
        self.boot_framebuffer = Some(BootFramebuffer {
            memory, address, width, height, stride,
            pixels: vec![0; length],
            last_present: None,
        });
        Ok(())
    }

    /// Resolve the host3d VRAM budget advertised to the guest KMD (MiB).
    /// Precedence: explicit `--gpu vram-mb=` > `DROIDVM_VRAM_MB` env var > `DEFAULT_VRAM_MB`.
    pub fn resolved_vram_mb(vram_mb: Option<u64>) -> u64 {
        if let Some(mb) = vram_mb {
            return mb;
        }
        std::env::var("DROIDVM_VRAM_MB")
            .ok()
            .and_then(|v| v.trim().parse::<u64>().ok())
            .filter(|&mb| mb >= 256)
            .unwrap_or(DEFAULT_VRAM_MB)
    }

    /// Describe a fixed DRM arena shared at boot. The caller obtains the range
    /// from the VM layout, never from a blob response or a guest address.
    pub fn set_boot_drm_pool(&mut self, base: u64, size: u64) -> anyhow::Result<()> {
        self.boot_drm_pool = Some(boot_pool::descriptor(base, size)
            .ok_or_else(|| anyhow!("invalid boot DRM pool range"))?);
        Ok(())
    }

    pub fn new(
        exit_evt_wrtube: SendTube,
        gpu_control_tube: Tube,
        resource_bridges: Vec<Tube>,
        display_backends: Vec<DisplayBackend>,
        gpu_parameters: &GpuParameters,
        rutabaga_server_descriptor: Option<SafeDescriptor>,
        event_devices: Vec<EventDevice>,
        base_features: u64,
        channels: &BTreeMap<String, PathBuf>,
        #[cfg(windows)] wndproc_thread: WindowProcedureThread,
        #[cfg(any(target_os = "android", target_os = "linux"))] gpu_cgroup_path: Option<&PathBuf>,
    ) -> Gpu {
        let mut display_params = gpu_parameters.display_params.clone();
        // Zero configured displays is a real configuration, not an oversight: the picture comes
        // from somewhere else (crosvm's simplefb bridge) and this device is here to render. Keep
        // a nominal size for the internal bookkeeping below, but report no scanouts to the guest
        // (`num_scanouts` in build_config) so it never picks this device to display on.
        let num_scanouts = if display_params.is_empty() {
            0
        } else {
            // Report the displays that actually exist. Announcing the 16-scanout
            // maximum makes the WDDM guest build 16x16 = 256 possible paths, and
            // Windows 11's display settings page fails to enumerate them (every
            // control comes up blank).
            core::cmp::min(display_params.len(), VIRTIO_GPU_MAX_SCANOUTS) as u32
        };
        info!(
            "virtio-gpu: reporting {} scanout(s) for {} display param(s)",
            num_scanouts,
            display_params.len()
        );
        if display_params.is_empty() {
            display_params.push(Default::default());
        }
        let (display_width, display_height) = display_params[0].get_virtual_display_size();

        let mut rutabaga_channels: Vec<RutabagaChannel> = Vec::new();
        for (channel_name, path) in channels {
            match &channel_name[..] {
                "" => rutabaga_channels.push(RutabagaChannel {
                    base_channel: path.clone(),
                    channel_type: RUTABAGA_CHANNEL_TYPE_WAYLAND,
                }),
                "mojo" => rutabaga_channels.push(RutabagaChannel {
                    base_channel: path.clone(),
                    channel_type: RUTABAGA_CHANNEL_TYPE_CAMERA,
                }),
                _ => error!("unknown rutabaga channel"),
            }
        }

        let rutabaga_channels_opt = Some(rutabaga_channels);
        let component = match gpu_parameters.mode {
            GpuMode::Mode2D => RutabagaComponentType::Rutabaga2D,
            #[cfg(feature = "virgl_renderer")]
            GpuMode::ModeVirglRenderer => RutabagaComponentType::VirglRenderer,
            #[cfg(feature = "gfxstream")]
            GpuMode::ModeGfxstream => RutabagaComponentType::Gfxstream,
        };

        // Only allow virglrenderer to fork its own render server when explicitly requested.
        // Caller can enforce its own restrictions (e.g. not allowed when sandboxed) and set the
        // allow flag appropriately.
        let use_render_server = rutabaga_server_descriptor.is_some()
            || gpu_parameters.allow_implicit_render_server_exec;

        let rutabaga_wsi = match gpu_parameters.wsi {
            Some(GpuWsi::Vulkan) => RutabagaWsi::VulkanSwapchain,
            _ => RutabagaWsi::Surfaceless,
        };

        let rutabaga_builder = RutabagaBuilder::new(component, gpu_parameters.capset_mask)
            .set_display_width(display_width)
            .set_display_height(display_height)
            .set_rutabaga_channels(rutabaga_channels_opt)
            .set_use_egl(gpu_parameters.renderer_use_egl)
            .set_use_gles(gpu_parameters.renderer_use_gles)
            .set_use_glx(gpu_parameters.renderer_use_glx)
            .set_use_surfaceless(gpu_parameters.renderer_use_surfaceless)
            .set_use_vulkan(gpu_parameters.use_vulkan.unwrap_or_default())
            .set_wsi(rutabaga_wsi)
            .set_use_external_blob(gpu_parameters.external_blob)
            .set_use_system_blob(gpu_parameters.system_blob)
            .set_use_render_server(use_render_server)
            .set_renderer_features(gpu_parameters.renderer_features.clone());

        #[cfg(windows)]
        let (gpu_display_wait_descriptor_ctrl_wr, gpu_display_wait_descriptor_ctrl_rd) =
            Tube::directional_pair().expect("failed to create wait descriptor control pair.");

        let mapper: Arc<Mutex<Option<Box<dyn SharedMemoryMapper>>>> = Arc::new(Mutex::new(None));
        Gpu {
            boot_drm_pool: None,
            vram_budget: boot_pool::vram_descriptor(
                Gpu::resolved_vram_mb(gpu_parameters.vram_mb) << 20,
            ),
            exit_evt_wrtube,
            gpu_control_tube: Some(gpu_control_tube),
            mapper,
            resource_bridges: Some(ResourceBridges::new(resource_bridges)),
            event_devices: Some(event_devices),
            worker_request_sender: None,
            worker_response_receiver: None,
            worker_suspend_evt: None,
            worker_state: WorkerState::Inactive,
            worker_thread: None,
            display_backends,
            display_params,
            num_scanouts,
            display_event: Arc::new(AtomicBool::new(false)),
            rutabaga_builder,
            pci_address: gpu_parameters.pci_address,
            pci_bar_size: gpu_parameters.pci_bar_size,
            external_blob: gpu_parameters.external_blob,
            fixed_blob_mapping: gpu_parameters.fixed_blob_mapping,
            rutabaga_component: component,
            #[cfg(windows)]
            wndproc_thread: Some(wndproc_thread),
            base_features,
            udmabuf: gpu_parameters.udmabuf,
            rutabaga_server_descriptor,
            #[cfg(windows)]
            gpu_display_wait_descriptor_ctrl_wr,
            #[cfg(windows)]
            gpu_display_wait_descriptor_ctrl_rd: Some(gpu_display_wait_descriptor_ctrl_rd),
            capset_mask: gpu_parameters.capset_mask,
            acked_features: 0,
            #[cfg(any(target_os = "android", target_os = "linux"))]
            gpu_cgroup_path: gpu_cgroup_path.cloned(),
            snapshot_scratch_directory: gpu_parameters.snapshot_scratch_path.clone(),
            dmabuf_import_capped: false,
            display_taps: Vec::new(),
            boot_framebuffer: None,
            boot_framebuffer_offset: None,
        }
    }

    /// Binds further sinks to this device's screen beside the one `display_backends` opens: the
    /// presenter paces the guest, these are fed the same frames and never hold it back.
    ///
    /// Must be called before the device is activated, which is when the displays are opened.
    pub fn set_display_taps(&mut self, taps: Vec<DisplayTapBackend>) {
        self.display_taps = taps;
    }

    /// Caps this device's screen to the CPU transport, for a binding configured
    /// `transport-cap=cpu`.
    ///
    /// Must be called before the device is activated, which is when the display is opened and the
    /// cap applied; there is no way to change it afterwards, deliberately (see
    /// `GpuDisplay::cap_transport_to_cpu`). Ceilings only remove options from a negotiation whose
    /// floor is a CPU copy, so this cannot fail and there is nothing to report.
    pub fn cap_transport_to_cpu(&mut self) {
        self.dmabuf_import_capped = true;
    }

    /// Initializes the internal device state so that it can begin processing virtqueues.
    ///
    /// Only used by vhost-user GPU.
    pub fn initialize_frontend(
        &mut self,
        fence_state: Arc<Mutex<FenceState>>,
        fence_handler: RutabagaFenceHandler,
        mapper: Arc<Mutex<Option<Box<dyn SharedMemoryMapper>>>>,
    ) -> Option<Frontend> {
        let rutabaga_server_descriptor = self.rutabaga_server_descriptor.as_ref().map(|d| {
            to_rutabaga_descriptor(d.try_clone().expect("failed to clone server descriptor"))
        });
        let rutabaga = self
            .rutabaga_builder
            .clone()
            .build(fence_handler, rutabaga_server_descriptor)
            .map_err(|e| error!("failed to build rutabaga {}", e))
            .ok()?;

        let mut virtio_gpu = build(
            &self.display_backends,
            &self.display_taps,
            self.display_params.clone(),
            self.display_event.clone(),
            rutabaga,
            mapper,
            self.external_blob,
            self.fixed_blob_mapping,
            #[cfg(windows)]
            &mut self.wndproc_thread,
            self.udmabuf,
            #[cfg(windows)]
            self.gpu_display_wait_descriptor_ctrl_wr
                .try_clone()
                .expect("failed to clone wait context control channel"),
            self.snapshot_scratch_directory.clone(),
            self.dmabuf_import_capped,
        )?;

        for event_device in self.event_devices.take().expect("missing event_devices") {
            virtio_gpu
                .import_event_device(event_device)
                // We lost the `EventDevice`, so fail hard.
                .expect("failed to import event device");
        }

        Some(Frontend::new(virtio_gpu, fence_state))
    }

    // This is not invoked when running with vhost-user GPU.
    fn start_worker_thread(&mut self) {
        let suspend_evt = Event::new().unwrap();
        let suspend_evt_copy = suspend_evt
            .try_clone()
            .context("error cloning suspend event")
            .unwrap();

        let exit_evt_wrtube = self
            .exit_evt_wrtube
            .try_clone()
            .context("error cloning exit tube")
            .unwrap();

        let gpu_control_tube = self
            .gpu_control_tube
            .take()
            .context("gpu_control_tube is none")
            .unwrap();

        let resource_bridges = self
            .resource_bridges
            .take()
            .context("resource_bridges is none")
            .unwrap();

        let display_backends = self.display_backends.clone();
        let display_taps = self.display_taps.clone();
        let display_params = self.display_params.clone();
        let display_event = self.display_event.clone();
        let event_devices = self.event_devices.take().expect("missing event_devices");
        let external_blob = self.external_blob;
        let fixed_blob_mapping = self.fixed_blob_mapping;
        let udmabuf = self.udmabuf;
        let snapshot_scratch_directory = self.snapshot_scratch_directory.clone();
        let dmabuf_import_capped = self.dmabuf_import_capped;
        let boot_framebuffer = self.boot_framebuffer.take();

        #[cfg(windows)]
        let mut wndproc_thread = self.wndproc_thread.take();

        #[cfg(windows)]
        let gpu_display_wait_descriptor_ctrl_wr = self
            .gpu_display_wait_descriptor_ctrl_wr
            .try_clone()
            .expect("failed to clone wait context ctrl channel");

        #[cfg(windows)]
        let gpu_display_wait_descriptor_ctrl_rd = self
            .gpu_display_wait_descriptor_ctrl_rd
            .take()
            .expect("failed to take gpu_display_wait_descriptor_ctrl_rd");

        #[cfg(any(target_os = "android", target_os = "linux"))]
        let gpu_cgroup_path = self.gpu_cgroup_path.clone();

        let mapper = Arc::clone(&self.mapper);

        let rutabaga_builder = self.rutabaga_builder.clone();
        let rutabaga_server_descriptor = self.rutabaga_server_descriptor.as_ref().map(|d| {
            to_rutabaga_descriptor(d.try_clone().expect("failed to clone server descriptor"))
        });

        let (init_finished_tx, init_finished_rx) = mpsc::channel();

        let (worker_request_sender, worker_request_receiver) = mpsc::channel();
        let (worker_response_sender, worker_response_receiver) = mpsc::channel();

        let worker_thread = WorkerThread::start("v_gpu", move |kill_evt| {
            #[cfg(any(target_os = "android", target_os = "linux"))]
            if let Some(cgroup_path) = gpu_cgroup_path {
                move_task_to_cgroup(cgroup_path, base::gettid())
                    .expect("Failed to move v_gpu into requested cgroup");
            }

            let mut worker = Worker::new(
                rutabaga_builder,
                rutabaga_server_descriptor,
                display_backends,
                display_taps,
                display_params,
                display_event,
                mapper,
                event_devices,
                external_blob,
                fixed_blob_mapping,
                udmabuf,
                worker_request_receiver,
                worker_response_sender,
                exit_evt_wrtube,
                gpu_control_tube,
                resource_bridges,
                suspend_evt_copy,
                kill_evt,
                #[cfg(windows)]
                wndproc_thread,
                #[cfg(windows)]
                gpu_display_wait_descriptor_ctrl_rd,
                #[cfg(windows)]
                gpu_display_wait_descriptor_ctrl_wr,
                snapshot_scratch_directory,
                dmabuf_import_capped,
                boot_framebuffer,
            )
            .expect("Failed to create virtio gpu worker thread");

            // Tell the parent thread that the init phase is complete.
            let _ = init_finished_tx.send(());

            // Promote to SCHED_FIFO only now that init is done. Renderer and display setup spawn
            // helper threads (notably the LibVNCServer event loop, which does full-framebuffer
            // encode) and those inherit the caller's policy -- they must not become RT. Threads
            // created later by the worker itself, i.e. the per-context KGSL fence sync threads, do
            // inherit it, which is what we want: they are the ones the guest is blocked on.
            #[cfg(any(target_os = "android", target_os = "linux"))]
            set_gpu_worker_rt_prio();

            worker.run()
        });

        self.worker_request_sender = Some(worker_request_sender);
        self.worker_response_receiver = Some(worker_response_receiver);
        self.worker_suspend_evt = Some(suspend_evt);
        self.worker_state = WorkerState::Inactive;
        self.worker_thread = Some(worker_thread);

        match init_finished_rx.recv() {
            Ok(()) => {}
            Err(mpsc::RecvError) => panic!("virtio-gpu worker thread init failed"),
        }
    }

    fn stop_worker_thread(&mut self) {
        self.worker_request_sender.take();
        self.worker_response_receiver.take();
        self.worker_suspend_evt.take();
        if let Some(worker_thread) = self.worker_thread.take() {
            worker_thread.stop();
        }
    }

    fn get_config(&self) -> virtio_gpu_config {
        let mut events_read = 0;

        if self.display_event.load(Ordering::Relaxed) {
            events_read |= VIRTIO_GPU_EVENT_DISPLAY;
        }

        let num_capsets = match self.capset_mask {
            0 => {
                match self.rutabaga_component {
                    RutabagaComponentType::Rutabaga2D => 0,
                    _ => {
                        #[allow(unused_mut)]
                        let mut num_capsets = 0;

                        // Three capsets for virgl_renderer
                        #[cfg(feature = "virgl_renderer")]
                        {
                            num_capsets += 3;
                        }

                        // One capset for gfxstream
                        #[cfg(feature = "gfxstream")]
                        {
                            num_capsets += 1;
                        }

                        num_capsets
                    }
                }
            }
            // Venus is the last of those it can be combined with, so the others keep their index.
            _ if self.hides_venus() && self.capset_mask >> (RUTABAGA_CAPSET_VENUS + 1) == 0 => {
                (self.capset_mask & !(1 << RUTABAGA_CAPSET_VENUS)).count_ones()
            }
            _ => self.capset_mask.count_ones(),
        };

        virtio_gpu_config {
            events_read: Le32::from(events_read),
            events_clear: Le32::from(0),
            num_scanouts: Le32::from(self.num_scanouts),
            num_capsets: Le32::from(num_capsets),
        }
    }

    /// Whether venus is kept from the guest because its driver would crash the programs that use it.
    fn hides_venus(&self) -> bool {
        // Set by the memory layout when it makes a pool for venus.
        std::env::var_os("VENUS_POOL_GPA").is_some()
            && driver_misses_pools(self.features(), self.acked_features)
    }

    /// Send a request to exit the process to VMM.
    pub fn send_exit_evt(&self) -> anyhow::Result<()> {
        self.exit_evt_wrtube
            .send::<VmEventType>(&VmEventType::Exit)
            .context("failed to send exit event")
    }
}

impl VirtioDevice for Gpu {
    fn keep_rds(&self) -> Vec<RawDescriptor> {
        let mut keep_rds = Vec::new();

        // To find the RawDescriptor associated with stdout and stderr on Windows is difficult.
        // Resource bridges are used only for Wayland displays. There is also no meaningful way
        // casting the underlying DMA buffer wrapped in File to a copyable RawDescriptor.
        // TODO(davidriley): Remove once virgl has another path to include
        // debugging logs.
        #[cfg(any(target_os = "android", target_os = "linux"))]
        if cfg!(debug_assertions) {
            keep_rds.push(libc::STDOUT_FILENO);
            keep_rds.push(libc::STDERR_FILENO);
        }

        if let Some(ref mapper) = *self.mapper.lock() {
            if let Some(descriptor) = mapper.as_raw_descriptor() {
                keep_rds.push(descriptor);
            }
        }

        if let Some(ref rutabaga_server_descriptor) = self.rutabaga_server_descriptor {
            keep_rds.push(rutabaga_server_descriptor.as_raw_descriptor());
        }

        keep_rds.push(self.exit_evt_wrtube.as_raw_descriptor());

        if let Some(gpu_control_tube) = &self.gpu_control_tube {
            keep_rds.push(gpu_control_tube.as_raw_descriptor());
        }

        if let Some(resource_bridges) = &self.resource_bridges {
            resource_bridges.append_raw_descriptors(&mut keep_rds);
        }

        for event_device in self.event_devices.iter().flatten() {
            keep_rds.push(event_device.as_raw_descriptor());
        }

        keep_rds
    }

    fn device_type(&self) -> DeviceType {
        DeviceType::Gpu
    }

    fn queue_max_sizes(&self) -> &[u16] {
        QUEUE_SIZES
    }

    fn features(&self) -> u64 {
        let mut virtio_gpu_features = 1 << VIRTIO_GPU_F_EDID;
        if self.boot_drm_pool.is_some() {
            virtio_gpu_features |= 1 << boot_pool::FEATURE;
        }
        if self.vram_budget.is_some() {
            virtio_gpu_features |= 1 << boot_pool::VRAM_FEATURE;
        }

        // If a non-2D component is specified, enable 3D features.  It is possible to run display
        // contexts without 3D backend (i.e, gfxstream / virglrender), so check for that too.
        if self.rutabaga_component != RutabagaComponentType::Rutabaga2D || self.capset_mask != 0 {
            virtio_gpu_features |= 1 << VIRTIO_GPU_F_VIRGL
                | 1 << VIRTIO_GPU_F_RESOURCE_UUID
                | 1 << VIRTIO_GPU_F_RESOURCE_BLOB
                | 1 << VIRTIO_GPU_F_CONTEXT_INIT
                | 1 << VIRTIO_GPU_F_EDID;

            if self.udmabuf {
                virtio_gpu_features |= 1 << VIRTIO_GPU_F_CREATE_GUEST_HANDLE;
            }
        }

        self.base_features | virtio_gpu_features
    }

    fn ack_features(&mut self, value: u64) {
        self.acked_features |= value;
    }

    fn read_config(&self, offset: u64, data: &mut [u8]) {
        let mut config = [0u8; boot_pool::VRAM_CONFIG_OFFSET + boot_pool::VRAM_CONFIG_SIZE];
        config[..16].copy_from_slice(self.get_config().as_bytes());
        if let Some(pool) = self.boot_drm_pool {
            config[16..boot_pool::VRAM_CONFIG_OFFSET].copy_from_slice(&pool);
        }
        if let Some(vram) = self.vram_budget {
            config[boot_pool::VRAM_CONFIG_OFFSET..].copy_from_slice(&vram);
        }
        copy_config(data, 0, &config, offset);
    }

    fn write_config(&mut self, offset: u64, data: &[u8]) {
        let mut cfg = self.get_config();
        copy_config(cfg.as_mut_bytes(), offset, data, 0);
        if (cfg.events_clear.to_native() & VIRTIO_GPU_EVENT_DISPLAY) != 0 {
            self.display_event.store(false, Ordering::Relaxed);
        }
    }

    fn on_device_sandboxed(&mut self) {
        // Unlike most Virtio devices which start their worker thread in activate(),
        // the Gpu's worker thread is started earlier here so that rutabaga and the
        // underlying render server have a chance to initialize before the guest OS
        // starts. This is needed because the Virtio GPU kernel module has a timeout
        // for some calls during initialization and some host GPU drivers have been
        // observed to be extremely slow to initialize on fresh GCE instances. The
        // entire worker thread is started here (as opposed to just initializing
        // rutabaga and the underlying render server) as OpenGL based renderers may
        // expect to be initialized on the same thread that later processes commands.
        self.start_worker_thread();
    }

    fn activate(
        &mut self,
        mem: GuestMemory,
        interrupt: Interrupt,
        mut queues: BTreeMap<usize, Queue>,
    ) -> anyhow::Result<()> {
        if queues.len() != QUEUE_SIZES.len() {
            return Err(anyhow!(
                "expected {} queues, got {}",
                QUEUE_SIZES.len(),
                queues.len()
            ));
        }

        let ctrl_queue = SharedQueueReader::new(queues.remove(&0).unwrap());
        let cursor_queue = LocalQueueReader::new(queues.remove(&1).unwrap());

        let hide_venus = self.hides_venus();
        info!(
            "gpu: activated with the features {:#x} of {:#x}{}",
            self.acked_features,
            self.features(),
            if hide_venus {
                "; the driver does not know venus' memory pool, so venus stays hidden (install \
                 the DroidVM guest additions for 3D)"
            } else {
                ""
            }
        );

        self.worker_request_sender
            .as_ref()
            .context("worker thread missing on activate?")?
            .send(WorkerRequest::Activate(WorkerActivateRequest {
                hide_venus,
                resources: GpuActivationResources {
                    mem,
                    interrupt,
                    ctrl_queue,
                    cursor_queue,
                },
            }))
            .map_err(|e| anyhow!("failed to send virtio gpu worker activate request: {:?}", e))?;

        self.worker_response_receiver
            .as_ref()
            .context("worker thread missing on activate?")?
            .recv()
            .inspect(|_| self.worker_state = WorkerState::Active)
            .inspect_err(|_| self.worker_state = WorkerState::Error)
            .context("failed to receive response for virtio gpu worker resume request")??;

        Ok(())
    }

    fn pci_address(&self) -> Option<PciAddress> {
        self.pci_address
    }

    fn get_shared_memory_region(&self) -> Option<SharedMemoryRegion> {
        Some(SharedMemoryRegion {
            id: VIRTIO_GPU_SHM_ID_HOST_VISIBLE,
            length: self.boot_framebuffer_offset.map_or(self.pci_bar_size, |offset| offset.min(self.pci_bar_size)),
        })
    }

    fn set_shared_memory_mapper(&mut self, mapper: Box<dyn SharedMemoryMapper>) {
        self.mapper.lock().replace(mapper);
    }

    fn expose_shmem_descriptors_with_viommu(&self) -> bool {
        // TODO(b/323368701): integrate with fixed_blob_mapping so this can always return true.
        !self.fixed_blob_mapping
    }

    fn get_shared_memory_prepare_type(&mut self) -> SharedMemoryPrepareType {
        if self.fixed_blob_mapping {
            let cache_type = if cfg!(feature = "noncoherent-dma") {
                MemCacheType::CacheNonCoherent
            } else {
                MemCacheType::CacheCoherent
            };
            SharedMemoryPrepareType::SingleMappingOnFirst(cache_type)
        } else {
            SharedMemoryPrepareType::DynamicPerMapping
        }
    }

    // Notes on sleep/wake/snapshot/restore functionality.
    //
    //   * Only 2d mode is supported so far.
    //   * We only snapshot the state relevant to the virtio-gpu 2d mode protocol (i.e. scanouts,
    //     resources, fences).
    //   * The GpuDisplay is recreated from scratch, we don't want to snapshot the state of a
    //     Wayland socket (for example).
    //   * No state about pending virtio requests needs to be snapshotted because the 2d backend
    //     completes them synchronously.
    fn virtio_sleep(&mut self) -> anyhow::Result<Option<BTreeMap<usize, Queue>>> {
        match self.worker_state {
            WorkerState::Error => {
                return Err(anyhow!(
                    "failed to sleep virtio gpu worker which is in error state"
                ));
            }
            WorkerState::Inactive => {
                return Ok(None);
            }
            _ => (),
        };

        if let (
            Some(worker_request_sender),
            Some(worker_response_receiver),
            Some(worker_suspend_evt),
        ) = (
            &self.worker_request_sender,
            &self.worker_response_receiver,
            &self.worker_suspend_evt,
        ) {
            worker_request_sender
                .send(WorkerRequest::Suspend)
                .map_err(|e| {
                    anyhow!(
                        "failed to send suspend request to virtio gpu worker: {:?}",
                        e
                    )
                })?;

            worker_suspend_evt
                .signal()
                .context("failed to signal virtio gpu worker suspend event")?;

            let response = worker_response_receiver
                .recv()
                .inspect(|_| self.worker_state = WorkerState::Inactive)
                .inspect_err(|_| self.worker_state = WorkerState::Error)
                .context("failed to receive response for virtio gpu worker suspend request")??;

            worker_suspend_evt
                .reset()
                .context("failed to reset virtio gpu worker suspend event")?;

            match response {
                WorkerResponse::Suspend(deactivation_resources) => Ok(deactivation_resources
                    .queues
                    .map(|q| q.into_iter().enumerate().collect())),
                _ => {
                    panic!("unexpected response from virtio gpu worker sleep request");
                }
            }
        } else {
            Err(anyhow!("virtio gpu worker not available for sleep"))
        }
    }

    fn virtio_wake(
        &mut self,
        queues_state: Option<(GuestMemory, Interrupt, BTreeMap<usize, Queue>)>,
    ) -> anyhow::Result<()> {
        match self.worker_state {
            WorkerState::Error => {
                return Err(anyhow!(
                    "failed to wake virtio gpu worker which is in error state"
                ));
            }
            WorkerState::Active => {
                return Ok(());
            }
            _ => (),
        };

        match queues_state {
            None => Ok(()),
            Some((mem, interrupt, queues)) => {
                // TODO(khei): activate is just what we want at the moment, but we should probably
                // move it into a "start workers" function to make it obvious that it isn't
                // strictly used for activate events.
                self.activate(mem, interrupt, queues)?;
                Ok(())
            }
        }
    }

    fn virtio_snapshot(&mut self) -> anyhow::Result<AnySnapshot> {
        match self.worker_state {
            WorkerState::Error => {
                return Err(anyhow!(
                    "failed to snapshot virtio gpu worker which is in error state"
                ));
            }
            WorkerState::Active => {
                return Err(anyhow!(
                    "failed to snapshot virtio gpu worker which is in active state"
                ));
            }
            _ => (),
        };

        if let (Some(worker_request_sender), Some(worker_response_receiver)) =
            (&self.worker_request_sender, &self.worker_response_receiver)
        {
            worker_request_sender
                .send(WorkerRequest::Snapshot)
                .map_err(|e| {
                    anyhow!(
                        "failed to send snapshot request to virtio gpu worker: {:?}",
                        e
                    )
                })?;

            match worker_response_receiver
                .recv()
                .inspect_err(|_| self.worker_state = WorkerState::Error)
                .context("failed to receive response for virtio gpu worker suspend request")??
            {
                WorkerResponse::Snapshot(snapshot) => Ok(AnySnapshot::to_any(snapshot)?),
                _ => {
                    panic!("unexpected response from virtio gpu worker sleep request");
                }
            }
        } else {
            Err(anyhow!("virtio gpu worker not available for snapshot"))
        }
    }

    fn virtio_restore(&mut self, data: AnySnapshot) -> anyhow::Result<()> {
        match self.worker_state {
            WorkerState::Error => {
                return Err(anyhow!(
                    "failed to restore virtio gpu worker which is in error state"
                ));
            }
            WorkerState::Active => {
                return Err(anyhow!(
                    "failed to restore virtio gpu worker which is in active state"
                ));
            }
            _ => (),
        };

        let snapshot: WorkerSnapshot = AnySnapshot::from_any(data)?;

        if let (Some(worker_request_sender), Some(worker_response_receiver)) =
            (&self.worker_request_sender, &self.worker_response_receiver)
        {
            worker_request_sender
                .send(WorkerRequest::Restore(snapshot))
                .map_err(|e| {
                    anyhow!(
                        "failed to send suspend request to virtio gpu worker: {:?}",
                        e
                    )
                })?;

            let response = worker_response_receiver
                .recv()
                .inspect_err(|_| self.worker_state = WorkerState::Error)
                .context("failed to receive response for virtio gpu worker suspend request")??;

            match response {
                WorkerResponse::Ok => Ok(()),
                _ => {
                    panic!("unexpected response from virtio gpu worker sleep request");
                }
            }
        } else {
            Err(anyhow!("virtio gpu worker not available for restore"))
        }
    }

    fn reset(&mut self) -> anyhow::Result<()> {
        // Do NOT tear the worker down here. on_device_sandboxed() starts it exactly once, so a
        // stopped worker is never restarted (start_worker_thread() consumes one-shot inputs it
        // can't reacquire), and the next activate() then fails with "worker thread missing on
        // activate?". That fires on every UEFI boot: the EDK2 virtio-gpu driver activates the
        // device for its boot display, then resets it on ExitBootServices, and the guest OS
        // re-activates it. Instead, deactivate the worker and drop the guest's resources while
        // keeping the thread + render server alive, so the OS's activate() succeeds and it starts
        // from a clean resource-id space. (Full teardown happens in Drop instead.)
        self.acked_features = 0;
        if self.worker_thread.is_none() {
            return Ok(());
        }
        let was_active = matches!(self.worker_state, WorkerState::Active);
        // If the worker is mid-processing, break it out of run_until_sleep_or_exit() without
        // killing it (the same signal virtio_sleep() uses to park it).
        if was_active {
            if let Some(suspend_evt) = &self.worker_suspend_evt {
                suspend_evt
                    .signal()
                    .context("failed to signal gpu worker suspend event for reset")?;
            }
        }
        if let (Some(sender), Some(receiver)) =
            (&self.worker_request_sender, &self.worker_response_receiver)
        {
            sender
                .send(WorkerRequest::Reset)
                .map_err(|e| anyhow!("failed to send gpu worker reset request: {:?}", e))?;
            receiver
                .recv()
                .context("failed to receive gpu worker reset response")??;
        }
        if was_active {
            if let Some(suspend_evt) = &self.worker_suspend_evt {
                suspend_evt
                    .reset()
                    .context("failed to reset gpu worker suspend event after reset")?;
            }
        }
        self.worker_state = WorkerState::Inactive;
        Ok(())
    }
}

impl Drop for Gpu {
    fn drop(&mut self) {
        self.stop_worker_thread();
    }
}

/// This struct takes the ownership of resource bridges and tracks which ones should be processed.
struct ResourceBridges {
    resource_bridges: Vec<Tube>,
    should_process: Vec<bool>,
}

impl ResourceBridges {
    pub fn new(resource_bridges: Vec<Tube>) -> Self {
        #[cfg(windows)]
        assert!(
            resource_bridges.is_empty(),
            "resource bridges are not supported on Windows"
        );

        let mut resource_bridges = Self {
            resource_bridges,
            should_process: Default::default(),
        };
        resource_bridges.reset_should_process();
        resource_bridges
    }

    // Appends raw descriptors of all resource bridges to the given vector.
    pub fn append_raw_descriptors(&self, rds: &mut Vec<RawDescriptor>) {
        for bridge in &self.resource_bridges {
            rds.push(bridge.as_raw_descriptor());
        }
    }

    /// Adds all resource bridges to WaitContext.
    pub fn add_to_wait_context(&self, wait_ctx: &mut WaitContext<WorkerToken>) {
        for (index, bridge) in self.resource_bridges.iter().enumerate() {
            if let Err(e) = wait_ctx.add(bridge, WorkerToken::ResourceBridge { index }) {
                error!("failed to add resource bridge to WaitContext: {}", e);
            }
        }
    }

    /// Marks that the resource bridge at the given index should be processed when
    /// `process_resource_bridges()` is called.
    pub fn set_should_process(&mut self, index: usize) {
        self.should_process[index] = true;
    }

    /// Processes all resource bridges that have been marked as should be processed.  The markings
    /// will be cleared before returning. Faulty resource bridges will be removed from WaitContext.
    pub fn process_resource_bridges(
        &mut self,
        state: &mut Frontend,
        wait_ctx: &mut WaitContext<WorkerToken>,
    ) {
        for (bridge, &should_process) in self.resource_bridges.iter().zip(&self.should_process) {
            if should_process {
                if let Err(e) = state.process_resource_bridge(bridge) {
                    error!("Failed to process resource bridge: {:#}", e);
                    error!("Removing that resource bridge from the wait context.");
                    wait_ctx.delete(bridge).unwrap_or_else(|e| {
                        error!("Failed to remove faulty resource bridge: {:#}", e)
                    });
                }
            }
        }
        self.reset_should_process();
    }

    fn reset_should_process(&mut self) {
        self.should_process.clear();
        self.should_process
            .resize(self.resource_bridges.len(), false);
    }
}
