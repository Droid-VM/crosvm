// Copyright 2017 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

use std::collections::BTreeMap;
use std::collections::BTreeSet;
use std::convert::TryFrom;
use std::fs;
use std::fs::File;
use std::fs::OpenOptions;
use std::io::ErrorKind;
#[cfg(feature = "media")]
use std::net::Shutdown;
use std::ops::RangeInclusive;
use std::os::unix::fs::FileTypeExt;
use std::os::unix::net::UnixStream;
#[cfg(feature = "media")]
use std::os::unix::process::ExitStatusExt;
use std::path::Path;
use std::path::PathBuf;
use std::str;
#[cfg(feature = "media")]
use std::sync::atomic::AtomicBool;
#[cfg(feature = "media")]
use std::sync::atomic::Ordering;
#[cfg(feature = "media")]
use std::sync::mpsc;
use std::sync::Arc;
#[cfg(feature = "media")]
use std::thread;
use std::time::Duration;
use std::time::Instant;

use anyhow::anyhow;
use anyhow::bail;
use anyhow::Context;
use anyhow::Result;
use arch::VirtioDeviceStub;
use base::linux::MemfdSeals;
use base::sys::SharedMemoryLinux;
use base::ReadNotifier;
use base::*;
use devices::serial_device::SerialParameters;
use devices::serial_device::SerialType;
use devices::vfio::VfioContainerManager;
use devices::virtio;
use devices::virtio::block::DiskOption;
#[cfg(any(feature = "video-decoder", feature = "video-encoder"))]
use devices::virtio::device_constants::video::VideoBackendType;
#[cfg(any(feature = "video-decoder", feature = "video-encoder"))]
use devices::virtio::device_constants::video::VideoDeviceType;
#[cfg(feature = "media")]
use devices::virtio::media::MediaDeviceSupport;
#[cfg(feature = "media")]
use devices::virtio::media::MediaPool;
use devices::virtio::ipc_memory_mapper::create_ipc_mapper;
use devices::virtio::ipc_memory_mapper::CreateIpcMapperRet;
use devices::virtio::memory_mapper::BasicMemoryMapper;
use devices::virtio::memory_mapper::MemoryMapperTrait;
#[cfg(feature = "pvclock")]
use devices::virtio::pvclock::PvClock;
use devices::virtio::scsi::ScsiOption;
#[cfg(feature = "audio")]
use devices::virtio::snd::parameters::Parameters as SndParameters;
use devices::virtio::vfio_wrapper::VfioWrapper;
#[cfg(feature = "net")]
use devices::virtio::vhost::user::NetBackend;
use devices::virtio::vhost::user::VhostUserDeviceBuilder;
use devices::virtio::vhost::user::VhostUserVsockDevice;
use devices::virtio::vsock::VsockConfig;
use devices::virtio::Console;
use devices::virtio::MemSlotConfig;
#[cfg(feature = "net")]
use devices::virtio::NetError;
#[cfg(feature = "net")]
use devices::virtio::NetParameters;
#[cfg(feature = "net")]
use devices::virtio::NetParametersMode;
use devices::virtio::PmemConfig;
use devices::virtio::VhostUserFrontend;
use devices::virtio::VirtioDevice;
use devices::virtio::VirtioDeviceType;
use devices::BusDeviceObj;
use devices::IommuDevType;
use devices::PciAddress;
use devices::PciDevice;
use devices::VfioDevice;
use devices::VfioDeviceType;
use devices::VfioPciDevice;
use devices::VfioPlatformDevice;
#[cfg(feature = "vtpm")]
use devices::VtpmProxy;
use hypervisor::MemCacheType;
use hypervisor::ProtectionType;
use hypervisor::Vm;
use jail::*;
use minijail::Minijail;
#[cfg(feature = "net")]
use net_util::sys::linux::Tap;
#[cfg(feature = "net")]
use net_util::MacAddress;
#[cfg(feature = "net")]
use net_util::TapTCommon;
use resources::Alloc;
use resources::AllocOptions;
use resources::SystemAllocator;
use sync::Mutex;
use vm_control::api::VmMemoryClient;
use vm_memory::GuestAddress;
#[cfg(feature = "media")]
use vm_memory::GuestMemory;
#[cfg(feature = "media")]

#[cfg(feature = "media")]
use crate::crosvm::config::MediaDeviceConfig;
#[cfg(feature = "media")]
use crate::crosvm::config::MediaDeviceKind;
use crate::crosvm::config::PmemOption;
use crate::crosvm::config::VhostUserFrontendOption;
use crate::crosvm::config::VhostUserFsOption;
use crate::crosvm::sys::config::PmemExt2Option;

/// All the tube types collected and passed to `run_control`.
///
/// This mainly exists to simplify the device setup plumbing. We collect the tubes of all the
/// devices into one list using this enum and then separate them out in `run_control` to be handled
/// individually.
#[remain::sorted]
pub enum AnyControlTube {
    DeviceControlTube(DeviceControlTube),
    /// Receives `IrqHandlerRequest`.
    IrqTube(Tube),
    TaggedControlTube(TaggedControlTube),
    VmMemoryTube(VmMemoryTube),
}

impl From<DeviceControlTube> for AnyControlTube {
    fn from(value: DeviceControlTube) -> Self {
        AnyControlTube::DeviceControlTube(value)
    }
}

impl From<TaggedControlTube> for AnyControlTube {
    fn from(value: TaggedControlTube) -> Self {
        AnyControlTube::TaggedControlTube(value)
    }
}

impl From<VmMemoryTube> for AnyControlTube {
    fn from(value: VmMemoryTube) -> Self {
        AnyControlTube::VmMemoryTube(value)
    }
}

/// Tubes that initiate requests to devices.
#[remain::sorted]
pub enum DeviceControlTube {
    // See `BalloonTube`.
    #[cfg(feature = "balloon")]
    Balloon(Tube),
    // Sends `DiskControlCommand`.
    Disk(Tube),
    // Sends `GpuControlCommand`.
    #[cfg(feature = "gpu")]
    Gpu(Tube),
    // Sends `GunyahAcceptRequest` (VmAccept::Sync transport); held by the vm_memory handler.
    GunyahAccept(Tube),
    // Sends `PvClockCommand`.
    #[cfg(feature = "pvclock")]
    PvClock(Tube),
    #[cfg(feature = "audio")]
    Snd(Tube),
}

/// Tubes that service requests from devices.
///
/// Only includes those that happen to be handled together in the main `WaitContext` loop.
pub enum TaggedControlTube {
    /// Receives `FsMappingRequest`.
    Fs(Tube),
    /// Receives `VmRequest`.
    Vm(Tube),
    /// Receives `VmMemoryMappingRequest`.
    VmMsync(Tube),
}

impl AsRef<Tube> for TaggedControlTube {
    fn as_ref(&self) -> &Tube {
        use self::TaggedControlTube::*;
        match &self {
            Fs(tube) | Vm(tube) | VmMsync(tube) => tube,
        }
    }
}

impl AsRawDescriptor for TaggedControlTube {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        self.as_ref().as_raw_descriptor()
    }
}

impl ReadNotifier for TaggedControlTube {
    fn get_read_notifier(&self) -> &dyn AsRawDescriptor {
        self.as_ref().get_read_notifier()
    }
}

/// Tubes that service `VmMemoryRequest` requests from devices.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct VmMemoryTube {
    pub tube: Tube,
    /// See devices::virtio::VirtioDevice.expose_shared_memory_region_with_viommu
    pub expose_with_viommu: bool,
}

impl AsRef<Tube> for VmMemoryTube {
    fn as_ref(&self) -> &Tube {
        &self.tube
    }
}

impl AsRawDescriptor for VmMemoryTube {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        self.as_ref().as_raw_descriptor()
    }
}

impl ReadNotifier for VmMemoryTube {
    fn get_read_notifier(&self) -> &dyn AsRawDescriptor {
        self.as_ref().get_read_notifier()
    }
}

pub trait IntoUnixStream {
    fn into_unix_stream(self) -> Result<UnixStream>;
}

impl IntoUnixStream for &Path {
    fn into_unix_stream(self) -> Result<UnixStream> {
        if let Some(fd) = safe_descriptor_from_path(self)
            .with_context(|| format!("failed to open event device '{}'", self.display()))?
        {
            Ok(fd.into())
        } else {
            UnixStream::connect(self)
                .with_context(|| format!("failed to open event device '{}'", self.display()))
        }
    }
}

impl IntoUnixStream for &PathBuf {
    fn into_unix_stream(self) -> Result<UnixStream> {
        self.as_path().into_unix_stream()
    }
}

impl IntoUnixStream for UnixStream {
    fn into_unix_stream(self) -> Result<UnixStream> {
        Ok(self)
    }
}

pub type DeviceResult<T = VirtioDeviceStub> = Result<T>;

/// A trait for spawning virtio device instances and jails from their configuration structure.
///
/// Implementors become able to create virtio devices and jails following their own configuration.
/// This trait also provides a few convenience methods for e.g. creating a virtio device and jail
/// at once.
pub trait VirtioDeviceBuilder: Sized {
    /// Base name of the device, as it will appear in logs.
    const NAME: &'static str;

    /// Create a regular virtio device from the configuration and `protection_type` setting.
    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>>;

    /// Create a device suitable for being run as a vhost-user instance.
    ///
    /// It is ok to leave this method unimplemented if the device is not intended to be used with
    /// vhost-user.
    fn create_vhost_user_device(
        self,
        _keep_rds: &mut Vec<RawDescriptor>,
    ) -> anyhow::Result<Box<dyn VhostUserDeviceBuilder>> {
        unimplemented!()
    }

    /// Create a jail that is suitable to run a device.
    ///
    /// The default implementation creates a simple jail with a seccomp policy derived from the
    /// base name of the device.
    fn create_jail(
        &self,
        jail_config: Option<&JailConfig>,
        virtio_transport: VirtioDeviceType,
    ) -> anyhow::Result<Option<Minijail>> {
        simple_jail(
            jail_config,
            &virtio_transport.seccomp_policy_file(Self::NAME),
        )
    }

    /// Helper method to return a `VirtioDeviceStub` filled using `create_virtio_device` and
    /// `create_jail`.
    ///
    /// This helper should cover the needs of most devices when run as regular virtio devices.
    fn create_virtio_device_and_jail(
        self,
        protection_type: ProtectionType,
        jail_config: Option<&JailConfig>,
    ) -> DeviceResult {
        let jail = self.create_jail(jail_config, VirtioDeviceType::Regular)?;
        let dev = self.create_virtio_device(protection_type)?;
        Ok(VirtioDeviceStub { dev, jail })
    }
}

/// A one-shot configuration structure for implementing `VirtioDeviceBuilder`. We cannot do it on
/// `DiskOption` directly because disk devices can be passed an optional control tube.
pub struct DiskConfig<'a> {
    /// Options for disk creation.
    disk: &'a DiskOption,
    /// Optional control tube for the device.
    device_tube: Option<Tube>,
}

impl<'a> DiskConfig<'a> {
    pub fn new(disk: &'a DiskOption, device_tube: Option<Tube>) -> Self {
        Self { disk, device_tube }
    }
}

impl VirtioDeviceBuilder for DiskConfig<'_> {
    const NAME: &'static str = "block";

    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>> {
        info!(
            "Trying to attach block device: {}",
            self.disk.path.display(),
        );
        let disk_image = self.disk.open()?;
        let base_features = virtio::base_features(protection_type);
        Ok(Box::new(
            virtio::BlockAsync::new(
                base_features,
                disk_image,
                self.disk,
                self.device_tube,
                self.disk.queue_size,
                None,
            )
            .context("failed to create block device")?,
        ))
    }

    fn create_vhost_user_device(
        self,
        keep_rds: &mut Vec<RawDescriptor>,
    ) -> anyhow::Result<Box<dyn VhostUserDeviceBuilder>> {
        let disk = self.disk;
        let disk_image = disk.open()?;
        let base_features = virtio::base_features(ProtectionType::Unprotected);

        let block = Box::new(
            virtio::BlockAsync::new(
                base_features,
                disk_image,
                disk,
                self.device_tube,
                disk.queue_size,
                None,
            )
            .context("failed to create block device")?,
        );
        keep_rds.extend(block.keep_rds());

        Ok(block)
    }
}

pub struct ScsiConfig<'a>(pub &'a [ScsiOption]);

impl<'a> VirtioDeviceBuilder for &'a ScsiConfig<'a> {
    const NAME: &'static str = "scsi";

    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>> {
        let base_features = virtio::base_features(protection_type);
        let disks = self
            .0
            .iter()
            .map(|op| {
                info!("Trying to attach a scsi device: {}", op.path.display());
                let file = op.open()?;
                Ok(virtio::ScsiDiskConfig {
                    file,
                    block_size: op.block_size,
                    read_only: op.read_only,
                    device_type: op.type_,
                })
            })
            .collect::<anyhow::Result<_>>()?;
        let controller = virtio::ScsiController::new(base_features, disks)
            .context("failed to create a scsi controller")?;
        Ok(Box::new(controller))
    }
}

fn vhost_user_connection(
    path: &Path,
    connect_timeout_ms: Option<u64>,
) -> Result<vmm_vhost::Connection<vmm_vhost::FrontendReq>> {
    let deadline = connect_timeout_ms.map(|t| Instant::now() + Duration::from_millis(t));
    let mut first = true;
    loop {
        match UnixStream::connect(path) {
            Ok(sock) => {
                let connection = sock
                    .try_into()
                    .context("failed to construct Connection from UnixStream")?;
                return Ok(connection);
            }
            Err(e) => {
                // ConnectionRefused => Might be a stale file the backend hasn't deleted yet.
                // NotFound => Might be the backend hasn't bound the socket yet.
                if e.kind() == ErrorKind::ConnectionRefused || e.kind() == ErrorKind::NotFound {
                    if let Some(deadline) = deadline {
                        if first {
                            first = false;
                            warn!(
                                "vhost-user socket path {} not available. retrying up to {} ms",
                                path.display(),
                                connect_timeout_ms.unwrap()
                            );
                        }
                        if Instant::now() > deadline {
                            anyhow::bail!(
                                "timeout waiting for vhost-user socket path {}: final error: {e:#}",
                                path.display()
                            );
                        }
                        std::thread::sleep(Duration::from_millis(1));
                        continue;
                    }
                }
                return Err(e).with_context(|| {
                    format!(
                        "failed to connect to vhost-user socket path {}",
                        path.display()
                    )
                });
            }
        }
    }
}

fn is_socket(path: &PathBuf) -> bool {
    match fs::metadata(path) {
        Ok(metadata) => metadata.file_type().is_socket(),
        Err(_) => false, // Assume not a socket if we can't get metadata
    }
}

fn vhost_user_connection_from_socket_fd(
    fd: u32,
) -> Result<vmm_vhost::Connection<vmm_vhost::FrontendReq>> {
    let path = PathBuf::from(format!("/proc/self/fd/{}", fd));
    if !is_socket(&path) {
        anyhow::bail!("path {} is not socket", path.display());
    }

    let safe_fd = safe_descriptor_from_cmdline_fd(&(fd as i32))?;

    safe_fd
        .try_into()
        .context("failed to create vhost-user connection from fd")
}

pub fn create_vhost_user_frontend(
    protection_type: ProtectionType,
    opt: &VhostUserFrontendOption,
    connect_timeout_ms: Option<u64>,
) -> DeviceResult {
    let connection = if let Some(socket_fd) = safe_descriptor_from_path(&opt.socket)? {
        socket_fd
            .try_into()
            .context("failed to create vhost-user connection from fd")?
    } else {
        vhost_user_connection(&opt.socket, connect_timeout_ms)?
    };
    let dev = VhostUserFrontend::new(
        opt.type_,
        virtio::base_features(protection_type),
        connection,
        opt.max_queue_size,
        opt.pci_address,
    )
    .context("failed to set up vhost-user frontend")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        // no sandbox here because virtqueue handling is exported to a different process.
        jail: None,
    })
}

pub fn create_vhost_user_fs_device(
    protection_type: ProtectionType,
    option: &VhostUserFsOption,
) -> DeviceResult {
    let connection = match (&option.socket_path, option.socket_fd) {
        (Some(socket), None) => vhost_user_connection(socket, None)?,
        (None, Some(fd)) => vhost_user_connection_from_socket_fd(fd)?,
        (Some(_), Some(_)) => bail!("Cannot specify both a UDS path and a file descriptor"),
        (None, None) => bail!("Must specify either a socket or a file descriptor"),
    };
    let dev = VhostUserFrontend::new_fs(
        virtio::base_features(protection_type),
        connection,
        option.max_queue_size,
        option.tag.as_deref(),
    )
    .context("failed to set up vhost-user fs device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        // no sandbox here because virtqueue handling is exported to a different process.
        jail: None,
    })
}

pub fn create_rng_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
) -> DeviceResult {
    let dev =
        virtio::Rng::new(virtio::base_features(protection_type)).context("failed to set up rng")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "rng_device")?,
    })
}

/// virtio-gunyah-accept: transport for VmAccept::Sync runtime attaches on protected Gunyah.
/// `tube` is the device end for accept notifications; `pool_tube` is a second device end used
/// only by the pool worker for its RegisterMemory round trips. Two tubes and two worker threads,
/// because a grow makes the pool worker wait on a share whose completion needs the accept worker.
pub fn create_gunyah_accept_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    tube: Tube,
    pool_tube: Tube,
) -> DeviceResult {
    let dev = virtio::GunyahAccept::new(virtio::base_features(protection_type), tube, pool_tube);

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "gunyah_accept_device")?,
    })
}

#[cfg(feature = "audio")]
pub fn create_virtio_snd_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    snd_params: SndParameters,
    snd_device_tube: Tube,
    worker_process_pids: &mut BTreeSet<Pid>,
    helper_pid_labels: &mut BTreeMap<u32, String>,
) -> DeviceResult {
    if snd_params.uid.is_some() {
        return create_unprivileged_virtio_snd_device(
            protection_type,
            snd_params,
            worker_process_pids,
            helper_pid_labels,
        );
    }
    let backend = snd_params.backend;
    let dev = virtio::snd::common_backend::VirtioSnd::new(
        virtio::base_features(protection_type),
        snd_params,
        snd_device_tube,
    )
    .context("failed to create cras sound device")?;

    use virtio::snd::parameters::StreamSourceBackend as Backend;

    let policy = match backend {
        Backend::NULL | Backend::FILE => "snd_null_device",
        #[cfg(feature = "audio_aaudio")]
        Backend::Sys(virtio::snd::sys::StreamSourceBackend::AAUDIO) => "snd_aaudio_device",
        #[cfg(feature = "audio_cras")]
        Backend::Sys(virtio::snd::sys::StreamSourceBackend::CRAS) => "snd_cras_device",
        #[cfg(not(any(feature = "audio_cras", feature = "audio_aaudio")))]
        _ => unreachable!(),
    };

    let jail = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, policy);
        #[cfg(feature = "audio_cras")]
        if backend == Backend::Sys(virtio::snd::sys::StreamSourceBackend::CRAS) {
            config.bind_mounts = true;
        }
        // TODO(b/267574679): running as current_user may not be required for snd device.
        config.run_as = RunAsUser::CurrentUser;
        #[allow(unused_mut)]
        let mut jail =
            create_sandbox_minijail(&jail_config.pivot_root, MAX_OPEN_FILES_DEFAULT, &config)?;
        #[cfg(feature = "audio_cras")]
        if backend == Backend::Sys(virtio::snd::sys::StreamSourceBackend::CRAS) {
            let run_cras_path = Path::new("/run/cras");
            jail.mount_bind(run_cras_path, run_cras_path, true)?;
        }
        Some(jail)
    } else {
        None
    };

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail,
    })
}

/// Builds a virtio-snd device whose audio backend runs as `uid` in a child process.
///
/// The guest cannot tell this apart from the in-process device: vhost-user moves the virtqueue
/// handling to the other side of a socket, but the device the guest enumerates is the same one.
/// See `device_helper` for why the backend cannot simply stay here.
///
/// The child's pid is labelled the way the media helper's is, so a snd helper that dies is a
/// logged crash rather than a stray child waved through (`logs/vpu_wp/M3.md` §9 item 3).
fn create_unprivileged_virtio_snd_device(
    protection_type: ProtectionType,
    mut snd_params: SndParameters,
    worker_process_pids: &mut BTreeSet<Pid>,
    helper_pid_labels: &mut BTreeMap<u32, String>,
) -> DeviceResult {
    // The backend process builds its own feature set out of nothing but these parameters, and the
    // frontend below can only mask against what the backend offers -- so the one thing the backend
    // cannot work out for itself, that this VM's memory is not the host's to address, has to be
    // carried across. Same rule `base_features` applies to every in-process device.
    snd_params.access_platform = protection_type != ProtectionType::Unprotected;

    let uid = snd_params
        .uid
        .ok_or_else(|| anyhow!("create_unprivileged_virtio_snd_device called without a uid"))?;
    let gid = snd_params.gid.unwrap_or(uid);
    let supp_gids = std::mem::take(&mut snd_params.supp_gids);
    // Whatever the child does, it must not try to spawn a backend of its own.
    snd_params.uid = None;
    snd_params.gid = None;
    let config =
        serde_json::to_string(&snd_params).context("failed to serialise snd parameters")?;

    let (vmm_end, pid) =
        crate::crosvm::sys::linux::device_helper::launch("snd", config, uid, gid, supp_gids, None, None)
            .context("failed to launch the unprivileged snd backend")?;
    // So that the child exiting cleanly is not reported as a device crashing, and anything else
    // is, under a name.
    worker_process_pids.insert(pid);
    helper_pid_labels.insert(pid as u32, "snd helper".to_string());
    // This child exec'd /proc/self/exe too, so `ps` calls it `exe`; the same line the media
    // helper gets (D14).
    info!(
        "launched snd helper: pid {}, uid {}, gid {}, backend {}, card_index {}, log level {}",
        pid,
        uid,
        gid,
        // The `backend=` spelling the command line uses, not `Debug`'s `Sys(AAUDIO)`.
        String::from(snd_params.backend),
        snd_params.card_index,
        // What the helper was actually started at. A `debug!` in a backend only reaches the log
        // when this says so, and until D57 it always said `info` (VPU_DESIGN.md §6.2).
        crate::crosvm::sys::linux::device_helper::vmm_log_filter(),
    );

    let connection = vmm_end
        .try_into()
        .context("failed to create a vhost-user connection to the snd backend")?;

    let dev = VhostUserFrontend::new(
        virtio::DeviceType::Sound,
        virtio::base_features(protection_type),
        connection,
        None,
        None,
    )
    .context("failed to set up the vhost-user frontend for snd")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        // No sandbox here: virtqueue handling happens in the backend process.
        jail: None,
    })
}

#[cfg(feature = "vtpm")]
pub fn create_vtpm_proxy_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
) -> DeviceResult {
    let jail = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, "vtpm_proxy_device");
        config.bind_mounts = true;
        let mut jail =
            create_sandbox_minijail(&jail_config.pivot_root, MAX_OPEN_FILES_DEFAULT, &config)?;
        let system_bus_socket_path = Path::new("/run/dbus/system_bus_socket");
        jail.mount_bind(system_bus_socket_path, system_bus_socket_path, true)?;
        Some(jail)
    } else {
        None
    };

    let backend = VtpmProxy::new();
    let dev = virtio::Tpm::new(Box::new(backend), virtio::base_features(protection_type));

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail,
    })
}

pub fn create_single_touch_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    single_touch_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = single_touch_socket
        .into_unix_stream()
        .context("failed configuring virtio single touch")?;

    let dev = virtio::input::new_single_touch(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;
    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_absolute_mouse_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    absolute_mouse_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = absolute_mouse_socket
        .into_unix_stream()
        .context("failed configuring virtio absolute mouse")?;

    let dev = virtio::input::new_absolute_mouse(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;
    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_multi_touch_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    multi_touch_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = multi_touch_socket
        .into_unix_stream()
        .context("failed configuring virtio multi touch")?;

    let dev = virtio::input::new_multi_touch(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_trackpad_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    trackpad_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = trackpad_socket
        .into_unix_stream()
        .context("failed configuring virtio trackpad")?;

    let dev = virtio::input::new_trackpad(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

#[allow(clippy::too_many_arguments)]
pub fn create_multi_finger_trackpad_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    trackpad_socket: T,
    width: u32,
    height: u32,
    res: u32,
    contacts: u32,
    touch_size: bool,
    haptics: bool,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = trackpad_socket
        .into_unix_stream()
        .context("failed configuring virtio trackpad")?;

    let dev = virtio::input::new_multi_finger_trackpad(
        idx,
        socket,
        width,
        height,
        res,
        contacts,
        touch_size,
        haptics,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_stylus_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    stylus_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = stylus_socket
        .into_unix_stream()
        .context("failed configuring virtio stylus")?;

    let dev = virtio::input::new_stylus(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_multitouch_trackpad_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    trackpad_socket: T,
    width: u32,
    height: u32,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = trackpad_socket
        .into_unix_stream()
        .context("failed configuring virtio trackpad")?;

    let dev = virtio::input::new_multitouch_trackpad(
        idx,
        socket,
        width,
        height,
        name,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_mouse_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    mouse_socket: T,
    idx: u32,
) -> DeviceResult {
    let socket = mouse_socket
        .into_unix_stream()
        .context("failed configuring virtio mouse")?;

    // `--input mouse` takes no name=: a relative pointer carries no output binding (it walks from
    // one output to the next and the compositor follows focus), so there is nothing for a
    // per-device name to key a mapping to.
    let dev = virtio::input::new_mouse(idx, socket, None, virtio::base_features(protection_type))
        .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_keyboard_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    keyboard_socket: T,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = keyboard_socket
        .into_unix_stream()
        .context("failed configuring virtio keyboard")?;

    // Named, unlike the relative mouse above: a keyboard belongs to a scanout, so a VM has one per
    // screen and the guest's device list needs them told apart. `None` keeps the generated
    // "Crosvm Virtio Keyboard <idx>", which still fits a lone unnamed keyboard.
    let dev = virtio::input::new_keyboard(idx, socket, name, virtio::base_features(protection_type))
        .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_switches_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    switches_socket: T,
    idx: u32,
) -> DeviceResult {
    let socket = switches_socket
        .into_unix_stream()
        .context("failed configuring virtio switches")?;

    let dev = virtio::input::new_switches(idx, socket, virtio::base_features(protection_type))
        .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_vibrator_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    vibrator_socket: T,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let socket = vibrator_socket
        .into_unix_stream()
        .context("failed configuring virtio vibrator")?;

    let dev =
        virtio::input::new_vibrator(idx, socket, virtio::base_features(protection_type), name)
            .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_rotary_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    rotary_socket: T,
    idx: u32,
) -> DeviceResult {
    let socket = rotary_socket
        .into_unix_stream()
        .context("failed configuring virtio rotary")?;

    let dev = virtio::input::new_rotary(idx, socket, virtio::base_features(protection_type))
        .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

/// Motion sensors (an accelerometer and a gyroscope, and with `magnetometer` the magnetic field and
/// heading), fed by the host's sensors when `host_sensors` is set and by whatever writes to
/// `socket` (which overrides them while it writes). The device reads one end of a socket pair;
/// spawn_motion_feeder writes the other.
pub fn create_motion_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    socket: Option<&Path>,
    host_sensors: bool,
    magnetometer: bool,
    name: Option<&str>,
    idx: u32,
) -> DeviceResult {
    let external = socket
        .map(|path| path.into_unix_stream())
        .transpose()
        .context("failed configuring virtio motion sensors")?;
    let (device_end, feeder_end) =
        UnixStream::pair().context("failed to create the motion sensors' feed")?;
    virtio::input::spawn_motion_feeder(external, feeder_end, host_sensors, magnetometer)
        .context("failed to start feeding the motion sensors")?;

    let dev = virtio::input::new_motion(
        idx,
        device_end,
        virtio::base_features(protection_type),
        name,
        magnetometer,
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_vinput_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    dev_path: &Path,
    width_mm: Option<std::num::NonZeroU32>,
    height_mm: Option<std::num::NonZeroU32>,
) -> DeviceResult {
    let physical_size_mm = match (width_mm, height_mm) {
        (Some(w), Some(h)) => Some((w, h)),
        (None, None) => None,
        _ => bail!("evdev width-mm and height-mm must be specified together"),
    };
    let dev_file = OpenOptions::new()
        .read(true)
        .write(true)
        .open(dev_path)
        .with_context(|| format!("failed to open vinput device {}", dev_path.display()))?;

    let dev = virtio::input::new_evdev(
        dev_file,
        virtio::base_features(protection_type),
        physical_size_mm,
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

pub fn create_custom_device<T: IntoUnixStream>(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    custom_device_socket: T,
    idx: u32,
    input_config_path: PathBuf,
) -> DeviceResult {
    let socket = custom_device_socket
        .into_unix_stream()
        .context("failed configuring custom virtio input device")?;

    let dev = virtio::input::new_custom(
        idx,
        socket,
        input_config_path,
        virtio::base_features(protection_type),
    )
    .context("failed to set up input device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "input_device")?,
    })
}

#[cfg(feature = "balloon")]
pub fn create_balloon_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    tube: Tube,
    inflate_tube: Option<Tube>,
    init_balloon_size: u64,
    vm_memory_client: VmMemoryClient,
    enabled_features: u64,
    #[cfg(feature = "registered_events")] registered_evt_q: Option<SendTube>,
    ws_num_bins: u8,
) -> DeviceResult {
    let dev = virtio::Balloon::new(
        virtio::base_features(protection_type),
        tube,
        vm_memory_client,
        inflate_tube,
        init_balloon_size,
        enabled_features,
        #[cfg(feature = "registered_events")]
        registered_evt_q,
        ws_num_bins,
    )
    .context("failed to create balloon")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "balloon_device")?,
    })
}

#[cfg(feature = "pvclock")]
pub fn create_pvclock_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    tsc_frequency: u64,
    suspend_tube: Tube,
) -> DeviceResult {
    let dev = PvClock::new(
        virtio::base_features(protection_type),
        tsc_frequency,
        suspend_tube,
    );

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "pvclock_device")?,
    })
}

#[cfg(feature = "net")]
impl VirtioDeviceBuilder for &NetParameters {
    const NAME: &'static str = "net";

    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>> {
        let vq_pairs = self.vq_pairs.unwrap_or(1);
        let multi_vq = vq_pairs > 1 && self.vhost_net.is_none();

        let features = virtio::base_features(protection_type);
        let (tap, mac) = create_tap_for_net_device(&self.mode, multi_vq)?;

        Ok(if let Some(vhost_net) = &self.vhost_net {
            Box::new(
                virtio::vhost::Net::<_, vhost::Net<_>>::new(
                    &vhost_net.device,
                    features,
                    tap,
                    mac,
                    self.packed_queue,
                    self.pci_address,
                )
                .context("failed to set up virtio-vhost networking")?,
            ) as Box<dyn VirtioDevice>
        } else {
            Box::new(
                virtio::Net::new(
                    features,
                    tap,
                    vq_pairs,
                    mac,
                    self.packed_queue,
                    self.pci_address,
                )
                .context("failed to set up virtio networking")?,
            ) as Box<dyn VirtioDevice>
        })
    }

    fn create_jail(
        &self,
        jail_config: Option<&JailConfig>,
        virtio_transport: VirtioDeviceType,
    ) -> anyhow::Result<Option<Minijail>> {
        let policy = if self.vhost_net.is_some() {
            "vhost_net"
        } else {
            "net"
        };

        simple_jail(jail_config, &virtio_transport.seccomp_policy_file(policy))
    }

    fn create_vhost_user_device(
        self,
        keep_rds: &mut Vec<RawDescriptor>,
    ) -> anyhow::Result<Box<dyn VhostUserDeviceBuilder>> {
        let vq_pairs = self.vq_pairs.unwrap_or(1);
        let multi_vq = vq_pairs > 1 && self.vhost_net.is_none();
        let (tap, _mac) = create_tap_for_net_device(&self.mode, multi_vq)?;

        let backend = NetBackend::new(tap)?;

        keep_rds.extend(backend.as_raw_descriptors());

        Ok(Box::new(backend))
    }
}

/// Create a new tap interface based on NetParametersMode.
#[cfg(feature = "net")]
fn create_tap_for_net_device(
    mode: &NetParametersMode,
    multi_vq: bool,
) -> DeviceResult<(Tap, Option<MacAddress>)> {
    match mode {
        NetParametersMode::TapName { tap_name, mac } => {
            let tap = Tap::new_with_name(tap_name.as_bytes(), true, multi_vq)
                .map_err(NetError::TapOpen)?;
            Ok((tap, *mac))
        }
        NetParametersMode::TapFd { tap_fd, mac } => {
            // SAFETY:
            // Safe because we ensure that we get a unique handle to the fd.
            let tap = unsafe {
                Tap::from_raw_descriptor(
                    validate_raw_descriptor(*tap_fd)
                        .context("failed to validate tap descriptor")?,
                )
                .context("failed to create tap device")?
            };
            Ok((tap, *mac))
        }
        NetParametersMode::RawConfig {
            host_ip,
            netmask,
            mac,
        } => {
            let tap = Tap::new(true, multi_vq).map_err(NetError::TapOpen)?;
            tap.set_ip_addr(*host_ip).map_err(NetError::TapSetIp)?;
            tap.set_netmask(*netmask).map_err(NetError::TapSetNetmask)?;
            tap.set_mac_address(*mac)
                .map_err(NetError::TapSetMacAddress)?;
            tap.enable().map_err(NetError::TapEnable)?;
            Ok((tap, None))
        }
    }
}

pub fn create_wayland_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    wayland_socket_paths: &BTreeMap<String, PathBuf>,
    resource_bridge: Option<Tube>,
) -> DeviceResult {
    let wayland_socket_dirs = wayland_socket_paths
        .iter()
        .map(|(_name, path)| path.parent())
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| anyhow!("wayland socket path has no parent or file name"))?;

    let features = virtio::base_features(protection_type);
    let dev = virtio::Wl::new(features, wayland_socket_paths.clone(), resource_bridge)
        .context("failed to create wayland device")?;

    let jail = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, "wl_device");
        config.bind_mounts = true;
        let mut jail = create_gpu_minijail(
            &jail_config.pivot_root,
            &config,
            /* render_node_only= */ false,
            /* snapshot_scratch_path= */ None,
        )?;
        // Bind mount the wayland socket's directory into jail's root. This is necessary since
        // each new wayland context must open() the socket. If the wayland socket is ever
        // destroyed and remade in the same host directory, new connections will be possible
        // without restarting the wayland device.
        for dir in &wayland_socket_dirs {
            jail.mount(dir, dir, "", (libc::MS_BIND | libc::MS_REC) as usize)?;
        }

        Some(jail)
    } else {
        None
    };

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail,
    })
}

#[cfg(any(feature = "video-decoder", feature = "video-encoder"))]
fn create_video_device_jail(
    backend: VideoBackendType,
    jail_config: &JailConfig,
    typ: VideoDeviceType,
) -> Result<Minijail> {
    match typ {
        #[cfg(feature = "video-decoder")]
        VideoDeviceType::Decoder => {}
        #[cfg(feature = "video-encoder")]
        VideoDeviceType::Encoder => {}
        #[cfg(any(not(feature = "video-decoder"), not(feature = "video-encoder")))]
        // `typ` is always a VideoDeviceType enabled
        device_type => unreachable!("Not compiled with {:?} enabled", device_type),
    };
    let mut config = SandboxConfig::new(jail_config, "video_device");
    config.bind_mounts = true;
    let mut jail =
        create_sandbox_minijail(&jail_config.pivot_root, MAX_OPEN_FILES_DEFAULT, &config)?;

    let need_drm_device = match backend {
        #[cfg(any(feature = "libvda", feature = "libvda-stub"))]
        VideoBackendType::Libvda => true,
        #[cfg(any(feature = "libvda", feature = "libvda-stub"))]
        VideoBackendType::LibvdaVd => true,
        #[cfg(feature = "vaapi")]
        VideoBackendType::Vaapi => true,
        #[cfg(feature = "ffmpeg")]
        VideoBackendType::Ffmpeg => false,
    };

    if need_drm_device {
        jail_mount_bind_drm(&mut jail, /* render_node_only= */ true)?;
    }

    #[cfg(target_arch = "x86_64")]
    {
        // Device nodes used by libdrm through minigbm in libvda on AMD devices.
        let sys_dev_char_path = Path::new("/sys/dev/char");
        jail.mount_bind(sys_dev_char_path, sys_dev_char_path, false)?;
        let sys_devices_path = Path::new("/sys/devices");
        jail.mount_bind(sys_devices_path, sys_devices_path, false)?;

        // Required for loading dri or vulkan libraries loaded by minigbm on AMD devices.
        jail_mount_bind_if_exists(&mut jail, &["/usr/lib64", "/usr/lib", "/usr/share/vulkan"])?;
    }

    // Device nodes required by libchrome which establishes Mojo connection in libvda.
    let dev_urandom_path = Path::new("/dev/urandom");
    jail.mount_bind(dev_urandom_path, dev_urandom_path, false)?;
    let system_bus_socket_path = Path::new("/run/dbus/system_bus_socket");
    jail.mount_bind(system_bus_socket_path, system_bus_socket_path, true)?;

    Ok(jail)
}

#[cfg(any(feature = "video-decoder", feature = "video-encoder"))]
pub fn create_video_device(
    backend: VideoBackendType,
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    typ: VideoDeviceType,
    resource_bridge: Tube,
) -> DeviceResult {
    let jail = if let Some(jail_config) = jail_config {
        Some(create_video_device_jail(backend, jail_config, typ)?)
    } else {
        None
    };

    Ok(VirtioDeviceStub {
        dev: Box::new(devices::virtio::VideoDevice::new(
            virtio::base_features(protection_type),
            typ,
            backend,
            Some(resource_bridge),
        )),
        jail,
    })
}

#[cfg(any(feature = "video-decoder", feature = "video-encoder"))]
pub fn register_video_device(
    backend: VideoBackendType,
    devs: &mut Vec<VirtioDeviceStub>,
    video_tube: Tube,
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    typ: VideoDeviceType,
) -> Result<()> {
    devs.push(create_video_device(
        backend,
        protection_type,
        jail_config,
        typ,
        video_tube,
    )?);
    Ok(())
}

/// Create the `--virtio-media` device `config` describes, serving its `MMAP` buffers out of
/// `pool` when the VM has a `media_host` pool and out of a PCI shared-memory BAR otherwise
/// (`VPU_DESIGN.md` §3.2, §3.5).
///
/// With `uid=` the device runs in a helper process under that uid instead, the way `--virtio-snd`
/// does (`VPU_DESIGN.md` §6); `mem` is then what the host-accessible windows are computed from,
/// and the helper's pid is recorded so its exit is judged and logged as one of ours.
///
/// Which kinds exist and where is [`MediaDeviceKind::support`]'s table, and it is consulted
/// before `uid=` decides where the device is built: a kind nothing implements is refused here,
/// by name, so a command line written for a later milestone fails to start rather than starting
/// a helper that refuses it on the far side of a socket (B4 §7.1, defect D15). `kind=camera`
/// exists in the helper alone -- the camera service refuses uid 0 (design §7.1) -- and so do
/// the two codec kinds (design §7.4), so without `uid=` they are refused here too.
#[cfg(feature = "media")]
pub fn create_virtio_media_device(
    protection_type: ProtectionType,
    config: &MediaDeviceConfig,
    pool: Option<MediaPool>,
    mem: &GuestMemory,
    worker_process_pids: &mut BTreeSet<Pid>,
    helper_pid_labels: &mut BTreeMap<u32, String>,
) -> DeviceResult {
    use devices::virtio::media::create_virtio_media_loopback_device;
    use devices::virtio::media::create_virtio_media_simple_capture_device;

    // The kind before the uid. A kind nothing implements must be refused before anything is
    // launched, or `uid=` sends it to a helper that refuses it by name on its own stderr while
    // the error the VMM reports is `failed to get features: ... Connection reset by peer` (D15).
    if config.kind.support() == MediaDeviceSupport::Unimplemented {
        bail!("{}", config.kind.unimplemented_message());
    }

    if config.uid.is_some() {
        return create_unprivileged_virtio_media_device(
            protection_type,
            config,
            pool,
            mem,
            worker_process_pids,
            helper_pid_labels,
        );
    }

    let features = virtio::base_features(protection_type);
    let dev = match config.kind {
        MediaDeviceKind::Simple => create_virtio_media_simple_capture_device(features, pool),
        MediaDeviceKind::Loopback => create_virtio_media_loopback_device(
            features,
            config.card.as_deref().unwrap_or("droidvm loopback"),
            pool,
        ),
        // `HelperOnly`, and this call has no uid.
        MediaDeviceKind::Camera => {
            bail!(
                "--virtio-media kind=camera needs uid=<app uid>: the camera device runs in a \
                 helper process under the app's uid, because cameraserver resolves the caller \
                 from the real uid and refuses root (VPU_DESIGN.md §7.1)"
            )
        }
        MediaDeviceKind::Decoder => {
            bail!(
                "--virtio-media kind=decoder needs uid=<app uid>: the decoder device runs in a \
                 helper process under the app's uid, because the codec services resolve the \
                 caller from the real uid and every codec device keeps to the one process model \
                 (VPU_DESIGN.md §7.4)"
            )
        }
        MediaDeviceKind::Encoder => {
            bail!(
                "--virtio-media kind=encoder needs uid=<app uid>: the encoder device runs in a \
                 helper process under the app's uid, because the codec services resolve the \
                 caller from the real uid and every codec device keeps to the one process model \
                 (VPU_DESIGN.md §7.4)"
            )
        }
    };

    Ok(VirtioDeviceStub { dev, jail: None })
}

/// Builds a virtio-media device whose backend runs as `config.uid` in a child process
/// (`crosvm device media`, `VPU_DESIGN.md` §6).
///
/// The guest cannot tell this apart from the in-process device: vhost-user moves the virtqueue
/// handling to the other side of a socket, but the device the guest enumerates is the same one.
/// The helper is pool-mode only -- the frontend forwards a shared-memory BAR to the GPU alone, so
/// there is no `Bar` shape out of process -- which is why a VM without a `media_host` pool is
/// refused here rather than given a device with no usable buffers (design §6.2, §3.3).
///
/// The helper's `GuestMemory` has no purposes and is never marked protected, so it is told, from
/// this VMM's memory, which guest-physical windows the host may touch; everything it maps for a
/// guest scatter-gather list is checked against them first (`HostAccessPolicy::Windows`).
///
/// The helper maps the pool but never allocates from it: the offset space stays with the VMM's
/// one allocator (a private allocator per helper is D49's aliasing; a static slice per helper
/// was F12's fix and starved a 4K decode), and the helper reserves and releases offsets over a
/// `Tube` whose child end travels as `--pool-fd`. The VMM's end goes to a `media pool <card>`
/// thread holding that helper's lease ([`MediaPool::spawn_server`]): when the helper exits or
/// dies, the tube's EOF ends the thread and the lease's drop sweeps every reservation the
/// helper still held back into the pool.
#[cfg(feature = "media")]
fn create_unprivileged_virtio_media_device(
    protection_type: ProtectionType,
    config: &MediaDeviceConfig,
    pool: Option<MediaPool>,
    mem: &GuestMemory,
    worker_process_pids: &mut BTreeSet<Pid>,
    helper_pid_labels: &mut BTreeMap<u32, String>,
) -> DeviceResult {
    use devices::virtio::media::guest_buf::host_accessible_windows;
    use devices::virtio::vhost::user::MediaBackendParams;

    let uid = config
        .uid
        .ok_or_else(|| anyhow!("create_unprivileged_virtio_media_device called without a uid"))?;
    let gid = config.gid.unwrap_or(uid);
    let pool = pool.ok_or_else(|| {
        anyhow!(
            "--virtio-media kind={},uid={} runs the device in a helper process, which serves \
             MMAP buffers from the media_host pool only, and this VM has no such pool: add \
             --pre-alloc media-host-mb=<MiB> (VPU_DESIGN.md §6.2)",
            config.kind.as_str(),
            uid
        )
    })?;
    let (pool_gpa, _) = pool.guest_range();

    // The helper builds its own feature set out of nothing but these parameters, and the frontend
    // below can only mask against what the backend offers -- so the one thing the helper cannot
    // work out for itself, that this VM's memory is not the host's to address, is carried across.
    // Same rule `base_features` applies to every in-process device, and the same one the snd
    // helper is told.
    // A decoder that may decode direct hands the SoC's driver guest buffers as udmabufs, and
    // Qualcomm's takes those only dressed as its own (`enable_udmabuf_msm_prime`). Where that
    // cannot be had the direct driver must not be tried at all: it refuses the first buffer and
    // keeps the guest pages it was given pinned for good, so the device is MediaCodec's alone.
    let mut decoder_backend = config.decoder_backend();
    let direct = if decoder_backend.may_be_direct() && config.kind == MediaDeviceKind::Decoder {
        raise_udmabuf_list_limit(16384);
        if enable_udmabuf_msm_prime() {
            true
        } else {
            warn!(
                "media helper: backend={} asked for, but this host cannot hand guest buffers to a \
                 direct decoder; the decoder is MediaCodec's",
                decoder_backend.as_str()
            );
            decoder_backend = devices::virtio::media::DecoderBackendKind::Mediacodec;
            false
        }
    } else {
        false
    };
    let params = MediaBackendParams {
        kind: config.kind,
        card: config.card.clone(),
        camera_id: config.camera_id.clone(),
        role: config.role.clone(),
        allow_sw: config.allow_sw,
        decoder_backend,
        pool_gpa,
        access_windows: host_accessible_windows(mem, protection_type.isolates_memory())
            .into_iter()
            .map(|window| (window.start, window.end - window.start + 1))
            .collect(),
        access_platform: protection_type != ProtectionType::Unprotected,
    };
    let config_json =
        serde_json::to_string(&params).context("failed to serialise media parameters")?;

    // The helper's line to the VMM's pool allocator. The child end travels by number as
    // `--pool-fd` (CLOEXEC cleared in `launch`, exactly like the vhost-user socket) and is
    // dropped here once the child holds it, so the child dying leaves no copy behind and the
    // server thread's recv sees a clean EOF.
    let (pool_server_end, pool_helper_end) =
        base::Tube::pair().context("failed to create the media pool tube pair")?;
    let pool_helper_fd = pool_helper_end.as_raw_descriptor();

    // No supplementary groups -- crosvm's own groups are root's -- except the one a decoder that
    // may talk to the SoC's codec driver itself (`backend=` a direct driver, or `auto`) needs: the
    // V4L2 codec nodes are `system:camera 0660` (msm_vidc's /dev/video32).
    // That decoder hands the driver guest buffers as udmabufs, one entry per scattered guest
    // page run: a 4K P010 frame in 16 KiB guest pages is ~1700 entries, past the module's default
    // `list_limit` of 1024, which only root may raise -- so it is raised here, best effort.
    // The node itself is root's (`crw------- root root` on Android): the helper, an app uid, could
    // not open it and every guest buffer reached the driver without a dma-buf. It is opened here,
    // before the privileges go, and handed down by number (`--udmabuf-fd`); without it (no udmabuf
    // driver) the helper still tries the path itself and says why it gets nothing.
    // And the dma-bufs have to be ones the codec driver takes as the host's own
    // (`enable_udmabuf_msm_prime`), which only root may switch on.
    // An encoder that may be direct needs only the group (msm_vidc's /dev/video33): it copies
    // frames into dma-heap buffers of its own, no guest memory reaches the driver.
    let direct_encoder =
        config.decoder_backend().may_be_direct() && config.kind == MediaDeviceKind::Encoder;
    let supp_gids = if direct {
        vec![AID_CAMERA]
    } else if direct_encoder {
        vec![AID_CAMERA]
    } else {
        Vec::new()
    };
    let udmabuf = if direct {
        match std::fs::OpenOptions::new().read(true).write(true).open("/dev/udmabuf") {
            Ok(file) => Some(file),
            Err(e) => {
                warn!("media helper: cannot open /dev/udmabuf for it: {}", e);
                None
            }
        }
    } else {
        None
    };
    let (vmm_end, pid) = crate::crosvm::sys::linux::device_helper::launch(
        "media",
        config_json,
        uid,
        gid,
        supp_gids,
        Some(pool_helper_fd),
        udmabuf.as_ref().map(std::os::fd::AsRawFd::as_raw_fd),
    )
    .context("failed to launch the unprivileged media backend")?;
    drop(pool_helper_end);
    drop(udmabuf);
    // The child exists from here on, so it is recorded and labelled BEFORE anything below can
    // fail out of this function (R8-10): a clean exit is then never reported as a device
    // crashing, anything else is reported under a name, and a failed server-thread spawn
    // cannot leave an unlabelled orphan no reaper knows.
    worker_process_pids.insert(pid);
    helper_pid_labels.insert(pid as u32, "media helper".to_string());
    // The card name the pool's log lines and server thread start under: `card=` when given,
    // else the kind's name. The helper's Hello then replaces it with the default card string
    // the device actually serves (`droidvm decoder`, `camera <id>`, ...), so the VMM's pool
    // lines end up naming what the guest's `v4l2-ctl --info` shows; this launch's log line
    // below keeps kind + card for the mapping between the two spellings.
    let pool_card = config
        .card
        .clone()
        .unwrap_or_else(|| config.kind.as_str().to_string());
    pool.spawn_server(&pool_card, pool_server_end)
        .context("failed to start the media pool server thread")?;
    // The child exec'd /proc/self/exe, so its `comm` is `exe` and no `ps` will ever show what it
    // is: this line is the only place a running helper is named (B4 §5.1, defect D14). Find it
    // later by cmdline, not by name -- `deploy/vpu/README.md` has the one-liner.
    info!(
        "launched media helper: pid {}, uid {}, gid {}, kind {}, card {}, pool_gpa {:#x}, pool \
         served by the VMM over fd {}, {} access window(s), log level {}",
        pid,
        uid,
        gid,
        config.kind.as_str(),
        config.card.as_deref().unwrap_or("<default>"),
        pool_gpa,
        pool_helper_fd,
        params.access_windows.len(),
        // What the helper was actually started at. A `debug!` in a backend only reaches the log
        // when this says so, and until D57 it always said `info` (VPU_DESIGN.md §6.2).
        crate::crosvm::sys::linux::device_helper::vmm_log_filter(),
    );

    // `VhostUserFrontend::new` below is the vhost-user handshake: `set_owner`, `get_features`,
    // `get_protocol_features`, each a blocking read on this socket with no timeout of its own, and
    // the helper answers only once it has built its device -- for `kind=camera`, after a round of
    // binder work (`review-m4` R4). A helper that never answers would hold the VM in device
    // creation for good, so the wait is bounded; a helper that has already given up is named,
    // because the child reaper that would otherwise report it is not running yet.
    let watchdog = HandshakeWatchdog::arm(&vmm_end, pid)?;

    let connection = vmm_end
        .try_into()
        .context("failed to create a vhost-user connection to the media backend")?;

    let result = VhostUserFrontend::new(
        virtio::DeviceType::Media,
        virtio::base_features(protection_type),
        connection,
        None,
        None,
    );
    if watchdog.finish() {
        // The socket has been shut down; this connection is finished whatever `new` returned.
        bail!("{}", media_handshake_failure(pid, true));
    }
    let dev = result.with_context(|| media_handshake_failure(pid, false))?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        // No sandbox here: virtqueue handling happens in the backend process.
        jail: None,
    })
}

/// Android's `camera` group (`AID_CAMERA`), which owns the video codec nodes.
const AID_CAMERA: u32 = 1006;

/// Raise the udmabuf module's per-buffer entry limit to at least `wanted`, if it is lower and
/// this process may write it. A failure is logged and otherwise ignored: buffers with fewer
/// entries still work, and the decoder falls back to MediaCodec for one it cannot import.
fn raise_udmabuf_list_limit(wanted: u32) {
    const PATH: &str = "/sys/module/udmabuf/parameters/list_limit";
    let current = std::fs::read_to_string(PATH)
        .ok()
        .and_then(|text| text.trim().parse::<u32>().ok());
    if current.is_some_and(|limit| limit >= wanted) {
        return;
    }
    match std::fs::write(PATH, wanted.to_string()) {
        Ok(()) => info!("udmabuf list_limit {:?} -> {}", current, wanted),
        Err(e) => warn!("cannot raise udmabuf list_limit ({:?}) to {}: {}", current, wanted, e),
    }
}

/// Qualcomm's msm_vidc takes only dma-bufs the vendor mem_buf layer knows. Any other one it
/// calls secure and refuses ("secure buffer mapping to non-secure region 8 not allowed", QBUF
/// EINVAL), and the instance goes into its error state, keeping the guest buffers already queued
/// for good (no REQBUFS(0) after that: EBUSY): a direct decoder got no frame, and the guest
/// pages those udmabufs pinned outlived the VM (SM8850, 11-13 to 11-15). DroidVM's udmabuf module
/// (gunyah_host_mod/udmabuf) exports through mem_buf, as the host's own buffers, while its
/// `msm_prime` switch is on; it is read at each create, so it is turned on here, before the guest
/// allocates anything -- as the KMS display does for msm_drm (`gpu_display_kms.rs` `MsmPrime`).
/// It stays on: later udmabufs of every VM are mem_buf ones, which KGSL takes as it took them
/// before (its access check passes a host-only buffer). A KMS display that ends puts back what it
/// found, which may switch it off under a running direct decoder; its next sessions then fail as
/// before this switch existed. Without the switch (an older module, a host with no mem_buf) the
/// guest buffers stay plain and a Qualcomm direct driver refuses them.
///
/// Returns whether guest buffers will be dressed. `false` where the module, the switch or -- on a
/// module that says so (`msm_prime_ready`) -- a mem_buf interface it knows is missing: Qualcomm
/// changed that interface between kernels (a 6.12 phone has no `mem_buf_vmperm_release`), and a
/// module that cannot use it exports plain buffers whatever the switch says.
fn enable_udmabuf_msm_prime() -> bool {
    let path = std::fs::read_dir("/sys/module").ok().and_then(|dir| {
        dir.flatten()
            .filter(|e| e.file_name().to_string_lossy().starts_with("udmabuf_gki_"))
            .map(|e| e.path().join("parameters/msm_prime"))
            .find(|p| p.exists())
    });
    let Some(path) = path else {
        warn!("udmabuf msm_prime unavailable: a Qualcomm direct decoder would refuse guest buffers");
        return false;
    };
    let ready = path.with_file_name("msm_prime_ready");
    if let Ok(text) = std::fs::read_to_string(&ready) {
        if !matches!(text.trim(), "Y" | "1") {
            warn!(
                "{} says the udmabuf module cannot export mem_buf buffers on this kernel: a \
                 Qualcomm direct decoder would refuse guest buffers",
                ready.display()
            );
            return false;
        }
    }
    let previous = std::fs::read_to_string(&path).unwrap_or_default();
    if matches!(previous.trim(), "Y" | "1") {
        return true;
    }
    match std::fs::write(&path, "1") {
        Ok(()) => {
            info!("{} enabled (was {}), for a direct decoder", path.display(), previous.trim());
            true
        }
        Err(e) => {
            warn!("cannot enable {}: {}", path.display(), e);
            false
        }
    }
}

/// How long the VMM waits for a media helper to answer the vhost-user handshake.
#[cfg(feature = "media")]
const MEDIA_HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(30);

/// Bounds one vhost-user handshake with a helper process.
///
/// **Why a watchdog and not `SO_RCVTIMEO`.** The socket does support a receive timeout, but
/// `vmm_vhost` maps the `EAGAIN` it raises to `Error::SocketRetry`
/// (`third_party/vmm_vhost/src/lib.rs:204-206`), which `Connection::recv_into_bufs_all` retries in
/// a loop (`third_party/vmm_vhost/src/connection.rs:135-138`): a read timeout would spin, not
/// fail. What does end a blocked `recvmsg` is a shutdown of the socket -- it then returns 0 bytes,
/// which `recv_into_bufs` turns into `Error::Disconnect` -- so the watchdog holds a dup of the
/// VMM's end and shuts it down for reading when it gives up. The dup is a second handle on the
/// same socket, so the shutdown reaches the socket the frontend is reading; closing the dup (when
/// the thread ends) shuts nothing down.
#[cfg(feature = "media")]
struct HandshakeWatchdog {
    /// Set by whichever of the two finishes first. The loser leaves the socket alone, so a
    /// handshake that completes in the same instant the watchdog expires is not cut off after the
    /// fact -- and the winner is what [`HandshakeWatchdog::finish`] reports.
    over: Arc<AtomicBool>,
    /// Dropping it wakes the thread at once, so a handshake that answered does not wait out the
    /// timeout.
    done: mpsc::Sender<()>,
    thread: thread::JoinHandle<()>,
}

#[cfg(feature = "media")]
impl HandshakeWatchdog {
    fn arm(vmm_end: &UnixStream, pid: Pid) -> Result<Self> {
        let socket = vmm_end
            .try_clone()
            .context("failed to duplicate the media helper's socket")?;
        let over = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&over);
        let (done, wait) = mpsc::channel::<()>();
        let thread = thread::Builder::new()
            .name("media_handshake".to_string())
            .spawn(move || {
                if !matches!(
                    wait.recv_timeout(MEDIA_HANDSHAKE_TIMEOUT),
                    Err(mpsc::RecvTimeoutError::Timeout)
                ) {
                    return;
                }
                if flag
                    .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
                    .is_ok()
                {
                    warn!(
                        "the media helper (pid {}) has not answered the vhost-user handshake in \
                         {} s; giving up on it",
                        pid,
                        MEDIA_HANDSHAKE_TIMEOUT.as_secs()
                    );
                    let _ = socket.shutdown(Shutdown::Read);
                }
            })
            .context("failed to start the media helper's handshake watchdog")?;
        Ok(Self { over, done, thread })
    }

    /// Claim the outcome and join the thread. `true` means the watchdog got there first, i.e. the
    /// socket was shut down and the handshake is over whatever it returned.
    fn finish(self) -> bool {
        let timed_out = self
            .over
            .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
            .is_err();
        drop(self.done);
        let _ = self.thread.join();
        timed_out
    }
}

/// The error for a media helper whose handshake did not happen, with `waitpid(pid, WNOHANG)`
/// asked what became of the helper itself.
///
/// A helper that refused its parameters -- an unknown `camera_id`, a uid that can see no camera,
/// no NDK, a kind it does not implement -- has already exited by the time the VMM's read fails,
/// and the VMM's own error is then `Connection reset by peer` with nothing to say who reset it
/// (B4 §7.1, defect D15). Its exit status is that missing sentence, and nothing else will ever
/// report it: the child reaper does not run until the VM is built.
#[cfg(feature = "media")]
fn media_handshake_failure(pid: Pid, timed_out: bool) -> String {
    if let Some(how) = media_helper_end(pid) {
        return format!(
            "the media helper (pid {pid}) {how} before the handshake -- read its stderr \
             (the VM log)"
        );
    }
    if timed_out {
        return format!(
            "the media helper (pid {pid}) did not answer the vhost-user handshake within {} s",
            MEDIA_HANDSHAKE_TIMEOUT.as_secs()
        );
    }
    format!(
        "failed to set up the vhost-user frontend for media: the helper (pid {pid}) is still \
         running -- read its stderr (the VM log)"
    )
}

/// How a helper ended, or `None` if it is still running.
#[cfg(feature = "media")]
fn media_helper_end(pid: Pid) -> Option<String> {
    match base::linux::wait_for_pid(pid, libc::WNOHANG) {
        // Still running: slow, or wedged, but not the one that gave up.
        Ok((None, _)) => None,
        Ok((Some(_), status)) => Some(match (status.code(), status.signal()) {
            (Some(code), _) => format!("exited with status {code}"),
            (_, Some(signal)) => format!("was killed by signal {signal}"),
            _ => format!("ended ({status})"),
        }),
        Err(e) => {
            warn!("cannot ask what the media helper (pid {}) did: {}", pid, e);
            None
        }
    }
}

#[cfg(any(target_os = "android", target_os = "linux"))]
#[cfg(feature = "media")]
pub fn create_v4l2_device<P: AsRef<Path>>(
    protection_type: ProtectionType,
    path: P,
) -> DeviceResult {
    use devices::virtio::media::create_virtio_media_v4l2_proxy_device;

    let features = virtio::base_features(protection_type);
    let dev = create_virtio_media_v4l2_proxy_device(features, path)?;

    Ok(VirtioDeviceStub { dev, jail: None })
}

#[cfg(all(feature = "media", feature = "video-decoder"))]
pub fn create_virtio_media_adapter(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    tube: Tube,
    backend: VideoBackendType,
) -> DeviceResult {
    use devices::virtio::media::create_virtio_media_decoder_adapter_device;

    let jail = if let Some(jail_config) = jail_config {
        Some(create_video_device_jail(
            backend,
            jail_config,
            VideoDeviceType::Decoder,
        )?)
    } else {
        None
    };

    let features = virtio::base_features(protection_type);
    // The decoder adapter keeps the upstream shared-memory BAR shape; its backends are not
    // built for Android, where the pool matters.
    let dev = create_virtio_media_decoder_adapter_device(features, tube, backend, None)?;

    Ok(VirtioDeviceStub { dev, jail })
}

impl VirtioDeviceBuilder for &VsockConfig {
    const NAME: &'static str = "vhost_vsock";

    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>> {
        let features = virtio::base_features(protection_type);

        let dev = virtio::vhost::Vsock::new(features, self)
            .context("failed to set up virtual socket device")?;

        Ok(Box::new(dev))
    }

    fn create_vhost_user_device(
        self,
        keep_rds: &mut Vec<RawDescriptor>,
    ) -> anyhow::Result<Box<dyn VhostUserDeviceBuilder>> {
        let vsock_device = VhostUserVsockDevice::new(self.cid, &self.vhost_device)?;

        keep_rds.push(vsock_device.as_raw_descriptor());

        Ok(Box::new(vsock_device))
    }
}

#[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
pub fn create_vhost_scmi_device(
    protected_vm: ProtectionType,
    jail_config: Option<&JailConfig>,
    vhost_scmi_dev_path: PathBuf,
) -> DeviceResult {
    let features = virtio::base_features(protected_vm);

    let dev = virtio::vhost::Scmi::new(&vhost_scmi_dev_path, features)
        .context("failed to set up vhost scmi device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "vhost_scmi_device")?,
    })
}

pub fn create_fs_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    ugid: (Option<u32>, Option<u32>),
    uid_map: &str,
    gid_map: &str,
    supp_gids: &[u32],
    src: &Path,
    tag: &str,
    fs_cfg: virtio::fs::Config,
    device_tube: Tube,
) -> DeviceResult {
    let max_open_files = base::linux::max_open_files()
        .context("failed to get max number of open files")?
        .rlim_max;
    let j = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, "fs_device");
        config.limit_caps = false;
        config.ugid_map = Some((uid_map, gid_map));
        // We want bind mounts from the parent namespaces to propagate into the fs device's
        // namespace.
        config.remount_mode = Some(libc::MS_SLAVE);
        config.run_as = if ugid == (None, None) {
            RunAsUser::Unspecified
        } else {
            RunAsUser::Specified(ugid.0.unwrap_or(0), ugid.1.unwrap_or(0))
        };
        create_sandbox_minijail(src, max_open_files, &config)?
    } else {
        // Sandboxing off still forks and pivot_roots this device (fs and 9p always do), so the
        // identity it runs as is still ours to choose -- and `uid`/`gid` used to be quietly
        // ignored on this path, which made them look like sandbox-only options when what they
        // describe is a real host uid. Honour them here too, so a file server can serve as
        // somebody other than root without dragging in seccomp and user namespaces (neither of
        // which this build has: EMBEDDED_BPFS is empty on Android, b/246968493).
        //
        // minijail_enter() applies these after the pivot_root and in exactly this order --
        // setgroups, then setresgid, then setresuid -- which is the only order that works: each
        // step needs the privilege the next one gives away.
        //
        // Supplementary groups are set only here. The sandboxed path runs inside a user namespace
        // with setgroups denied (`namespace_user_disable_setgroups`), where the setgroups(2) this
        // asks for would fail and take the process down with it.
        let mut jail = create_base_minijail(src, max_open_files)?;
        if !supp_gids.is_empty() {
            jail.set_supplementary_gids(supp_gids);
        }
        // libminijail treats a change to 0 as a caller mistake and aborts the process, so a
        // caller that means "stay root" has to say it by leaving these unset.
        if let Some(gid) = ugid.1.filter(|g| *g != 0) {
            jail.change_gid(gid);
        }
        if let Some(uid) = ugid.0.filter(|u| *u != 0) {
            jail.change_uid(uid);
        }
        jail
    };

    let features = virtio::base_features(protection_type);
    // TODO(chirantan): Use more than one worker once the kernel driver has been fixed to not panic
    // when num_queues > 1.
    let dev = virtio::fs::Fs::new(features, tag, 1, fs_cfg, device_tube)
        .context("failed to create fs device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: Some(j),
    })
}

pub fn create_9p_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    ugid: (Option<u32>, Option<u32>),
    uid_map: &str,
    gid_map: &str,
    src: &Path,
    tag: &str,
    mut p9_cfg: p9::Config,
) -> DeviceResult {
    let max_open_files = base::linux::max_open_files()
        .context("failed to get max number of open files")?
        .rlim_max;
    let (jail, root) = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, "9p_device");
        config.limit_caps = false;
        config.ugid_map = Some((uid_map, gid_map));
        // We want bind mounts from the parent namespaces to propagate into the 9p server's
        // namespace.
        config.remount_mode = Some(libc::MS_SLAVE);
        config.run_as = if ugid == (None, None) {
            RunAsUser::Unspecified
        } else {
            RunAsUser::Specified(ugid.0.unwrap_or(0), ugid.1.unwrap_or(0))
        };
        let jail = create_sandbox_minijail(src, max_open_files, &config)?;

        //  The shared directory becomes the root of the device's file system.
        let root = Path::new("/");
        (Some(jail), root)
    } else {
        // There's no mount namespace so we tell the server to treat the source directory as the
        // root.
        (None, src)
    };

    let features = virtio::base_features(protection_type);
    p9_cfg.root = root.into();
    let dev = virtio::P9::new(features, tag, p9_cfg).context("failed to create 9p device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail,
    })
}

pub fn create_pmem_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    vm: &mut impl Vm,
    resources: &mut SystemAllocator,
    pmem: &PmemOption,
    index: usize,
    pmem_device_tube: Tube,
) -> DeviceResult {
    let (fd, disk_size) = match pmem.vma_size {
        None => {
            let disk_image =
                open_file_or_duplicate(&pmem.path, OpenOptions::new().read(true).write(!pmem.ro))
                    .with_context(|| format!("failed to load disk image {}", pmem.path.display()))?;
            let metadata = std::fs::metadata(&pmem.path).with_context(|| {
                format!("failed to get disk image {} metadata", pmem.path.display())
            })?;
            (disk_image, metadata.len())
        }
        Some(size) => {
            let anon_file =
                create_anonymous_file(&pmem.path, size).context("failed to create anon file")?;
            (anon_file, size)
        }
    };

    // Linux requires pmem region sizes to be 2 MiB aligned. Linux will fill any partial page
    // at the end of an mmap'd file and won't write back beyond the actual file length, but if
    // we just align the size of the file to 2 MiB then access beyond the last page of the
    // mapped file will generate SIGBUS. So use a memory mapping arena that will provide
    // padding up to 2 MiB.
    let alignment = 2 * 1024 * 1024;
    let arena_size = disk_size
        .checked_next_multiple_of(alignment)
        .ok_or_else(|| anyhow!("pmem device image too big"))?;

    let protection = {
        if pmem.ro {
            Protection::read()
        } else {
            Protection::read_write()
        }
    };

    let arena = {
        // Conversion from u64 to usize may fail on 32bit system.
        let arena_size = usize::try_from(arena_size).context("pmem device image too big")?;
        let disk_size = usize::try_from(disk_size).context("pmem device image too big")?;

        let mut arena =
            MemoryMappingArena::new(arena_size).context("failed to reserve pmem memory")?;
        arena
            .add_fd_offset_protection(0, disk_size, &fd, 0, protection)
            .context("failed to reserve pmem memory")?;

        // If the disk is not a multiple of the page size, the OS will fill the remaining part
        // of the page with zeroes. However, the anonymous mapping added below must start on a
        // page boundary, so round up the size before calculating the offset of the anon region.
        let disk_size = round_up_to_page_size(disk_size);

        if arena_size > disk_size {
            // Add an anonymous region with the same protection as the disk mapping if the arena
            // size was aligned.
            arena
                .add_anon_protection(disk_size, arena_size - disk_size, protection)
                .context("failed to reserve pmem padding")?;
        }
        arena
    };

    let mapping_address = GuestAddress(
        resources
            .allocate_mmio(
                arena_size,
                Alloc::PmemDevice(index),
                format!("pmem_disk_image_{}", index),
                AllocOptions::new()
                // Allocate from the bottom up rather than top down to avoid exceeding PHYSMEM_END
                // with kaslr.
                // TODO: b/375506171: Find a proper fix.
                .top_down(false)
                .prefetchable(true)
                // Linux kernel requires pmem namespaces to be 128 MiB aligned.
                // cf. https://github.com/pmem/ndctl/issues/76
                .align(128 * 1024 * 1024), /* 128 MiB */
            )
            .context("failed to allocate memory for pmem device")?,
    );

    let mem_slot = MemSlotConfig::MemSlot {
        idx: vm
            .add_memory_region(
                mapping_address,
                Box::new(arena),
                /* read_only = */ pmem.ro,
                /* log_dirty_pages = */ false,
                MemCacheType::CacheCoherent,
            )
            .context("failed to add pmem device memory")?,
    };

    let dev = virtio::Pmem::new(
        virtio::base_features(protection_type),
        PmemConfig {
            disk_image: Some(fd),
            mapping_address,
            mem_slot,
            mapping_size: arena_size,
            pmem_device_tube,
            swap_interval: pmem.swap_interval,
            mapping_writable: !pmem.ro,
        },
    )
    .context("failed to create pmem device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev) as Box<dyn VirtioDevice>,
        jail: simple_jail(jail_config, "pmem_device")?,
    })
}

pub fn create_pmem_ext2_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    resources: &mut SystemAllocator,
    opts: &PmemExt2Option,
    index: usize,
    vm_memory_client: VmMemoryClient,
    pmem_device_tube: Tube,
    worker_process_pids: &mut BTreeSet<Pid>,
) -> DeviceResult {
    let mapping_size = opts.size as u64;
    let builder = ext2::Builder {
        inodes_per_group: opts.inodes_per_group,
        blocks_per_group: opts.blocks_per_group,
        size: mapping_size as u32,
        ..Default::default()
    };

    let max_open_files = base::linux::max_open_files()
        .context("failed to get max number of open files")?
        .rlim_max;
    let mapping_address = GuestAddress(
        resources
            .allocate_mmio(
                mapping_size,
                Alloc::PmemDevice(index),
                format!("pmem_ext2_image_{}", index),
                AllocOptions::new()
                .top_down(true)
                .prefetchable(true)
                // 2MB alignment for DAX
                // cf. https://docs.pmem.io/persistent-memory/getting-started-guide/creating-development-environments/linux-environments/advanced-topics/i-o-alignment-considerations#verifying-io-alignment
                .align(2 * 1024 * 1024),
            )
            .context("failed to allocate memory for pmem device")?,
    );

    let (mkfs_tube, mkfs_device_tube) = Tube::pair().context("failed to create tube")?;

    let ext2_proc_pid = crate::crosvm::sys::linux::ext2::launch(
        mapping_address,
        vm_memory_client,
        mkfs_tube,
        &opts.path,
        &opts.ugid,
        (&opts.uid_map, &opts.gid_map),
        builder,
        jail_config,
    )
    .context("failed to spawn mkfs process")?;

    worker_process_pids.insert(ext2_proc_pid);

    let dev = virtio::Pmem::new(
        virtio::base_features(protection_type),
        PmemConfig {
            disk_image: None,
            mapping_address,
            mem_slot: MemSlotConfig::LazyInit {
                tube: mkfs_device_tube,
            },
            mapping_size,
            pmem_device_tube,
            swap_interval: None,
            mapping_writable: false,
        },
    )
    .context("failed to create pmem device")?;

    let j = if let Some(jail_config) = jail_config {
        let mut config = SandboxConfig::new(jail_config, "pmem_device");
        config.limit_caps = false;
        create_sandbox_minijail(&opts.path, max_open_files, &config)?
    } else {
        create_base_minijail(&opts.path, max_open_files)?
    };
    Ok(VirtioDeviceStub {
        dev: Box::new(dev) as Box<dyn VirtioDevice>,
        jail: Some(j),
    })
}

pub fn create_anonymous_file<P: AsRef<Path>>(path: P, size: u64) -> Result<File> {
    let file_name = path
        .as_ref()
        .to_str()
        .ok_or_else(|| Error::new(libc::EINVAL))?;
    let mut shm = SharedMemory::new(file_name, size)?;
    let mut seals = MemfdSeals::new();

    seals.set_shrink_seal();
    seals.set_grow_seal();
    seals.set_seal_seal();
    shm.add_seals(seals)?;

    Ok(shm.descriptor.into())
}

pub fn create_iommu_device(
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
    iova_max_addr: u64,
    endpoints: BTreeMap<u32, Arc<Mutex<Box<dyn MemoryMapperTrait>>>>,
    hp_endpoints_ranges: Vec<RangeInclusive<u32>>,
    translate_response_senders: Option<BTreeMap<u32, Tube>>,
    translate_request_rx: Option<Tube>,
    iommu_device_tube: Tube,
) -> DeviceResult {
    let dev = virtio::Iommu::new(
        virtio::base_features(protection_type),
        endpoints,
        iova_max_addr,
        hp_endpoints_ranges,
        translate_response_senders,
        translate_request_rx,
        Some(iommu_device_tube),
    )
    .context("failed to create IOMMU device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "iommu_device")?,
    })
}

fn add_bind_mounts(param: &SerialParameters, jail: &mut Minijail) -> Result<(), minijail::Error> {
    if let Some(path) = &param.path {
        if let SerialType::SystemSerialType = param.type_ {
            if let Some(parent) = path.as_path().parent() {
                if parent.exists() {
                    info!("Bind mounting dir {}", parent.display());
                    jail.mount_bind(parent, parent, true)?;
                }
            }
        }
    }
    Ok(())
}

/// For creating console virtio devices.
impl VirtioDeviceBuilder for &SerialParameters {
    const NAME: &'static str = "serial";

    fn create_virtio_device(
        self,
        protection_type: ProtectionType,
    ) -> anyhow::Result<Box<dyn VirtioDevice>> {
        let mut keep_rds = Vec::new();
        let evt = Event::new().context("failed to create event")?;

        Ok(Box::new(
            self.create_serial_device::<Console>(protection_type, &evt, &mut keep_rds)
                .context("failed to create console device")?,
        ))
    }

    fn create_vhost_user_device(
        self,
        keep_rds: &mut Vec<RawDescriptor>,
    ) -> anyhow::Result<Box<dyn VhostUserDeviceBuilder>> {
        Ok(Box::new(virtio::vhost::user::create_vu_console_device(
            self, keep_rds,
        )?))
    }

    fn create_jail(
        &self,
        jail_config: Option<&JailConfig>,
        virtio_transport: VirtioDeviceType,
    ) -> anyhow::Result<Option<Minijail>> {
        if let Some(jail_config) = jail_config {
            let policy = virtio_transport.seccomp_policy_file("serial");
            let mut config = SandboxConfig::new(jail_config, &policy);
            config.bind_mounts = true;
            let mut jail =
                create_sandbox_minijail(&jail_config.pivot_root, MAX_OPEN_FILES_DEFAULT, &config)?;
            add_bind_mounts(self, &mut jail)
                .context("failed to add bind mounts for console device")?;
            Ok(Some(jail))
        } else {
            Ok(None)
        }
    }
}

#[cfg(feature = "audio")]
pub fn create_sound_device(
    path: &Path,
    protection_type: ProtectionType,
    jail_config: Option<&JailConfig>,
) -> DeviceResult {
    let dev = virtio::new_sound(path, virtio::base_features(protection_type))
        .context("failed to create sound device")?;

    Ok(VirtioDeviceStub {
        dev: Box::new(dev),
        jail: simple_jail(jail_config, "vios_audio_device")?,
    })
}

#[allow(clippy::large_enum_variant)]
pub enum VfioDeviceVariant {
    Pci(VfioPciDevice),
    Platform(VfioPlatformDevice),
}

pub fn create_vfio_device(
    jail_config: Option<&JailConfig>,
    vm: &impl Vm,
    resources: &mut SystemAllocator,
    add_control_tube: &mut impl FnMut(AnyControlTube),
    vfio_path: &Path,
    hotplug: bool,
    hotplug_bus: Option<u8>,
    guest_address: Option<PciAddress>,
    coiommu_endpoints: Option<&mut Vec<u16>>,
    iommu_dev: IommuDevType,
    dt_symbol: Option<String>,
    vfio_container_manager: &mut VfioContainerManager,
) -> DeviceResult<(VfioDeviceVariant, Option<Minijail>, Option<VfioWrapper>)> {
    let vfio_container = vfio_container_manager
        .get_container(iommu_dev, Some(vfio_path))
        .context("failed to get vfio container")?;

    let (vfio_host_tube_mem, vfio_device_tube_mem) =
        Tube::pair().context("failed to create tube")?;
    add_control_tube(
        VmMemoryTube {
            tube: vfio_host_tube_mem,
            expose_with_viommu: false,
        }
        .into(),
    );

    let (vfio_host_tube_vm, vfio_device_tube_vm) = Tube::pair().context("failed to create tube")?;
    add_control_tube(TaggedControlTube::Vm(vfio_host_tube_vm).into());

    let vfio_device =
        VfioDevice::new_passthrough(&vfio_path, vm, vfio_container.clone(), iommu_dev, dt_symbol)
            .context("failed to create vfio device")?;

    match vfio_device.device_type() {
        VfioDeviceType::Pci => {
            let (vfio_host_tube_msi, vfio_device_tube_msi) =
                Tube::pair().context("failed to create tube")?;
            add_control_tube(AnyControlTube::IrqTube(vfio_host_tube_msi));

            let (vfio_host_tube_msix, vfio_device_tube_msix) =
                Tube::pair().context("failed to create tube")?;
            add_control_tube(AnyControlTube::IrqTube(vfio_host_tube_msix));

            let mut vfio_pci_device = VfioPciDevice::new(
                vfio_path,
                vfio_device,
                hotplug,
                hotplug_bus,
                guest_address,
                vfio_device_tube_msi,
                vfio_device_tube_msix,
                VmMemoryClient::new(vfio_device_tube_mem),
                vfio_device_tube_vm,
            )?;
            // early reservation for pass-through PCI devices.
            let endpoint_addr = vfio_pci_device
                .allocate_address(resources)
                .context("failed to allocate resources early for vfio pci dev")?;

            let viommu_mapper = match iommu_dev {
                IommuDevType::NoIommu | IommuDevType::PkvmPviommu => None,
                IommuDevType::VirtioIommu => {
                    Some(VfioWrapper::new(vfio_container, vm.get_memory().clone()))
                }
                IommuDevType::CoIommu => {
                    if let Some(endpoints) = coiommu_endpoints {
                        endpoints.push(endpoint_addr.to_u32() as u16);
                    } else {
                        bail!("Missed coiommu_endpoints vector to store the endpoint addr");
                    }
                    None
                }
            };

            if hotplug {
                Ok((VfioDeviceVariant::Pci(vfio_pci_device), None, viommu_mapper))
            } else {
                Ok((
                    VfioDeviceVariant::Pci(vfio_pci_device),
                    simple_jail(jail_config, "vfio_device")?,
                    viommu_mapper,
                ))
            }
        }
        VfioDeviceType::Platform => {
            if guest_address.is_some() {
                bail!("guest-address is not supported for VFIO platform devices");
            }

            if hotplug {
                bail!("hotplug is not supported for VFIO platform devices");
            }

            let vfio_plat_dev =
                VfioPlatformDevice::new(vfio_device, VmMemoryClient::new(vfio_device_tube_mem));

            Ok((
                VfioDeviceVariant::Platform(vfio_plat_dev),
                simple_jail(jail_config, "vfio_platform_device")?,
                None,
            ))
        }
    }
}

/// Setup for devices with virtio-iommu
pub fn setup_virtio_access_platform(
    resources: &mut SystemAllocator,
    iommu_attached_endpoints: &mut BTreeMap<u32, Arc<Mutex<Box<dyn MemoryMapperTrait>>>>,
    devices: &mut [(Box<dyn BusDeviceObj>, Option<Minijail>)],
) -> DeviceResult<(Option<BTreeMap<u32, Tube>>, Option<Tube>)> {
    let mut translate_response_senders: Option<
        BTreeMap<
            u32, // endpoint id
            Tube,
        >,
    > = None;
    let mut tube_pair: Option<(Tube, Tube)> = None;

    for dev in devices.iter_mut() {
        if let Some(pci_dev) = dev.0.as_pci_device_mut() {
            if pci_dev.supports_iommu() {
                let endpoint_id = pci_dev
                    .allocate_address(resources)
                    .context("failed to allocate resources for pci dev")?
                    .to_u32();
                let mapper: Arc<Mutex<Box<dyn MemoryMapperTrait>>> =
                    Arc::new(Mutex::new(Box::new(BasicMemoryMapper::new(u64::MAX))));
                let (request_tx, _request_rx) =
                    tube_pair.get_or_insert_with(|| Tube::pair().unwrap());
                let CreateIpcMapperRet {
                    mapper: ipc_mapper,
                    response_tx,
                } = create_ipc_mapper(
                    endpoint_id,
                    #[allow(deprecated)]
                    request_tx.try_clone()?,
                );
                translate_response_senders
                    .get_or_insert_with(BTreeMap::new)
                    .insert(endpoint_id, response_tx);
                iommu_attached_endpoints.insert(endpoint_id, mapper);
                pci_dev.set_iommu(ipc_mapper)?;
            }
        }
    }

    Ok((
        translate_response_senders,
        tube_pair.map(|(_request_tx, request_rx)| request_rx),
    ))
}
