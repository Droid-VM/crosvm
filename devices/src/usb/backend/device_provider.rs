// Copyright 2023 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

use std::collections::HashMap;
use std::fs::File;
use std::mem;
use std::sync::Arc;
use std::time::Duration;

use anyhow::Context;
use base::error;
use base::info;
use base::AsRawDescriptor;
use base::EventType;
use base::RawDescriptor;
use base::Tube;
use disk::DiskFile;
use sync::Mutex;
use vm_control::UsbControlAttachedDevice;
use vm_control::UsbControlCommand;
use vm_control::UsbControlResult;
use vm_control::USB_CONTROL_MAX_PORTS;

use crate::usb::backend::device::BackendDevice;
use crate::usb::backend::device::BackendDeviceType;
use crate::usb::backend::device::DeviceState;
use crate::usb::backend::error::Error;
use crate::usb::backend::error::Result;
use crate::usb::backend::fido_backend::fido_provider::attach_security_key;
use crate::usb::backend::hid_backend::hid_device::HidInputDevice;
use crate::usb::backend::hid_backend::HidSource;
use crate::usb::backend::host_backend::host_backend_device_provider::attach_host_backend_device;
use crate::usb::backend::storage_backend::storage_device::StorageDevice;
use crate::usb::backend::storage_backend::MAX_DRIVES;
use crate::usb::backend::utils::UsbUtilEventHandler;
use crate::usb::backend::uvc_backend;
use crate::usb::xhci::usb_hub::UsbHub;
use crate::usb::xhci::xhci_backend_device::XhciBackendDevice;
use crate::usb::xhci::xhci_backend_device_provider::XhciBackendDeviceProvider;
use crate::utils::AsyncJobQueue;
use crate::utils::EventHandler;
use crate::utils::EventLoop;
use crate::utils::FailHandle;

const SOCKET_TIMEOUT_MS: u64 = 2000;

/// Device provider is an xhci backend device provider that provides generic semantics to handle
/// various types of backend devices and connects them to the xhci layer.
pub enum DeviceProvider {
    // The provider is created but not yet started.
    Created {
        control_tube: Mutex<Tube>,
        // What the emulated keyboard and mouse is fed from; there is none without.
        input_sources: Mutex<Vec<HidSource>>,
        // The images in the emulated optical drives; there is no drive without.
        discs: Mutex<Vec<Box<dyn DiskFile>>>,
    },
    // The provider is started on an event loop.
    Started { inner: Arc<ProviderInner> },
    // The provider has failed.
    Failed,
}

impl DeviceProvider {
    pub fn new() -> Result<(Tube, DeviceProvider)> {
        let (child_tube, control_tube) = Tube::pair().map_err(Error::CreateControlTube)?;
        control_tube
            .set_send_timeout(Some(Duration::from_millis(SOCKET_TIMEOUT_MS)))
            .map_err(Error::SetupControlTube)?;
        control_tube
            .set_recv_timeout(Some(Duration::from_millis(SOCKET_TIMEOUT_MS)))
            .map_err(Error::SetupControlTube)?;

        let provider = DeviceProvider::Created {
            control_tube: Mutex::new(child_tube),
            input_sources: Mutex::new(Vec::new()),
            discs: Mutex::new(Vec::new()),
        };
        Ok((control_tube, provider))
    }

    /// Gives the controller an emulated keyboard and mouse from the start -- one device for all of
    /// `sources`, on the first port -- or none, when there are no sources. Only before the
    /// provider starts.
    pub fn set_input_sources(&mut self, sources: Vec<HidSource>) -> Result<()> {
        match self {
            DeviceProvider::Created { input_sources, .. } => {
                *input_sources.lock() = sources;
                Ok(())
            }
            _ => Err(Error::BadBackendProviderState),
        }
    }

    /// Gives the controller an emulated USB storage device from the start, with an optical drive
    /// for each of `images`: one device, on one port. Only before the provider starts.
    pub fn set_discs(&mut self, images: Vec<Box<dyn DiskFile>>) -> Result<()> {
        if images.len() > MAX_DRIVES {
            return Err(Error::TooManyDiscs(images.len()));
        }
        match self {
            DeviceProvider::Created { discs, .. } => {
                *discs.lock() = images;
                Ok(())
            }
            _ => Err(Error::BadBackendProviderState),
        }
    }

    fn start_helper(
        &mut self,
        fail_handle: Arc<dyn FailHandle>,
        event_loop: Arc<EventLoop>,
        hub: Arc<UsbHub>,
    ) -> Result<()> {
        match mem::replace(self, DeviceProvider::Failed) {
            DeviceProvider::Created {
                control_tube,
                input_sources,
                discs,
            } => {
                let job_queue =
                    AsyncJobQueue::init(&event_loop).map_err(Error::StartAsyncJobQueue)?;
                let inner = Arc::new(ProviderInner::new(
                    fail_handle,
                    job_queue,
                    event_loop.clone(),
                    control_tube,
                    hub,
                ));
                let handler: Arc<dyn EventHandler> = inner.clone();
                event_loop
                    .add_event(
                        &*inner.control_tube.lock(),
                        EventType::Read,
                        Arc::downgrade(&handler),
                    )
                    .map_err(Error::AddToEventLoop)?;
                let input_sources = input_sources.into_inner();
                if !input_sources.is_empty() {
                    inner.attach_input_device(input_sources)?;
                }
                let discs = discs.into_inner();
                if !discs.is_empty() {
                    inner.attach_storage_device(discs)?;
                }
                // The virtual camera is part of the board rather than a user
                // attachable device: attach it before the guest boots.
                if let Err(e) = inner.attach_virtual_camera() {
                    error!("failed to attach the virtual UVC camera: {}", e);
                }
                #[cfg(target_os = "android")]
                if std::env::var_os("DROIDVM_HID_SENSOR").as_deref() == Some(std::ffi::OsStr::new("1")) {
                    inner.attach_accelerometer();
                }
                *self = DeviceProvider::Started { inner };
                Ok(())
            }
            DeviceProvider::Started { .. } => {
                error!("Usb device provider has already started");
                Err(Error::BadBackendProviderState)
            }
            DeviceProvider::Failed => {
                error!("Usb device provider has already failed");
                Err(Error::BadBackendProviderState)
            }
        }
    }
}

impl XhciBackendDeviceProvider for DeviceProvider {
    fn start(
        &mut self,
        fail_handle: Arc<dyn FailHandle>,
        event_loop: Arc<EventLoop>,
        hub: Arc<UsbHub>,
    ) -> Result<()> {
        self.start_helper(fail_handle, event_loop, hub)
    }

    fn keep_rds(&self) -> Vec<RawDescriptor> {
        match self {
            DeviceProvider::Created {
                control_tube,
                input_sources,
                discs,
            } => {
                let mut rds = vec![control_tube.lock().as_raw_descriptor()];
                rds.extend(
                    input_sources
                        .lock()
                        .iter()
                        .map(|source| source.channel.as_raw_descriptor()),
                );
                rds.extend(discs.lock().iter().flat_map(|d| d.as_raw_descriptors()));
                rds
            }
            _ => {
                error!("Trying to get keepfds when DeviceProvider is not in created state");
                vec![]
            }
        }
    }
}

/// ProviderInner listens to control socket.
pub struct ProviderInner {
    fail_handle: Arc<dyn FailHandle>,
    job_queue: Arc<AsyncJobQueue>,
    event_loop: Arc<EventLoop>,
    control_tube: Mutex<Tube>,
    usb_hub: Arc<UsbHub>,

    // Map of USB hub port number to per-device context.
    devices: Mutex<HashMap<u8, DeviceContext>>,
}

struct DeviceContext {
    event_handler: Arc<dyn EventHandler>,
    device: Arc<Mutex<dyn BackendDevice>>,
}

impl ProviderInner {
    fn new(
        fail_handle: Arc<dyn FailHandle>,
        job_queue: Arc<AsyncJobQueue>,
        event_loop: Arc<EventLoop>,
        control_tube: Mutex<Tube>,
        usb_hub: Arc<UsbHub>,
    ) -> ProviderInner {
        ProviderInner {
            fail_handle,
            job_queue,
            event_loop,
            control_tube,
            usb_hub,
            devices: Mutex::new(HashMap::new()),
        }
    }

    /// Attaches one built in virtual UVC camera per requested host camera.
    fn attach_virtual_camera(&self) -> Result<()> {
        let cameras = uvc_camera_index_list();
        let slots = cameras.len().min(uvc_backend::camera::CAMERA_SLOTS);
        for (slot, camera_id) in cameras.into_iter().take(slots).enumerate() {
            let camera = uvc_backend::uvc_device::attach_virtual_camera(
                DeviceState::new(self.fail_handle.clone(), self.job_queue.clone()),
                self.event_loop.clone(),
                slot,
                camera_id.clone(),
            )?;
            match self.usb_hub.connect_backend(camera) {
                Ok(port) => info!(
                    "usb: virtual UVC camera {slot} (host camera {camera_id}) on port {port}"
                ),
                Err(e) => error!("failed to connect the virtual UVC camera {slot}: {e}"),
            }
        }
        Ok(())
    }

    #[cfg(target_os = "android")]
    fn attach_accelerometer(&self) {
        use crate::usb::backend::device::BackendDeviceType;
        use crate::usb::backend::hid_sensor::HidSensor;

        let state = DeviceState::new(self.fail_handle.clone(), self.job_queue.clone());
        match HidSensor::new(state) {
            Ok(sensor) => {
                let device = Arc::new(Mutex::new(BackendDeviceType::HidSensor(sensor)));
                match self.usb_hub.connect_backend(device) {
                    Ok(port) => info!("usb: virtual HID accelerometer on port {port}"),
                    Err(error) => base::warn!("usb: could not attach HID accelerometer: {error}"),
                }
            }
            Err(error) => base::warn!("usb: Android accelerometer unavailable: {error}"),
        }
    }

    fn handle_attach_device(&self, usb_file: File) -> UsbControlResult {
        let (host_device, event_handler) = match attach_host_backend_device(
            usb_file,
            DeviceState::new(self.fail_handle.clone(), self.job_queue.clone()),
        ) {
            Ok((host_device, event_handler)) => (host_device, event_handler),
            Err(e) => {
                error!("could not construct USB device from the given file: {}", e);
                return UsbControlResult::NoSuchDevice;
            }
        };

        if let Err(e) = self.event_loop.add_event(
            &*host_device.lock(),
            EventType::ReadWrite,
            Arc::downgrade(&event_handler),
        ) {
            error!("failed to add USB device to event handler: {}", e);
            return UsbControlResult::FailedToOpenDevice;
        }

        // Resetting the device is used to make sure it is in a known state, but it may
        // still function if the reset fails.
        if let Err(e) = host_device.lock().reset() {
            error!("failed to reset device after attach: {:?}", e);
        }

        let device_ctx = DeviceContext {
            event_handler,
            device: host_device.clone(),
        };

        let port = self.usb_hub.connect_backend(host_device);
        match port {
            Ok(port) => {
                self.devices.lock().insert(port, device_ctx);
                UsbControlResult::Ok { port }
            }
            Err(e) => {
                error!("failed to connect device to hub: {}", e);
                UsbControlResult::NoAvailablePort
            }
        }
    }

    fn handle_detach_device(&self, port: u8) -> UsbControlResult {
        match self.usb_hub.disconnect_port(port) {
            Ok(()) => {
                if let Some(device_ctx) = self.devices.lock().remove(&port) {
                    let _ = device_ctx.event_handler.on_event();

                    if let Err(e) = device_ctx
                        .device
                        .lock()
                        .detach_event_handler(&self.event_loop)
                    {
                        error!(
                            "failed to remove poll change handler from event loop: {}",
                            e
                        );
                    }
                }
                UsbControlResult::Ok { port }
            }
            Err(e) => {
                error!("failed to disconnect device from port {}: {}", port, e);
                UsbControlResult::NoSuchDevice
            }
        }
    }

    fn handle_attach_security_key(&self, hidraw: File) -> UsbControlResult {
        let (fido_device, event_handler) = match attach_security_key(
            hidraw,
            self.event_loop.clone(),
            DeviceState::new(self.fail_handle.clone(), self.job_queue.clone()),
        ) {
            Ok((fido_device, event_handler)) => (fido_device, event_handler),
            Err(e) => {
                error!(
                    "could not create a virtual fido device from the given file: {}",
                    e
                );
                return UsbControlResult::NoSuchDevice;
            }
        };

        if let Err(e) = self.event_loop.add_event(
            &*fido_device.lock(),
            EventType::Read,
            Arc::downgrade(&event_handler),
        ) {
            error!("failed to add fido device to event handler: {}", e);
            return UsbControlResult::FailedToOpenDevice;
        }

        let device_ctx = DeviceContext {
            event_handler,
            device: fido_device.clone(),
        };

        // Reset the device to make sure it's in a usable state.
        // Resetting it also stops polling on the FD, since we only poll when there is an active
        // transaction.
        if let Err(e) = fido_device.lock().reset() {
            error!("failed to reset fido device after attach: {:?}", e);
        }

        let port = self.usb_hub.connect_backend(fido_device);
        match port {
            Ok(port) => {
                self.devices.lock().insert(port, device_ctx);
                UsbControlResult::Ok { port }
            }
            Err(e) => {
                error!("failed to connect device to hub: {}", e);
                UsbControlResult::NoAvailablePort
            }
        }
    }

    /// Plugs in the emulated keyboard and mouse. Unlike the others it is not asked for over the
    /// control socket: it is part of the VM.
    fn attach_input_device(&self, sources: Vec<HidSource>) -> Result<()> {
        let device = HidInputDevice::new(
            sources,
            DeviceState::new(self.fail_handle.clone(), self.job_queue.clone()),
            &self.event_loop,
        )?;
        self.attach_emulated_device(BackendDeviceType::HidDevice(device));
        Ok(())
    }

    /// Plugs in the emulated optical drives, part of the VM as well.
    fn attach_storage_device(&self, discs: Vec<Box<dyn DiskFile>>) -> Result<()> {
        let state = DeviceState::new(self.fail_handle.clone(), self.job_queue.clone());
        let device = StorageDevice::new(discs, state).map_err(Error::CreateStorageDevice)?;
        self.attach_emulated_device(BackendDeviceType::StorageDevice(device));
        Ok(())
    }

    fn attach_emulated_device(&self, device: BackendDeviceType) {
        let device = Arc::new(Mutex::new(device));
        let device_ctx = DeviceContext {
            event_handler: Arc::new(UsbUtilEventHandler {
                device: device.clone(),
            }),
            device: device.clone(),
        };
        match self.usb_hub.connect_backend(device) {
            Ok(port) => {
                self.devices.lock().insert(port, device_ctx);
            }
            Err(e) => error!("failed to connect an emulated device to the hub: {}", e),
        }
    }

    fn handle_list_devices(&self, ports: [u8; USB_CONTROL_MAX_PORTS]) -> UsbControlResult {
        let mut devices: [UsbControlAttachedDevice; USB_CONTROL_MAX_PORTS] = Default::default();
        for (result_index, &port_id) in ports.iter().enumerate() {
            match self.usb_hub.get_port(port_id).and_then(|p| {
                p.backend_device()
                    .as_ref()
                    .map(|d| d.lock())
                    .map(|d| (d.get_vid(), d.get_pid()))
            }) {
                Some((vendor_id, product_id)) => {
                    devices[result_index] = UsbControlAttachedDevice {
                        port: port_id,
                        vendor_id,
                        product_id,
                    }
                }
                None => continue,
            }
        }
        UsbControlResult::Devices(devices)
    }

    fn on_event_helper(&self) -> Result<()> {
        let tube = self.control_tube.lock();
        let cmd = tube.recv().map_err(Error::ReadControlTube)?;
        let result = match cmd {
            UsbControlCommand::AttachDevice { file } => self.handle_attach_device(file),
            UsbControlCommand::AttachSecurityKey { file } => self.handle_attach_security_key(file),
            UsbControlCommand::DetachDevice { port } => self.handle_detach_device(port),
            UsbControlCommand::ListDevice { ports } => self.handle_list_devices(ports),
        };
        tube.send(&result).map_err(Error::WriteControlTube)?;
        Ok(())
    }
}

/// Cameras requested on the command line, one per `--uvc-camera`. Written once
/// before the VM starts. Empty unless `--uvc-camera` is explicitly supplied.
static UVC_CAMERAS: std::sync::OnceLock<Vec<String>> = std::sync::OnceLock::new();

/// Records the cameras the VM asked for.
pub fn set_uvc_cameras(cameras: Vec<String>) {
    let _ = UVC_CAMERAS.set(cameras);
}

/// Host camera indexes to expose, strictly opt-in via `--uvc-camera`.
fn uvc_camera_index_list() -> Vec<String> {
    UVC_CAMERAS.get().cloned().unwrap_or_default()
}

impl EventHandler for ProviderInner {
    fn on_event(&self) -> anyhow::Result<()> {
        self.on_event_helper()
            .context("host backend device provider failed")
    }
}
