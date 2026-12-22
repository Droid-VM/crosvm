// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

use std::cmp;
use std::collections::VecDeque;
use std::io;
use std::mem;
use std::sync::Arc;
use std::sync::RwLock;

use anyhow::bail;
use base::info;
use base::warn;
use base::AsRawDescriptor;
use base::EventType;
use base::RawDescriptor;
use base::INVALID_DESCRIPTOR;
use linux_input_sys::constants::*;
use linux_input_sys::virtio_input_event;
use linux_input_sys::InputEventDecoder;
use sync::Mutex;
use usb_util::parse_usbfs_descriptors;
use usb_util::ConfigDescriptorTree;
use usb_util::ControlRequestDataPhaseTransferDirection;
use usb_util::ControlRequestRecipient;
use usb_util::ControlRequestType;
use usb_util::DescriptorType;
use usb_util::DeviceDescriptorTree;
use usb_util::DeviceSpeed;
use usb_util::EndpointDirection;
use usb_util::EndpointType;
use usb_util::Error as UsbUtilError;
use usb_util::StandardControlRequest;
use usb_util::TransferBuffer;
use usb_util::TransferStatus;
use usb_util::UsbRequestSetup;
use zerocopy::FromBytes;
use zerocopy::IntoBytes;

use super::descriptors;
use super::descriptors::KEYBOARD_INTERFACE;
use super::descriptors::NUM_INTERFACES;
use super::hid_input::HidInput;
use super::transfer::HidTransfer;
use super::transfer::HidTransferHandle;
use super::transfer::PendingTransfer;
use super::HidChannel;
use super::HidSource;
use super::HidSourceKind;
use crate::usb::backend::device::BackendDevice;
use crate::usb::backend::device::DeviceState;
use crate::usb::backend::endpoint::ControlEndpointState;
use crate::usb::backend::endpoint::UsbEndpoint;
use crate::usb::backend::error::Error;
use crate::usb::backend::error::Result;
use crate::usb::backend::transfer::BackendTransferHandle;
use crate::usb::backend::transfer::BackendTransferType;
use crate::usb::backend::transfer::ControlTransferState;
use crate::usb::xhci::xhci_backend_device::BackendType;
use crate::usb::xhci::xhci_backend_device::UsbDeviceAddress;
use crate::usb::xhci::xhci_backend_device::XhciBackendDevice;
use crate::utils::AsyncJobQueue;
use crate::utils::EventHandler;
use crate::utils::EventLoop;

// HID 1.11, 7.2: the class requests.
const HID_GET_REPORT: u8 = 0x01;
const HID_GET_IDLE: u8 = 0x02;
const HID_GET_PROTOCOL: u8 = 0x03;
const HID_SET_REPORT: u8 = 0x09;
const HID_SET_IDLE: u8 = 0x0a;
const HID_SET_PROTOCOL: u8 = 0x0b;
const HID_REPORT_TYPE_INPUT: u8 = 1;
const HID_REPORT_TYPE_OUTPUT: u8 = 2;
const HID_PROTOCOL_REPORT: u8 = 1;

struct Source {
    channel: Box<dyn HidChannel>,
    /// The start of an event whose rest has not arrived yet.
    partial: Vec<u8>,
}

struct Inner {
    input: HidInput,
    kinds: Vec<HidSourceKind>,
    /// None once the other end has gone.
    sources: Vec<Option<Source>>,
    /// The guest's IN transfers, waiting for something to report.
    pending: [VecDeque<PendingTransfer>; NUM_INTERFACES],
    configuration: u8,
    idle: [u8; NUM_INTERFACES],
    protocol: u8,
}

impl Inner {
    /// Reads all there is from source `index`; false when it has ended.
    fn read_source(&mut self, index: usize) -> bool {
        let Some(source) = &mut self.sources[index] else {
            return false;
        };
        let mut buffer = [0u8; 64 * virtio_input_event::SIZE];
        let open = loop {
            let start = source.partial.len();
            buffer[..start].copy_from_slice(&source.partial);
            let end = match source.channel.read(&mut buffer[start..]) {
                Ok(0) => break false,
                Ok(n) => start + n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break true,
                Err(e) => {
                    warn!("usb input: cannot read source {}: {}", index, e);
                    break false;
                }
            };
            let events = buffer[..end].chunks_exact(virtio_input_event::SIZE);
            source.partial = events.remainder().to_vec();
            for event in events {
                self.input
                    .handle_event(index, &virtio_input_event::decode(event));
            }
        };
        if !open {
            info!("usb input: {:?} source {} ended", self.kinds[index], index);
            self.sources[index] = None;
            self.input.release(index);
        }
        open
    }

    /// Pairs waiting transfers with reports, for the caller to complete without this lock.
    fn take_answered(&mut self) -> Vec<HidTransfer> {
        let mut answered = Vec::new();
        for (interface, pending) in self.pending.iter_mut().enumerate() {
            while self.input.has_report(interface) {
                let Some(transfer) = pending.pop_front() else {
                    break;
                };
                // None: cancelled while it waited.
                let Some(mut transfer) = transfer.lock().take() else {
                    continue;
                };
                if let Some(report) = self.input.next_report(interface) {
                    if let TransferBuffer::Vector(buffer) = &mut transfer.buffer {
                        let len = cmp::min(buffer.len(), report.len());
                        buffer[..len].copy_from_slice(&report[..len]);
                        transfer.actual_length = len;
                    }
                }
                answered.push(transfer);
            }
        }
        answered
    }

    /// The guest's lamps, to every keyboard: each shows the state of the one the guest sees.
    fn set_lamps(&mut self, lamps: u8) {
        let mut events = Vec::new();
        for (bit, code) in [LED_NUML, LED_CAPSL, LED_SCROLLL].into_iter().enumerate() {
            let event = virtio_input_event {
                type_: EV_LED.into(),
                code: code.into(),
                value: i32::from(lamps >> bit & 1).into(),
            };
            events.extend_from_slice(event.as_bytes());
        }
        events.extend_from_slice(virtio_input_event::syn().as_bytes());
        for (kind, source) in self.kinds.iter().zip(&mut self.sources) {
            if let (HidSourceKind::Keyboard, Some(source)) = (kind, source) {
                if let Err(e) = source.channel.write_all(&events) {
                    warn!("usb input: cannot send the lamps to a keyboard: {}", e);
                }
            }
        }
    }

    /// Answers a control request: the data stage's bytes, or None to stall.
    fn handle_control(&mut self, setup: &UsbRequestSetup, data: &[u8]) -> Option<Vec<u8>> {
        let [value_low, value_high] = { setup.value }.to_le_bytes();
        let interface = setup.index as u8 as usize;
        let to_interface = setup.get_recipient() == ControlRequestRecipient::Interface;
        if to_interface && interface >= NUM_INTERFACES {
            return None;
        }
        match (setup.get_type(), to_interface) {
            (ControlRequestType::Standard, _) => match setup.get_standard_request()? {
                // Bus powered, no remote wakeup, no endpoint halted.
                StandardControlRequest::GetStatus => Some(vec![0, 0]),
                StandardControlRequest::GetConfiguration => Some(vec![self.configuration]),
                StandardControlRequest::GetInterface => Some(vec![0]),
                StandardControlRequest::GetDescriptor => match (to_interface, value_high) {
                    // The configuration descriptor is `intercepted_control_transfer`'s.
                    (false, ty) if ty == DescriptorType::Device as u8 => {
                        Some(descriptors::DEVICE_DESCRIPTOR.to_vec())
                    }
                    (false, descriptors::DESCRIPTOR_TYPE_STRING) => {
                        descriptors::string_descriptor(value_low)
                    }
                    (true, descriptors::DESCRIPTOR_TYPE_HID) => {
                        Some(descriptors::hid_descriptor(interface).to_vec())
                    }
                    (true, descriptors::DESCRIPTOR_TYPE_REPORT) => {
                        Some(descriptors::report_descriptor(interface).to_vec())
                    }
                    // The device qualifier among them: this device has no other speed.
                    _ => None,
                },
                _ => None,
            },
            (ControlRequestType::Class, true) => match setup.request {
                HID_GET_REPORT if value_high == HID_REPORT_TYPE_INPUT => {
                    self.input.current_report(interface, value_low)
                }
                HID_SET_REPORT
                    if value_high == HID_REPORT_TYPE_OUTPUT && interface == KEYBOARD_INTERFACE =>
                {
                    self.set_lamps(*data.first()?);
                    Some(vec![])
                }
                // Held keys are not reported again at the idle rate; guests set it to never.
                HID_GET_IDLE => Some(vec![self.idle[interface]]),
                HID_SET_IDLE => {
                    self.idle[interface] = value_high;
                    Some(vec![])
                }
                // The boot protocol's report is the keyboard's only one, so there is nothing to
                // switch.
                HID_GET_PROTOCOL if interface == KEYBOARD_INTERFACE => Some(vec![self.protocol]),
                HID_SET_PROTOCOL if interface == KEYBOARD_INTERFACE => {
                    self.protocol = value_low;
                    Some(vec![])
                }
                _ => None,
            },
            _ => None,
        }
    }

    fn set_configuration(&mut self, configuration: u8) {
        self.configuration = configuration;
        self.idle = Default::default();
        self.protocol = HID_PROTOCOL_REPORT;
        self.input.set_configured(configuration != 0);
    }
}

fn answer_pending(inner: &Mutex<Inner>) {
    let answered = inner.lock().take_answered();
    for transfer in answered {
        transfer.complete(TransferStatus::Completed);
    }
}

/// Reads one source on the xHCI's event loop.
struct SourceHandler {
    inner: Arc<Mutex<Inner>>,
    index: usize,
}

impl EventHandler for SourceHandler {
    fn on_event(&self) -> anyhow::Result<()> {
        let open = self.inner.lock().read_source(self.index);
        answer_pending(&self.inner);
        if !open {
            // Which takes the source off the event loop.
            bail!("input source {} ended", self.index);
        }
        Ok(())
    }
}

/// The emulated keyboard and mouse.
pub struct HidInputDevice {
    inner: Arc<Mutex<Inner>>,
    state: Arc<RwLock<DeviceState>>,
    control_transfer_state: Arc<RwLock<ControlTransferState>>,
    job_queue: Arc<AsyncJobQueue>,
    /// The event loop only holds them weakly.
    _handlers: Vec<Arc<dyn EventHandler>>,
}

impl HidInputDevice {
    /// Creates the device and starts reading `sources` on `event_loop`.
    pub fn new(
        sources: Vec<HidSource>,
        state: DeviceState,
        event_loop: &EventLoop,
    ) -> Result<Self> {
        let kinds: Vec<_> = sources.iter().map(|s| s.kind).collect();
        let descriptors: Vec<RawDescriptor> = sources
            .iter()
            .map(|s| s.channel.as_raw_descriptor())
            .collect();
        info!("usb input: one keyboard and mouse for {:?}", kinds);
        let inner = Arc::new(Mutex::new(Inner {
            input: HidInput::new(kinds.clone()),
            kinds,
            sources: sources
                .into_iter()
                .map(|s| {
                    Some(Source {
                        channel: s.channel,
                        partial: Vec::new(),
                    })
                })
                .collect(),
            pending: Default::default(),
            configuration: 0,
            idle: Default::default(),
            protocol: HID_PROTOCOL_REPORT,
        }));
        let mut handlers = Vec::new();
        for (index, descriptor) in descriptors.into_iter().enumerate() {
            let handler: Arc<dyn EventHandler> = Arc::new(SourceHandler {
                inner: inner.clone(),
                index,
            });
            event_loop
                .add_event(
                    &base::Descriptor(descriptor),
                    EventType::Read,
                    Arc::downgrade(&handler),
                )
                .map_err(Error::AddToEventLoop)?;
            handlers.push(handler);
        }
        let job_queue = state.job_queue.clone();
        Ok(HidInputDevice {
            inner,
            state: Arc::new(RwLock::new(state)),
            control_transfer_state: Arc::new(RwLock::new(ControlTransferState {
                ctl_ep_state: ControlEndpointState::SetupStage,
                control_request_setup: UsbRequestSetup::new(0, 0, 0, 0, 0),
                executed: false,
            })),
            job_queue,
            _handlers: handlers,
        })
    }

    /// Runs a control transfer and hands it back.
    fn run_control(inner: &Mutex<Inner>, mut transfer: HidTransfer) {
        let TransferBuffer::Vector(buffer) = &mut transfer.buffer else {
            return transfer.complete(TransferStatus::Error);
        };
        let Ok((setup, data)) = UsbRequestSetup::read_from_prefix(buffer) else {
            return transfer.complete(TransferStatus::Error);
        };
        let answer = inner.lock().handle_control(&setup, data);
        let status = match answer {
            Some(mut answer) => {
                if setup.get_direction() == ControlRequestDataPhaseTransferDirection::DeviceToHost {
                    answer.truncate({ setup.length }.into());
                    transfer.actual_length = answer.len();
                    buffer.truncate(mem::size_of::<UsbRequestSetup>());
                    buffer.append(&mut answer);
                } else {
                    transfer.actual_length = { setup.length }.into();
                }
                TransferStatus::Completed
            }
            None => TransferStatus::Stalled,
        };
        transfer.complete(status);
    }
}

impl Drop for HidInputDevice {
    fn drop(&mut self) {
        // A ring that is stopping waits for its transfers, whoever they were given to.
        let mut inner = self.inner.lock();
        let pending: Vec<_> = inner.pending.iter_mut().flat_map(mem::take).collect();
        drop(inner);
        for transfer in pending {
            let transfer = transfer.lock().take();
            if let Some(transfer) = transfer {
                transfer.complete(TransferStatus::NoDevice);
            }
        }
    }
}

impl AsRawDescriptor for HidInputDevice {
    /// It has one descriptor per source, and puts them on the event loop itself.
    fn as_raw_descriptor(&self) -> RawDescriptor {
        INVALID_DESCRIPTOR
    }
}

impl BackendDevice for HidInputDevice {
    fn submit_backend_transfer(
        &mut self,
        transfer: BackendTransferType,
    ) -> Result<BackendTransferHandle> {
        let BackendTransferType::HidDevice(transfer) = transfer else {
            return Err(Error::MalformedBackendTransfer);
        };
        let endpoint = transfer.endpoint;
        let transfer: PendingTransfer = Arc::new(Mutex::new(Some(transfer)));
        let handle = HidTransferHandle {
            transfer: Arc::downgrade(&transfer),
            job_queue: self.job_queue.clone(),
        };
        // Answered from a job either way: the xHCI holds its side of the transfer locked here.
        let inner = self.inner.clone();
        if endpoint == 0 {
            self.job_queue
                .queue_job(move || {
                    let transfer = transfer.lock().take();
                    if let Some(transfer) = transfer {
                        Self::run_control(&inner, transfer);
                    }
                })
                .map_err(Error::QueueAsyncJob)?;
        } else {
            let interface = usize::from(endpoint & 0xf)
                .checked_sub(1)
                .filter(|i| *i < NUM_INTERFACES)
                .ok_or(Error::MalformedBackendTransfer)?;
            let mut locked = self.inner.lock();
            let pending = &mut locked.pending[interface];
            pending.retain(|t| t.lock().is_some());
            pending.push_back(transfer);
            if locked.input.has_report(interface) {
                self.job_queue
                    .queue_job(move || answer_pending(&inner))
                    .map_err(Error::QueueAsyncJob)?;
            }
        }
        Ok(BackendTransferHandle::new(handle))
    }

    fn detach_event_handler(&self, event_loop: &Arc<EventLoop>) -> Result<()> {
        for source in self.inner.lock().sources.iter_mut().flat_map(Option::take) {
            event_loop
                .remove_event_for_descriptor(&base::Descriptor(source.channel.as_raw_descriptor()))
                .map_err(Error::RemoveFromEventLoop)?;
        }
        Ok(())
    }

    fn request_transfer_buffer(&mut self, size: usize) -> TransferBuffer {
        TransferBuffer::Vector(vec![0u8; size])
    }

    fn build_bulk_transfer(
        &mut self,
        _ep_addr: u8,
        _transfer_buffer: TransferBuffer,
        _stream_id: Option<u16>,
    ) -> Result<BackendTransferType> {
        Err(Error::MalformedBackendTransfer)
    }

    fn build_interrupt_transfer(
        &mut self,
        ep_addr: u8,
        transfer_buffer: TransferBuffer,
    ) -> Result<BackendTransferType> {
        Ok(BackendTransferType::HidDevice(HidTransfer::new(
            ep_addr,
            transfer_buffer,
        )))
    }

    fn build_isochronous_transfer(
        &mut self,
        _ep_addr: u8,
        _transfer_buffer: TransferBuffer,
        _packet_lengths: &[u32],
    ) -> Result<BackendTransferType> {
        Err(Error::MalformedBackendTransfer)
    }

    fn get_control_transfer_state(&mut self) -> Arc<RwLock<ControlTransferState>> {
        self.control_transfer_state.clone()
    }

    fn get_device_state(&mut self) -> Arc<RwLock<DeviceState>> {
        self.state.clone()
    }

    fn get_active_config_descriptor(&mut self) -> Result<ConfigDescriptorTree> {
        self.get_config_descriptor_by_index(0)
    }

    fn get_config_descriptor(&mut self, config: u8) -> Result<ConfigDescriptorTree> {
        self.get_device_descriptor_tree()?
            .get_config_descriptor(config)
            .cloned()
            .ok_or(Error::GetConfigDescriptor(UsbUtilError::DescriptorParse))
    }

    fn get_config_descriptor_by_index(&mut self, config_index: u8) -> Result<ConfigDescriptorTree> {
        self.get_device_descriptor_tree()?
            .get_config_descriptor_by_index(config_index)
            .cloned()
            .ok_or(Error::GetConfigDescriptor(UsbUtilError::DescriptorParse))
    }

    fn get_device_descriptor_tree(&mut self) -> Result<DeviceDescriptorTree> {
        let mut raw = descriptors::DEVICE_DESCRIPTOR.to_vec();
        raw.extend_from_slice(&descriptors::CONFIG_DESCRIPTOR);
        parse_usbfs_descriptors(&raw).map_err(Error::GetDeviceDescriptor)
    }

    fn get_active_configuration(&mut self) -> Result<u8> {
        Ok(self.inner.lock().configuration)
    }

    fn set_active_configuration(&mut self, config: u8) -> Result<()> {
        if config > descriptors::CONFIGURATION_VALUE {
            return Err(Error::SetActiveConfig(UsbUtilError::DescriptorParse));
        }
        self.inner.lock().set_configuration(config);
        Ok(())
    }

    fn clear_feature(&mut self, _value: u16, _index: u16) -> Result<TransferStatus> {
        Ok(TransferStatus::Completed)
    }

    fn create_endpoints(&mut self, _config_descriptor: &ConfigDescriptorTree) -> Result<()> {
        let mut state = self.state.write().unwrap();
        let endpoints = (1..=NUM_INTERFACES as u8)
            .map(|number| {
                UsbEndpoint::new(
                    state.fail_handle.clone(),
                    state.job_queue.clone(),
                    number,
                    EndpointDirection::DeviceToHost,
                    EndpointType::Interrupt,
                )
            })
            .collect();
        state.endpoints = endpoints;
        Ok(())
    }
}

impl XhciBackendDevice for HidInputDevice {
    fn get_backend_type(&self) -> BackendType {
        BackendType::Usb2
    }

    fn get_vid(&self) -> u16 {
        descriptors::VENDOR_ID
    }

    fn get_pid(&self) -> u16 {
        descriptors::PRODUCT_ID
    }

    fn set_address(&mut self, _address: UsbDeviceAddress) {}

    fn reset(&mut self) -> Result<()> {
        self.inner.lock().set_configuration(0);
        Ok(())
    }

    fn get_speed(&self) -> Option<DeviceSpeed> {
        Some(DeviceSpeed::Full)
    }

    fn alloc_streams(&self, _ep: u8, _num_streams: u16) -> Result<()> {
        Err(Error::MalformedBackendTransfer)
    }

    fn free_streams(&self, _ep: u8) -> Result<()> {
        Ok(())
    }

    fn stop(&mut self) {
        self.inner.lock().set_configuration(0);
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;
    use std::io::Write;
    use std::os::unix::net::UnixStream;
    use std::sync::mpsc::channel;
    use std::sync::mpsc::Receiver;
    use std::time::Duration;

    use super::super::descriptors::TABLET_INTERFACE;
    use super::*;
    use crate::usb::backend::transfer::BackendTransfer;
    use crate::utils::FailHandle;

    struct NoFail;
    impl FailHandle for NoFail {
        fn fail(&self) {
            panic!("the device failed");
        }
        fn failed(&self) -> bool {
            false
        }
    }

    type Answer = (TransferStatus, Vec<u8>);

    struct Fixture {
        device: HidInputDevice,
        keyboard: UnixStream,
        tablet: UnixStream,
        event_loop: Arc<EventLoop>,
    }

    impl Fixture {
        fn new() -> Self {
            let (event_loop, _) = EventLoop::start("usb input test".to_string(), None).unwrap();
            let event_loop = Arc::new(event_loop);
            let (keyboard, keyboard_source) = UnixStream::pair().unwrap();
            let (tablet, tablet_source) = UnixStream::pair().unwrap();
            keyboard_source.set_nonblocking(true).unwrap();
            tablet_source.set_nonblocking(true).unwrap();
            keyboard
                .set_read_timeout(Some(Duration::from_secs(5)))
                .unwrap();
            let state =
                DeviceState::new(Arc::new(NoFail), AsyncJobQueue::init(&event_loop).unwrap());
            let device = HidInputDevice::new(
                vec![
                    HidSource::new(HidSourceKind::Keyboard, keyboard_source),
                    HidSource::new(
                        HidSourceKind::AbsoluteMouse {
                            width: 0x7fff,
                            height: 0x7fff,
                        },
                        tablet_source,
                    ),
                ],
                state,
                &event_loop,
            )
            .unwrap();
            Fixture {
                device,
                keyboard,
                tablet,
                event_loop,
            }
        }

        fn submit(
            &mut self,
            endpoint: u8,
            buffer: Vec<u8>,
        ) -> (BackendTransferHandle, Receiver<Answer>) {
            let (send, receive) = channel();
            let send = Mutex::new(send);
            let mut transfer = BackendTransferType::HidDevice(HidTransfer::new(
                endpoint,
                TransferBuffer::Vector(buffer),
            ));
            transfer.set_callback(move |t: BackendTransferType| {
                let TransferBuffer::Vector(v) = t.buffer() else {
                    unreachable!();
                };
                let data = if endpoint == 0 { &v[8..] } else { &v[..] };
                let data = data[..cmp::min(data.len(), t.actual_length())].to_vec();
                // Nobody asks what became of a transfer the fixture is dropped with.
                let _ = send.lock().send((t.status(), data));
            });
            let handle = self.device.submit_backend_transfer(transfer).unwrap();
            (handle, receive)
        }

        fn control(
            &mut self,
            ty: u8,
            request: u8,
            value: u16,
            index: u16,
            data: &[u8],
            length: u16,
        ) -> Answer {
            let setup = UsbRequestSetup::new(ty, request, value, index, length);
            let mut buffer = setup.as_bytes().to_vec();
            buffer.extend_from_slice(data);
            buffer.resize(8 + usize::from(length), 0);
            answer(&self.submit(0, buffer).1)
        }
    }

    fn answer(receive: &Receiver<Answer>) -> Answer {
        receive.recv_timeout(Duration::from_secs(5)).unwrap()
    }

    fn send(source: &mut UnixStream, event: virtio_input_event) {
        source.write_all(event.as_bytes()).unwrap();
        source
            .write_all(virtio_input_event::syn().as_bytes())
            .unwrap();
    }

    #[test]
    fn a_waiting_transfer_is_answered_by_the_next_event() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let (_handle, receive) = f.submit(0x81, vec![0; 8]);
        assert!(receive.recv_timeout(Duration::from_millis(50)).is_err());
        send(&mut f.keyboard, virtio_input_event::key(KEY_B, true, false));
        assert!(answer(&receive) == (TransferStatus::Completed, vec![0, 0, 5, 0, 0, 0, 0, 0]));
        // One that was let go of while nobody asked.
        send(
            &mut f.keyboard,
            virtio_input_event::key(KEY_B, false, false),
        );
        while !f.device.inner.lock().input.has_report(KEYBOARD_INTERFACE) {
            std::thread::yield_now();
        }
        let (_handle, receive) = f.submit(0x81, vec![0; 8]);
        assert!(answer(&receive) == (TransferStatus::Completed, vec![0; 8]));
    }

    #[test]
    fn a_cancelled_transfer_takes_no_report() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let (handle, cancelled) = f.submit(0x82, vec![0; 8]);
        handle.cancel().unwrap();
        assert!(answer(&cancelled) == (TransferStatus::Cancelled, vec![]));
        assert!(handle.cancel().is_err());
        let (_handle, receive) = f.submit(0x82, vec![0; 8]);
        send(&mut f.tablet, virtio_input_event::absolute_x(7));
        assert!(answer(&receive) == (TransferStatus::Completed, vec![0, 7, 0, 0, 0, 0, 0]));
    }

    #[test]
    fn a_source_that_ends_lets_go_of_its_keys() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let (_handle, receive) = f.submit(0x81, vec![0; 8]);
        send(&mut f.keyboard, virtio_input_event::key(KEY_A, true, false));
        answer(&receive);
        let (_handle, receive) = f.submit(0x81, vec![0; 8]);
        drop(mem::replace(&mut f.keyboard, UnixStream::pair().unwrap().0));
        assert!(answer(&receive) == (TransferStatus::Completed, vec![0; 8]));
    }

    #[test]
    fn descriptors_are_answered_and_what_it_lacks_is_stalled() {
        let mut f = Fixture::new();
        let (status, device) = f.control(0x80, 6, 0x0100, 0, &[], 64);
        assert!(status == TransferStatus::Completed);
        assert_eq!(device, descriptors::DEVICE_DESCRIPTOR);
        // The first eight bytes, which is how an enumeration starts.
        assert_eq!(f.control(0x80, 6, 0x0100, 0, &[], 8).1.len(), 8);
        for interface in 0..NUM_INTERFACES {
            let (status, report) = f.control(0x81, 6, 0x2200, interface as u16, &[], 4096);
            assert!(status == TransferStatus::Completed);
            assert_eq!(report, descriptors::report_descriptor(interface));
            let hid = f.control(0x81, 6, 0x2100, interface as u16, &[], 9).1;
            assert_eq!(usize::from(hid[7]), report.len());
        }
        // A device qualifier, a string there is not, a report descriptor of no interface.
        assert!(f.control(0x80, 6, 0x0600, 0, &[], 10).0 == TransferStatus::Stalled);
        assert!(f.control(0x80, 6, 0x03ee, 0x409, &[], 18).0 == TransferStatus::Stalled);
        assert!(f.control(0x81, 6, 0x2200, 9, &[], 64).0 == TransferStatus::Stalled);
    }

    #[test]
    fn the_configuration_parses_into_three_hid_interfaces() {
        let mut f = Fixture::new();
        let config = f.device.get_config_descriptor(1).unwrap();
        assert_eq!(
            { config.wTotalLength },
            descriptors::CONFIG_DESCRIPTOR.len() as u16
        );
        for interface in 0..NUM_INTERFACES as u8 {
            let descriptor = config.get_interface_descriptor(interface, 0).unwrap();
            assert_eq!(descriptor.bInterfaceClass, 3);
            let endpoint = descriptor.get_endpoint_descriptor(0).unwrap();
            assert_eq!(endpoint.bEndpointAddress, 0x81 + interface);
        }
    }

    #[test]
    fn the_lamps_go_back_to_the_keyboards() {
        let mut f = Fixture::new();
        // Caps Lock.
        let (status, _) = f.control(0x21, HID_SET_REPORT, 0x0200, 0, &[2], 1);
        assert!(status == TransferStatus::Completed);
        let mut events = [0u8; 4 * virtio_input_event::SIZE];
        f.keyboard.read_exact(&mut events).unwrap();
        let lamps: Vec<_> = events
            .chunks_exact(virtio_input_event::SIZE)
            .map(|e| virtio_input_event::decode(e).get_led_state(LED_CAPSL))
            .collect();
        assert_eq!(lamps, [None, Some(true), None, None]);
        f.tablet.set_nonblocking(true).unwrap();
        assert!(f.tablet.read(&mut events).is_err());
    }

    #[test]
    fn a_reset_device_reports_nothing_until_configured_again() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        f.device.reset().unwrap();
        assert_eq!(f.device.get_active_configuration().unwrap(), 0);
        send(&mut f.tablet, virtio_input_event::absolute_x(7));
        let (_handle, receive) = f.submit(0x80 | (TABLET_INTERFACE as u8 + 1), vec![0; 8]);
        assert!(receive.recv_timeout(Duration::from_millis(50)).is_err());
    }

    #[test]
    fn dropping_the_device_gives_its_transfers_back() {
        let mut f = Fixture::new();
        let (_handle, receive) = f.submit(0x81, vec![0; 8]);
        f.device.detach_event_handler(&f.event_loop).unwrap();
        drop(f);
        assert!(answer(&receive).0 == TransferStatus::NoDevice);
    }
}
