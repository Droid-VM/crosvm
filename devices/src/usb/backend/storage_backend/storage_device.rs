// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::RwLock;
use std::thread;

use anyhow::bail;
use anyhow::ensure;
use anyhow::Context;
use base::error;
use base::info;
use base::AsRawDescriptor;
use base::RawDescriptor;
use base::VolatileSlice;
use base::INVALID_DESCRIPTOR;
use disk::DiskFile;
use sync::Condvar;
use sync::Mutex;
use usb_util::parse_usbfs_descriptors;
use usb_util::ConfigDescriptorTree;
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

use super::bulk_only::BulkOnly;
use super::bulk_only::DiscRead;
use super::bulk_only::Finished;
use super::cdrom::CdRom;
use super::descriptors;
use super::MAX_DRIVES;
use crate::usb::backend::device::BackendDevice;
use crate::usb::backend::device::DeviceState;
use crate::usb::backend::emulated_transfer::EmulatedTransfer;
use crate::usb::backend::emulated_transfer::EmulatedTransferHandle;
use crate::usb::backend::emulated_transfer::PendingTransfer;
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
use crate::utils::EventLoop;

// The class requests of the bulk-only transport.
const GET_MAX_LUN: u8 = 0xfe;
const BULK_ONLY_RESET: u8 = 0xff;

struct Inner {
    transport: BulkOnly,
    /// For the thread that reads the discs.
    reads: VecDeque<DiscRead>,
    configuration: u8,
    stopping: bool,
}

struct Shared {
    inner: Mutex<Inner>,
    /// There is a read, or the thread is to stop.
    wake: Condvar,
    job_queue: Arc<AsyncJobQueue>,
}

impl Shared {
    /// Moves the guest's transfers on, after there is a new one or, with `read`, one that was out
    /// to be filled has come back.
    fn advance(&self, read: Option<(DiscRead, bool)>) -> Result<()> {
        let mut finished = Vec::new();
        let mut inner = self.inner.lock();
        if let Some((read, ok)) = read {
            inner.transport.finish_read(read, ok, &mut finished);
        }
        if let Some(read) = inner.transport.step(&mut finished) {
            inner.reads.push_back(read);
            self.wake.notify_one();
        }
        // Queued with the lock held, so that they are over in the order they were answered in.
        self.complete(finished)
    }

    /// From a job, as every transfer: the xHCI holds its side of the one being submitted locked,
    /// and what follows a completion is its event loop's to do.
    fn complete(&self, finished: Vec<Finished>) -> Result<()> {
        if finished.is_empty() {
            return Ok(());
        }
        let finished = Mutex::new(finished);
        self.job_queue
            .queue_job(move || {
                let finished = std::mem::take(&mut *finished.lock());
                for (transfer, status) in finished {
                    transfer.complete(status);
                }
            })
            .map_err(Error::QueueAsyncJob)
    }

    /// Answers a control request: the data stage's bytes, or None to stall.
    fn handle_control(&self, setup: &UsbRequestSetup) -> Option<Vec<u8>> {
        let mut inner = self.inner.lock();
        let [value_low, value_high] = { setup.value }.to_le_bytes();
        let to_interface = setup.get_recipient() == ControlRequestRecipient::Interface;
        if to_interface && setup.index as u8 != 0 {
            return None;
        }
        match (setup.get_type(), to_interface) {
            (ControlRequestType::Standard, _) => match setup.get_standard_request()? {
                // Bus powered, no remote wakeup, no endpoint halted.
                StandardControlRequest::GetStatus => Some(vec![0, 0]),
                StandardControlRequest::GetConfiguration => Some(vec![inner.configuration]),
                StandardControlRequest::GetInterface => Some(vec![0]),
                StandardControlRequest::GetDescriptor if !to_interface => match value_high {
                    // The configuration descriptor is `intercepted_control_transfer`'s.
                    ty if ty == DescriptorType::Device as u8 => {
                        Some(descriptors::DEVICE_DESCRIPTOR.to_vec())
                    }
                    descriptors::DESCRIPTOR_TYPE_STRING => {
                        descriptors::string_descriptor(value_low)
                    }
                    // The device qualifier among them: this device has no other speed.
                    _ => None,
                },
                _ => None,
            },
            (ControlRequestType::Class, true) => match setup.request {
                GET_MAX_LUN => Some(vec![inner.transport.drives() as u8 - 1]),
                BULK_ONLY_RESET => {
                    inner.transport.reset();
                    Some(vec![])
                }
                _ => None,
            },
            _ => None,
        }
    }

    /// Reads the discs until told to stop. On a thread of its own: an image is as slow as the
    /// storage it is on, and the xHCI's event loop has the guest's mouse to move.
    fn read_discs(&self, discs: Vec<Disc>) {
        loop {
            let mut inner = self.inner.lock();
            let mut read = loop {
                if inner.stopping {
                    return;
                }
                match inner.reads.pop_front() {
                    Some(read) => break read,
                    None => inner = self.wake.wait(inner),
                }
            };
            drop(inner);
            let ok = match discs[read.drive].read(&mut read) {
                Ok(()) => true,
                Err(e) => {
                    error!("usb cdrom {}: {:#}", read.drive, e);
                    false
                }
            };
            if let Err(e) = self.advance(Some((read, ok))) {
                error!("usb cdrom: cannot complete a read: {}", e);
            }
        }
    }
}

/// The image in a drive.
struct Disc {
    image: Box<dyn DiskFile>,
    length: u64,
}

impl Disc {
    fn read(&self, read: &mut DiscRead) -> anyhow::Result<()> {
        let TransferBuffer::Vector(buffer) = &mut read.transfer.buffer else {
            bail!("a transfer without a buffer");
        };
        // The last block may be only partly there.
        let there = self.length.saturating_sub(read.offset);
        let end = usize::try_from(there).map_or(read.length, |there| there.min(read.length));
        self.image
            .read_exact_at_volatile(VolatileSlice::new(&mut buffer[..end]), read.offset)
            .with_context(|| format!("cannot read {} bytes at {}", end, read.offset))
    }
}

/// The emulated optical drives.
pub struct StorageDevice {
    shared: Arc<Shared>,
    state: Arc<RwLock<DeviceState>>,
    control_transfer_state: Arc<RwLock<ControlTransferState>>,
    reader: Option<thread::JoinHandle<()>>,
}

impl StorageDevice {
    /// Creates the device, with a drive for each of `images`.
    pub fn new(images: Vec<Box<dyn DiskFile>>, state: DeviceState) -> anyhow::Result<Self> {
        ensure!(
            (1..=MAX_DRIVES).contains(&images.len()),
            "a usb storage device has 1 to {} drives, not {}",
            MAX_DRIVES,
            images.len()
        );
        let mut drives = Vec::new();
        let mut discs = Vec::new();
        for (lun, image) in images.into_iter().enumerate() {
            let length = image
                .get_len()
                .context("cannot tell the size of an image")?;
            info!("usb cdrom {}: a disc of {} bytes", lun, length);
            drives.push(CdRom::new(lun as u8, length));
            discs.push(Disc { image, length });
        }
        let shared = Arc::new(Shared {
            inner: Mutex::new(Inner {
                transport: BulkOnly::new(drives),
                reads: VecDeque::new(),
                configuration: 0,
                stopping: false,
            }),
            wake: Condvar::new(),
            job_queue: state.job_queue.clone(),
        });
        let reader = thread::Builder::new()
            .name("usb_cdrom".to_string())
            .spawn({
                let shared = shared.clone();
                move || shared.read_discs(discs)
            })
            .context("cannot start the thread that reads the images")?;
        Ok(StorageDevice {
            shared,
            state: Arc::new(RwLock::new(state)),
            control_transfer_state: Arc::new(RwLock::new(ControlTransferState {
                ctl_ep_state: ControlEndpointState::SetupStage,
                control_request_setup: UsbRequestSetup::new(0, 0, 0, 0, 0),
                executed: false,
            })),
            reader: Some(reader),
        })
    }

    fn set_configuration(&self, configuration: u8) {
        let mut inner = self.shared.inner.lock();
        inner.configuration = configuration;
        inner.transport.reset();
    }
}

impl Drop for StorageDevice {
    fn drop(&mut self) {
        self.shared.inner.lock().stopping = true;
        self.shared.wake.notify_one();
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
        // A ring that is stopping waits for its transfers, whoever they were given to.
        let mut inner = self.shared.inner.lock();
        let mut transfers = inner.transport.drain();
        transfers.extend(inner.reads.drain(..).map(|read| read.transfer));
        drop(inner);
        for transfer in transfers {
            transfer.complete(TransferStatus::NoDevice);
        }
    }
}

impl AsRawDescriptor for StorageDevice {
    /// It has nothing for the event loop to wait on.
    fn as_raw_descriptor(&self) -> RawDescriptor {
        INVALID_DESCRIPTOR
    }
}

impl BackendDevice for StorageDevice {
    fn submit_backend_transfer(
        &mut self,
        transfer: BackendTransferType,
    ) -> Result<BackendTransferHandle> {
        let BackendTransferType::Emulated(transfer) = transfer else {
            return Err(Error::MalformedBackendTransfer);
        };
        let endpoint = transfer.endpoint;
        let transfer: PendingTransfer = Arc::new(Mutex::new(Some(transfer)));
        let handle = EmulatedTransferHandle {
            transfer: Arc::downgrade(&transfer),
            job_queue: self.shared.job_queue.clone(),
        };
        match endpoint {
            0 => {
                let shared = self.shared.clone();
                self.shared
                    .job_queue
                    .queue_job(move || {
                        let transfer = transfer.lock().take();
                        if let Some(transfer) = transfer {
                            transfer.complete_control(|setup, _| shared.handle_control(setup));
                        }
                    })
                    .map_err(Error::QueueAsyncJob)?;
            }
            descriptors::BULK_IN | descriptors::BULK_OUT => {
                let to_guest = endpoint == descriptors::BULK_IN;
                self.shared.inner.lock().transport.push(transfer, to_guest);
                self.shared.advance(None)?;
            }
            _ => return Err(Error::MalformedBackendTransfer),
        }
        Ok(BackendTransferHandle::new(handle))
    }

    fn detach_event_handler(&self, _event_loop: &Arc<EventLoop>) -> Result<()> {
        Ok(())
    }

    fn request_transfer_buffer(&mut self, size: usize) -> TransferBuffer {
        TransferBuffer::Vector(vec![0u8; size])
    }

    fn build_bulk_transfer(
        &mut self,
        ep_addr: u8,
        transfer_buffer: TransferBuffer,
        _stream_id: Option<u16>,
    ) -> Result<BackendTransferType> {
        Ok(BackendTransferType::Emulated(EmulatedTransfer::new(
            ep_addr,
            transfer_buffer,
        )))
    }

    fn build_interrupt_transfer(
        &mut self,
        _ep_addr: u8,
        _transfer_buffer: TransferBuffer,
    ) -> Result<BackendTransferType> {
        Err(Error::MalformedBackendTransfer)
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
        Ok(self.shared.inner.lock().configuration)
    }

    fn set_active_configuration(&mut self, config: u8) -> Result<()> {
        if config > descriptors::CONFIGURATION_VALUE {
            return Err(Error::SetActiveConfig(UsbUtilError::DescriptorParse));
        }
        self.set_configuration(config);
        Ok(())
    }

    /// There is no halt to clear: a stall is over once the guest has seen it, and what keeps the
    /// device stalling is over with its reset.
    fn clear_feature(&mut self, _value: u16, _index: u16) -> Result<TransferStatus> {
        Ok(TransferStatus::Completed)
    }

    fn create_endpoints(&mut self, _config_descriptor: &ConfigDescriptorTree) -> Result<()> {
        let mut state = self.state.write().unwrap();
        let endpoints = [
            (descriptors::BULK_IN, EndpointDirection::DeviceToHost),
            (descriptors::BULK_OUT, EndpointDirection::HostToDevice),
        ]
        .map(|(address, direction)| {
            UsbEndpoint::new(
                state.fail_handle.clone(),
                state.job_queue.clone(),
                address & 0xf,
                direction,
                EndpointType::Bulk,
            )
        });
        state.endpoints = endpoints.into();
        Ok(())
    }
}

impl XhciBackendDevice for StorageDevice {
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
        self.set_configuration(0);
        Ok(())
    }

    fn get_speed(&self) -> Option<DeviceSpeed> {
        Some(DeviceSpeed::High)
    }

    fn alloc_streams(&self, _ep: u8, _num_streams: u16) -> Result<()> {
        Err(Error::MalformedBackendTransfer)
    }

    fn free_streams(&self, _ep: u8) -> Result<()> {
        Ok(())
    }

    fn stop(&mut self) {
        self.set_configuration(0);
    }
}

#[cfg(test)]
mod tests {
    use std::io::Write;
    use std::sync::mpsc::channel;
    use std::sync::mpsc::Receiver;
    use std::time::Duration;

    use zerocopy::IntoBytes;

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
        device: StorageDevice,
        _event_loop: EventLoop,
    }

    /// Block `block` of disc `disc`.
    fn block(disc: u8, block: u8) -> Vec<u8> {
        let mut data = vec![block; 2048];
        data[0] = 0x80 | disc;
        data
    }

    impl Fixture {
        /// Two discs of 40 blocks, the second one short of a byte.
        fn new() -> Self {
            let (event_loop, _) = EventLoop::start("usb cdrom test".to_string(), None).unwrap();
            let state =
                DeviceState::new(Arc::new(NoFail), AsyncJobQueue::init(&event_loop).unwrap());
            let discs = (0..2)
                .map(|disc| {
                    let mut file = tempfile::tempfile().unwrap();
                    for i in 0..40 {
                        file.write_all(&block(disc, i)).unwrap();
                    }
                    file.set_len(40 * 2048 - u64::from(disc)).unwrap();
                    Box::new(file) as Box<dyn DiskFile>
                })
                .collect();
            Fixture {
                device: StorageDevice::new(discs, state).unwrap(),
                _event_loop: event_loop,
            }
        }

        fn submit(
            &mut self,
            endpoint: u8,
            buffer: Vec<u8>,
        ) -> (BackendTransferHandle, Receiver<Answer>) {
            let (send, receive) = channel();
            let send = Mutex::new(send);
            let mut transfer = BackendTransferType::Emulated(EmulatedTransfer::new(
                endpoint,
                TransferBuffer::Vector(buffer),
            ));
            transfer.set_callback(move |t: BackendTransferType| {
                let TransferBuffer::Vector(v) = t.buffer() else {
                    unreachable!();
                };
                let data = if endpoint == 0 { &v[8..] } else { &v[..] };
                let data = data[..data.len().min(t.actual_length())].to_vec();
                let _ = send.lock().send((t.status(), data));
            });
            let handle = self.device.submit_backend_transfer(transfer).unwrap();
            (handle, receive)
        }

        fn control(&mut self, ty: u8, request: u8, value: u16, length: u16) -> Answer {
            let setup = UsbRequestSetup::new(ty, request, value, 0, length);
            let mut buffer = setup.as_bytes().to_vec();
            buffer.resize(8 + usize::from(length), 0);
            answer(&self.submit(0, buffer).1)
        }

        fn command(&mut self, lun: u8, length: u32, cdb: &[u8]) -> Receiver<Answer> {
            let mut wrapper = b"USBC\x01\x02\x03\x04".to_vec();
            wrapper.extend_from_slice(&length.to_le_bytes());
            wrapper.extend_from_slice(&[0x80, lun, cdb.len() as u8]);
            wrapper.extend_from_slice(cdb);
            wrapper.resize(31, 0);
            self.submit(descriptors::BULK_OUT, wrapper).1
        }

        /// Reads `count` blocks and checks that the command passed.
        fn read(&mut self, lun: u8, start: u8, count: u8) -> Vec<u8> {
            let length = usize::from(count) * 2048;
            let cdb = [0x28, 0, 0, 0, 0, start, 0, 0, count, 0];
            assert!(answer(&self.command(lun, length as u32, &cdb)).0 == TransferStatus::Completed);
            let data = answer(&self.submit(descriptors::BULK_IN, vec![0; length]).1);
            assert!(data.0 == TransferStatus::Completed);
            let status = answer(&self.submit(descriptors::BULK_IN, vec![0; 13]).1);
            assert_eq!(status.1, b"USBS\x01\x02\x03\x04\0\0\0\0\0");
            data.1
        }
    }

    fn answer(receive: &Receiver<Answer>) -> Answer {
        receive.recv_timeout(Duration::from_secs(5)).unwrap()
    }

    #[test]
    fn each_disc_is_a_drive_of_the_one_device() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let max_lun = f.control(0xa1, GET_MAX_LUN, 0, 1);
        assert!(max_lun == (TransferStatus::Completed, vec![1]));
        assert_eq!(f.read(0, 3, 2), [block(0, 3), block(0, 4)].concat());
        assert_eq!(f.read(1, 7, 1), block(1, 7));
        // The end of the image, inside the last block.
        let mut last = block(1, 39);
        last[2047] = 0;
        assert_eq!(f.read(1, 39, 1), last);
    }

    #[test]
    fn it_describes_itself() {
        let mut f = Fixture::new();
        let device = f.control(0x80, 6, 0x0100, 64);
        assert!(
            device
                == (
                    TransferStatus::Completed,
                    descriptors::DEVICE_DESCRIPTOR.to_vec()
                )
        );
        for string in 0..=3 {
            let (status, text) = f.control(0x80, 6, 0x0300 | string, 255);
            assert!(status == TransferStatus::Completed);
            assert_eq!(usize::from(text[0]), text.len());
        }
        assert!(f.control(0x80, 6, 0x0600, 10).0 == TransferStatus::Stalled);
        let config = f.device.get_config_descriptor(1).unwrap();
        assert_eq!(
            { config.wTotalLength },
            descriptors::CONFIG_DESCRIPTOR.len() as u16
        );
        let interface = config.get_interface_descriptor(0, 0).unwrap();
        assert_eq!(interface.bInterfaceClass, 8);
        for (index, address) in [descriptors::BULK_IN, descriptors::BULK_OUT]
            .into_iter()
            .enumerate()
        {
            let endpoint = interface.get_endpoint_descriptor(index as u8).unwrap();
            assert_eq!(endpoint.bEndpointAddress, address);
        }
    }

    #[test]
    fn a_reset_makes_it_take_commands_again() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let bad = f.submit(descriptors::BULK_OUT, vec![0; 31]).1;
        assert!(answer(&bad).0 == TransferStatus::Stalled);
        assert!(answer(&f.command(0, 0, &[0; 6])).0 == TransferStatus::Stalled);
        let reset = f.control(0x21, BULK_ONLY_RESET, 0, 0);
        assert!(reset.0 == TransferStatus::Completed);
        assert_eq!(f.read(0, 1, 1), block(0, 1));
        // And one in the middle of a command: the port's.
        assert!(answer(&f.command(0, 2048, &[0x12, 0, 0, 0, 36])).0 == TransferStatus::Completed);
        f.device.reset().unwrap();
        f.device.set_active_configuration(1).unwrap();
        assert_eq!(f.read(0, 2, 1), block(0, 2));
    }

    #[test]
    fn a_cancelled_transfer_takes_no_answer() {
        let mut f = Fixture::new();
        f.device.set_active_configuration(1).unwrap();
        let (handle, cancelled) = f.submit(descriptors::BULK_IN, vec![0; 13]);
        handle.cancel().unwrap();
        assert!(answer(&cancelled).0 == TransferStatus::Cancelled);
        assert_eq!(f.read(0, 5, 1), block(0, 5));
    }

    #[test]
    fn dropping_the_device_gives_its_transfers_back() {
        let mut f = Fixture::new();
        let (_handle, receive) = f.submit(descriptors::BULK_IN, vec![0; 13]);
        drop(f);
        assert!(answer(&receive).0 == TransferStatus::NoDevice);
    }

    #[test]
    fn it_has_at_least_one_drive_and_as_many_as_there_are_numbers() {
        let (event_loop, _) = EventLoop::start("usb cdrom test".to_string(), None).unwrap();
        for count in [0, MAX_DRIVES + 1] {
            let state =
                DeviceState::new(Arc::new(NoFail), AsyncJobQueue::init(&event_loop).unwrap());
            let discs = (0..count)
                .map(|_| Box::new(tempfile::tempfile().unwrap()) as Box<dyn DiskFile>)
                .collect();
            assert!(StorageDevice::new(discs, state).is_err());
        }
    }
}
