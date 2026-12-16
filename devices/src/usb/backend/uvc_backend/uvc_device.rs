// Copyright 2026 The crosvm Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! A virtual USB Video Class camera backend.
//!
//! The device enumerates as a high-speed, bulk-only UVC 1.1 MJPEG camera backed
//! by a host camera via [`camera`].

use std::cmp;
use std::collections::VecDeque;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::sync::RwLock;

use base::error;
use base::info;
use base::AsRawDescriptor;
use base::RawDescriptor;
use sync::Mutex;
use usb_util::parse_usbfs_descriptors;
use usb_util::ConfigDescriptorTree;
use usb_util::ControlRequestDataPhaseTransferDirection;
use usb_util::ControlRequestType;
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

use crate::usb::backend::device::BackendDevice;
use crate::usb::backend::device::BackendDeviceType;
use crate::usb::backend::device::DeviceState;
use crate::usb::backend::endpoint::ControlEndpointState;
use crate::usb::backend::endpoint::UsbEndpoint;
use crate::usb::backend::error::Error as BackendError;
use crate::usb::backend::error::Result as BackendResult;
use crate::usb::backend::transfer::BackendTransferHandle;
use crate::usb::backend::transfer::BackendTransferType;
use crate::usb::backend::transfer::ControlTransferState;
use crate::usb::backend::uvc_backend::camera;
use crate::usb::backend::uvc_backend::camera::StreamConfig;
use crate::usb::backend::uvc_backend::descriptors;
use crate::usb::backend::uvc_backend::transfer::UvcTransfer;
use crate::usb::backend::uvc_backend::transfer::UvcTransferHandle;
use crate::usb::xhci::xhci_backend_device::BackendType;
use crate::usb::xhci::xhci_backend_device::UsbDeviceAddress;
use crate::usb::xhci::xhci_backend_device::XhciBackendDevice;
use crate::utils::AsyncJobQueue;
use crate::utils::EventLoop;

/// Number of header bytes prepended to the start of each UVC payload transfer:
/// a two-byte payload header with no presentation time.
const PAYLOAD_HEADER_LEN: usize = 2;

/// USB 2.0 standard endpoint feature selector for `ENDPOINT_HALT`.
const USB_FEATURE_ENDPOINT_HALT: u16 = 0;

/// State of the video stream, shared between queued transfer jobs.
struct StreamState {
    /// Frame sizes advertised by this camera's UVC descriptors.
    frames: Vec<(u16, u16)>,
    /// Probe/commit structure most recently negotiated with the guest.
    probe: [u8; descriptors::PROBE_LEN],
    /// Whether the guest committed the negotiated parameters, i.e. whether it
    /// expects payload on the bulk endpoint.
    committed: bool,
    /// Negotiated `dwMaxPayloadTransferSize` (header + data bytes per UVC
    /// payload transfer).
    max_payload: usize,
    /// Frame currently being sent.
    frame: Arc<Vec<u8>>,
    /// Offset of the next JPEG byte inside `frame`.
    offset: usize,
    /// Bytes sent so far in the current UVC payload transfer (`0` means the
    /// next bulk URB starts a new payload transfer and carries the 2-byte UVC
    /// header).
    payload_sent: usize,
    /// Planned total bytes (2-byte header + JPEG data) in the current UVC
    /// payload transfer.
    payload_target: usize,
    /// Set when a final payload transfer shorter than `max_payload` filled the
    /// last bulk URB completely, so the next URB must be a 0-byte ZLP to
    /// terminate the payload.
    need_zlp: bool,
    /// Frame id bit, toggled for every new frame.
    fid: u8,
    /// Number of payload transfers handled so far, used for logging.
    transfers: u64,
    /// Frames fully handed to the guest, used to measure the delivered rate.
    frames_sent: u64,
    /// Sequence number of the camera frame being sent, used to avoid sending
    /// the same picture twice.
    frame_seq: u64,
    /// Bulk IN transfers parked until the stream is committed and a new frame
    /// is available.
    pending_in: VecDeque<Arc<Mutex<Option<UvcTransfer>>>>,
}

impl StreamState {
    fn new(frames: Vec<(u16, u16)>) -> StreamState {
        let probe = descriptors::default_probe(&frames);
        StreamState {
            frames,
            probe,
            committed: false,
            max_payload: descriptors::MAX_PAYLOAD_TRANSFER_SIZE as usize,
            frame: Arc::new(Vec::new()),
            offset: 0,
            payload_sent: 0,
            payload_target: 0,
            need_zlp: false,
            fid: 0,
            transfers: 0,
            frames_sent: 0,
            frame_seq: 0,
            pending_in: VecDeque::new(),
        }
    }

    /// Rewinds the stream to the start of the next frame.
    fn restart(&mut self) {
        self.frame = Arc::new(Vec::new());
        self.offset = 0;
        self.payload_sent = 0;
        self.payload_target = 0;
        self.need_zlp = false;
        self.fid = 0;
        self.frame_seq = 0;
    }

    /// Returns the `(width, height, fps)` currently selected in `self.probe`.
    fn current_config(&self) -> StreamConfig {
        let frame_index = self.probe[3].clamp(1, self.frames.len().max(1) as u8);
        let (width, height) = self
            .frames
            .get(frame_index as usize - 1)
            .copied()
            .unwrap_or(descriptors::DEFAULT_FRAMES[descriptors::DEFAULT_FRAMES.len() - 1]);
        let interval = u32::from_le_bytes(self.probe[4..8].try_into().unwrap_or([0; 4]));
        let fps = if interval == descriptors::FRAME_INTERVAL_30 {
            30
        } else {
            60
        };
        StreamConfig { width, height, fps }
    }
}

/// Reply of a control request.
enum Reply {
    /// A data stage carrying these bytes, truncated to the requested length.
    Data(Vec<u8>),
    /// A status only reply, for requests whose data stage came from the guest.
    Ack,
    /// The request is not supported, stall the endpoint.
    Stall,
}

/// The virtual USB camera.
pub struct UvcDevice {
    state: Arc<RwLock<DeviceState>>,
    control_transfer_state: Arc<RwLock<ControlTransferState>>,
    transfer_job_queue: Arc<AsyncJobQueue>,
    stream: Arc<Mutex<StreamState>>,
    /// Lock-free mirror of `!stream.pending_in.is_empty()` checked by the
    /// capture thread's wake callback before queuing a drain job.
    has_pending_in: Arc<AtomicBool>,
    /// Which of the VM's cameras this device streams.
    camera_slot: usize,
}

impl UvcDevice {
    pub fn new(
        state: DeviceState,
        event_loop: Arc<EventLoop>,
        camera_slot: usize,
        camera_id: String,
    ) -> BackendResult<UvcDevice> {
        let control_transfer_state = ControlTransferState {
            ctl_ep_state: ControlEndpointState::SetupStage,
            control_request_setup: UsbRequestSetup::new(0, 0, 0, 0, 0),
            executed: false,
        };
        let frames = camera::supported_frames(camera_slot, &camera_id);
        let config_len = descriptors::config_descriptor(&frames).len();
        let job_queue = AsyncJobQueue::init(&event_loop).map_err(BackendError::StartAsyncJobQueue)?;
        let stream = Arc::new(Mutex::new(StreamState::new(frames.clone())));
        let has_pending_in = Arc::new(AtomicBool::new(false));

        let wake_stream = Arc::downgrade(&stream);
        let wake_queue = Arc::downgrade(&job_queue);
        let wake_pending = Arc::clone(&has_pending_in);
        camera::set_frame_wake(
            camera_slot,
            Some(Arc::new(move || {
                if !wake_pending.load(Ordering::SeqCst) {
                    return;
                }
                if let (Some(stream), Some(queue)) = (wake_stream.upgrade(), wake_queue.upgrade()) {
                    let pending_flag = Arc::clone(&wake_pending);
                    let _ = queue.queue_job(move || {
                        UvcDevice::drain_pending_in(&stream, &pending_flag, camera_slot);
                    });
                }
            })),
        );

        let device = UvcDevice {
            state: Arc::new(RwLock::new(state)),
            control_transfer_state: Arc::new(RwLock::new(control_transfer_state)),
            transfer_job_queue: job_queue,
            stream,
            has_pending_in,
            camera_slot,
        };
        info!(
            "uvc: camera {camera_slot} (host camera {camera_id}) created, \
             config descriptor {config_len} bytes, frames={frames:?}"
        );
        camera::spawn_camera(camera_slot, camera_id);
        Ok(device)
    }

    /// Handles a control transfer. The transfer buffer starts with the setup
    /// packet followed by the data stage sent by the guest, and is replaced by
    /// the setup packet followed by the response for the guest.
    fn handle_control(
        transfer: &mut UvcTransfer,
        stream: &Arc<Mutex<StreamState>>,
        has_pending_in: &Arc<AtomicBool>,
        job_queue: &Arc<AsyncJobQueue>,
        camera_slot: usize,
    ) -> BackendResult<()> {
        transfer.actual_length = 0;
        let setup = match &transfer.buffer {
            TransferBuffer::Vector(v) => match UsbRequestSetup::read_from_prefix(v) {
                Ok((setup, _)) => setup,
                Err(_) => return Err(BackendError::MalformedBackendTransfer),
            },
            _ => return Err(BackendError::MalformedBackendTransfer),
        };

        let length = setup.length as usize;
        let is_device_to_host =
            setup.get_direction() == ControlRequestDataPhaseTransferDirection::DeviceToHost;
        // `UsbRequestSetup` is packed, so copy the fields out before formatting them.
        let request_type = setup.request_type;
        let request = setup.request;
        let value = setup.value;
        let index = setup.index;
        info!(
            "uvc: ctl bmRequestType=0x{request_type:02x} bRequest=0x{request:02x} \
             wValue=0x{value:04x} wIndex=0x{index:04x} wLength={length}"
        );

        let reply = match setup.get_type() {
            ControlRequestType::Standard => {
                if !is_device_to_host {
                    Reply::Ack
                } else {
                    match setup.request {
                        x if x == StandardControlRequest::GetDescriptor as u8 => {
                            let frames = stream.lock().frames.clone();
                            UvcDevice::handle_get_descriptor(&setup, length, camera_slot, &frames)
                        }
                        x if x == StandardControlRequest::GetStatus as u8 => {
                            Reply::Data(vec![0u8; 2])
                        }
                        x if x == StandardControlRequest::GetInterface as u8 => {
                            Reply::Data(vec![0])
                        }
                        x if x == StandardControlRequest::GetConfiguration as u8 => {
                            Reply::Data(vec![descriptors::CONFIG_VALUE])
                        }
                        _ => Reply::Stall,
                    }
                }
            }
            ControlRequestType::Class => UvcDevice::handle_class_request(
                transfer,
                &setup,
                length,
                is_device_to_host,
                stream,
                has_pending_in,
                job_queue,
                camera_slot,
            ),
            _ => Reply::Stall,
        };

        let data = match reply {
            Reply::Data(data) => data,
            Reply::Ack => {
                transfer.buffer = TransferBuffer::Vector(setup.as_bytes().to_vec());
                return Ok(());
            }
            Reply::Stall => {
                let request = setup.request;
                let value = setup.value;
                let index = setup.index;
                info!(
                    "uvc: stalling unsupported control request bRequest=0x{:02x} value=0x{:04x} \
                     index=0x{:04x}",
                    request, value, index
                );
                transfer.set_status(TransferStatus::Stalled);
                return Ok(());
            }
        };

        let transferred = cmp::min(data.len(), length);
        let mut response = setup.as_bytes().to_vec();
        response.extend_from_slice(&data[..transferred]);
        transfer.actual_length = transferred;
        transfer.buffer = TransferBuffer::Vector(response);
        Ok(())
    }

    /// Handles GET_DESCRIPTOR requests the generic backend layer leaves to the
    /// device driver: device, string, class specific interface and device
    /// qualifier descriptors.
    fn handle_get_descriptor(
        setup: &UsbRequestSetup,
        length: usize,
        camera_slot: usize,
        frames: &[(u16, u16)],
    ) -> Reply {
        let descriptor_type = (setup.value >> 8) as u8;
        let descriptor_index = (setup.value & 0xff) as u8;
        let interface = (setup.index & 0xff) as u8;
        match descriptor_type {
            // DEVICE
            0x01 => Reply::Data(descriptors::device_descriptor(camera_slot).to_vec()),
            // CONFIGURATION: normally answered by the generic backend layer.
            0x02 => {
                let config = descriptors::config_descriptor(frames);
                let count = cmp::min(length, config.len());
                Reply::Data(config[..count].to_vec())
            }
            // STRING: only the language id string, the device carries no
            // strings.
            0x03 => match descriptor_index {
                0 => Reply::Data(vec![0x04, 0x03, 0x09, 0x04]),
                _ => Reply::Stall,
            },
            // CS_INTERFACE: the video driver re-reads the class specific
            // descriptors of its interfaces.
            0x24 => {
                let config = descriptors::config_descriptor(frames);
                let block = descriptors::class_specific_descriptors(&config, interface);
                if block.is_empty() {
                    Reply::Stall
                } else {
                    let count = cmp::min(length, block.len());
                    Reply::Data(block[..count].to_vec())
                }
            }
            _ => {
                let request = setup.request;
                let value = setup.value;
                let index = setup.index;
                info!(
                    "uvc: stalling unsupported descriptor type 0x{:02x} (bRequest=0x{:02x} \
                     value=0x{:04x} index=0x{:04x} length={})",
                    descriptor_type, request, value, index, length
                );
                Reply::Stall
            }
        }
    }

    /// Handles UVC class specific requests, which carry the video streaming
    /// probe and commit negotiation.
    fn handle_class_request(
        transfer: &UvcTransfer,
        setup: &UsbRequestSetup,
        length: usize,
        is_device_to_host: bool,
        stream: &Arc<Mutex<StreamState>>,
        has_pending_in: &Arc<AtomicBool>,
        job_queue: &Arc<AsyncJobQueue>,
        camera_slot: usize,
    ) -> Reply {
        let selector = (setup.value >> 8) as u8;
        let interface = (setup.index & 0xff) as u8;
        let entity = (setup.index >> 8) as u8;
        info!(
            "uvc: class request bRequest=0x{:02x} selector=0x{:02x} interface={} entity={} \
             length={}",
            setup.request, selector, interface, entity, length
        );

        // Only VS_PROBE_CONTROL and VS_COMMIT_CONTROL on the VideoStreaming
        // interface (entity 0) are implemented; stall all VC/entity requests.
        if interface != descriptors::STREAM_INTERFACE || entity != 0 {
            return Reply::Stall;
        }

        match (setup.request, selector, is_device_to_host) {
            (descriptors::request::GET_LEN, descriptors::selector::PROBE, true)
            | (descriptors::request::GET_LEN, descriptors::selector::COMMIT, true) => {
                Reply::Data((descriptors::PROBE_LEN as u16).to_le_bytes().to_vec())
            }
            (descriptors::request::GET_INFO, descriptors::selector::PROBE, true) => {
                // Get and set are supported on the probe control.
                Reply::Data(vec![0x03])
            }
            (descriptors::request::GET_INFO, descriptors::selector::COMMIT, true) => {
                // Only set is supported on the commit control.
                Reply::Data(vec![0x02])
            }
            (descriptors::request::GET_CUR, descriptors::selector::PROBE, true) => {
                Reply::Data(stream.lock().probe.to_vec())
            }
            (descriptors::request::GET_DEF, descriptors::selector::PROBE, true)
            | (descriptors::request::GET_MIN, descriptors::selector::PROBE, true)
            | (descriptors::request::GET_MAX, descriptors::selector::PROBE, true)
            | (descriptors::request::GET_RES, descriptors::selector::PROBE, true) => {
                let guard = stream.lock();
                Reply::Data(descriptors::default_probe(&guard.frames).to_vec())
            }
            (descriptors::request::SET_CUR, descriptors::selector::PROBE, false) => {
                UvcDevice::apply_probe_payload(transfer, length, stream);
                Reply::Ack
            }
            (descriptors::request::SET_CUR, descriptors::selector::COMMIT, false) => {
                // A commit that announces neither a frame size nor a payload is
                // how the host turns streaming off; everything else starts one.
                let sizes = UvcDevice::commit_sizes(transfer, length);
                let streaming =
                    matches!(sizes, Some((frame, payload)) if frame != 0 && payload != 0);
                if !streaming {
                    UvcDevice::stop_stream_inner(stream, has_pending_in, job_queue, camera_slot);
                    info!("uvc: streaming committed=false");
                    return Reply::Ack;
                }

                UvcDevice::apply_probe_payload(transfer, length, stream);
                let (config, max_payload, max_frame, interval) = {
                    let mut guard = stream.lock();
                    let requested_payload = sizes.map(|(_, p)| p).unwrap_or(0) as usize;
                    guard.max_payload = requested_payload
                        .clamp(512, descriptors::MAX_PAYLOAD_TRANSFER_SIZE as usize);
                    guard.committed = true;
                    guard.restart();
                    (
                        guard.current_config(),
                        guard.max_payload,
                        u32::from_le_bytes(guard.probe[18..22].try_into().unwrap_or([0; 4])),
                        u32::from_le_bytes(guard.probe[4..8].try_into().unwrap_or([0; 4])),
                    )
                };
                camera::set_streaming(camera_slot, Some(config));
                info!(
                    "uvc: streaming committed=true {}x{} @ {}fps interval={} max frame={} max payload={}",
                    config.width, config.height, config.fps, interval, max_frame, max_payload
                );
                // If bulk IN transfers were already parked before COMMIT, wake
                // the drain loop (it will stay parked until the first frame).
                UvcDevice::drain_pending_in(stream, has_pending_in, camera_slot);
                Reply::Ack
            }
            _ => Reply::Stall,
        }
    }

    /// Returns the frame and payload sizes announced by a commit control write.
    fn commit_sizes(transfer: &UvcTransfer, length: usize) -> Option<(u32, u32)> {
        let payload = match &transfer.buffer {
            TransferBuffer::Vector(v) => {
                let end = cmp::min(8 + length, v.len());
                v.get(8..end)?
            }
            _ => return None,
        };
        if payload.len() < 26 {
            return None;
        }
        Some((
            u32::from_le_bytes(payload[18..22].try_into().ok()?),
            u32::from_le_bytes(payload[22..26].try_into().ok()?),
        ))
    }

    /// Stores the probe/commit structure sent by the guest, clamped to what
    /// this camera advertises and can deliver.
    fn apply_probe_payload(
        transfer: &UvcTransfer,
        length: usize,
        stream: &Arc<Mutex<StreamState>>,
    ) {
        let payload = match &transfer.buffer {
            TransferBuffer::Vector(v) => {
                let end = cmp::min(8 + length, v.len());
                v.get(8..end).unwrap_or(&[])
            }
            _ => return,
        };

        let mut stream = stream.lock();
        let mut probe = stream.probe;
        let copied = cmp::min(payload.len(), probe.len());
        probe[..copied].copy_from_slice(&payload[..copied]);

        let requested = (
            probe[2],
            probe[3],
            u32::from_le_bytes(probe[4..8].try_into().unwrap_or([0; 4])),
            u32::from_le_bytes(probe[18..22].try_into().unwrap_or([0; 4])),
            u32::from_le_bytes(probe[22..26].try_into().unwrap_or([0; 4])),
            probe[30],
        );
        let max_index = stream.frames.len().max(1) as u8;
        let frame_index = if (1..=max_index).contains(&requested.1) {
            requested.1
        } else {
            max_index
        };
        let (frame_width, frame_height) = stream
            .frames
            .get(frame_index as usize - 1)
            .copied()
            .unwrap_or(descriptors::DEFAULT_FRAMES[descriptors::DEFAULT_FRAMES.len() - 1]);
        let interval = if requested.2 == descriptors::FRAME_INTERVAL_30 {
            descriptors::FRAME_INTERVAL_30
        } else {
            descriptors::FRAME_INTERVAL_60
        };
        probe[2] = 1; // bFormatIndex
        probe[3] = frame_index;
        probe[4..8].copy_from_slice(&interval.to_le_bytes());
        probe[8..18].fill(0); // key frame rate, p frame rate, quality, window, delay
        probe[18..22].copy_from_slice(&(frame_width as u32 * frame_height as u32 * 2).to_le_bytes());
        probe[22..26].copy_from_slice(&descriptors::MAX_PAYLOAD_TRANSFER_SIZE.to_le_bytes());
        probe[26..30].fill(0); // dwClockFrequency
        probe[30] = 0; // bmFramingInfo
        probe[31] = 0x10; // bPreferredVersion
        probe[32] = 0x10; // bMinVersion
        probe[33] = 0x10; // bMaxVersion
        stream.probe = probe;
        stream.restart();
        info!(
            "uvc: probe request format={} frame={} interval={} max frame={} max payload={} \
             framing={:#04x}, stored frame={} ({}x{}) interval={} max frame={} max payload={}",
            requested.0,
            requested.1,
            requested.2,
            requested.3,
            requested.4,
            requested.5,
            frame_index,
            frame_width,
            frame_height,
            u32::from_le_bytes(probe[4..8].try_into().unwrap_or([0; 4])),
            u32::from_le_bytes(probe[18..22].try_into().unwrap_or([0; 4])),
            u32::from_le_bytes(probe[22..26].try_into().unwrap_or([0; 4])),
        );
    }

    /// Drains parked bulk IN transfers while committed data is available, and
    /// leaves remaining transfers parked when idle (no busy-spin).
    fn drain_pending_in(
        stream: &Arc<Mutex<StreamState>>,
        has_pending_in: &Arc<AtomicBool>,
        camera_slot: usize,
    ) {
        loop {
            let ready_transfer = {
                let mut guard = stream.lock();

                // Drop any transfers that were already cancelled while parked.
                while let Some(front) = guard.pending_in.front() {
                    if front.lock().is_none() {
                        guard.pending_in.pop_front();
                    } else {
                        break;
                    }
                }

                if guard.pending_in.is_empty() {
                    has_pending_in.store(false, Ordering::SeqCst);
                    camera::set_pending_in(camera_slot, false);
                    None
                } else if !guard.committed {
                    has_pending_in.store(true, Ordering::SeqCst);
                    camera::set_pending_in(camera_slot, true);
                    None
                } else {
                    // Announce that a transfer is waiting BEFORE checking for a
                    // new frame so we can never race with `store_frame`'s wake.
                    has_pending_in.store(true, Ordering::SeqCst);
                    camera::set_pending_in(camera_slot, true);

                    let have_data = guard.need_zlp
                        || guard.payload_sent > 0
                        || guard.offset < guard.frame.len()
                        || match camera::take_latest_frame_if_newer(camera_slot, guard.frame_seq) {
                            Some((seq, live)) => {
                                guard.frame = live;
                                guard.frame_seq = seq;
                                guard.offset = 0;
                                guard.payload_sent = 0;
                                guard.payload_target = 0;
                                guard.need_zlp = false;
                                guard.fid ^= 1;
                                !guard.frame.is_empty()
                            }
                            None => false,
                        };

                    if !have_data {
                        None
                    } else {
                        let mut taken = None;
                        while let Some(arc_transfer) = guard.pending_in.pop_front() {
                            if let Some(mut transfer) = arc_transfer.lock().take() {
                                if let Err(e) = UvcDevice::fill_bulk_in(&mut transfer, &mut guard) {
                                    error!("uvc: bulk IN transfer failed: {e:#}");
                                    transfer.set_status(TransferStatus::Error);
                                }
                                taken = Some(transfer);
                                break;
                            }
                        }
                        let still_pending = !guard.pending_in.is_empty();
                        has_pending_in.store(still_pending, Ordering::SeqCst);
                        camera::set_pending_in(camera_slot, still_pending);
                        taken
                    }
                }
            };

            match ready_transfer {
                Some(transfer) => {
                    camera::touch_activity(camera_slot);
                    transfer.complete_transfer();
                }
                None => break,
            }
        }
    }

    /// Fills one bulk IN URB respecting UVC 1.1 bulk payload transfer
    /// boundaries: the 2-byte UVC payload header is emitted ONLY at
    /// `payload_sent == 0`, continuation URBs within the same payload carry raw
    /// MJPEG bytes without extra headers, and a 0-byte ZLP is emitted if a
    /// final payload shorter than `max_payload` ends on an exact URB boundary.
    fn fill_bulk_in(transfer: &mut UvcTransfer, stream: &mut StreamState) -> BackendResult<()> {
        transfer.actual_length = 0;
        let buffer_len = match &transfer.buffer {
            TransferBuffer::Vector(v) => v.len(),
            _ => return Err(BackendError::MalformedBackendTransfer),
        };

        if stream.need_zlp {
            stream.need_zlp = false;
            stream.payload_sent = 0;
            stream.payload_target = 0;
            stream.transfers += 1;
            return Ok(());
        }

        let to_write = if stream.payload_sent == 0 {
            if buffer_len < PAYLOAD_HEADER_LEN {
                return Ok(());
            }
            let remaining = stream.frame.len().saturating_sub(stream.offset);
            let max_data = stream.max_payload.saturating_sub(PAYLOAD_HEADER_LEN).max(1);
            let payload_data = cmp::min(remaining, max_data);
            stream.payload_target = PAYLOAD_HEADER_LEN + payload_data;
            let payload_eof = stream.offset + payload_data >= stream.frame.len();
            let mut header_info = stream.fid & 0x01;
            if payload_eof {
                header_info |= 0x02;
            }

            let to_write = cmp::min(buffer_len, stream.payload_target);
            let data_len = to_write - PAYLOAD_HEADER_LEN;
            if let TransferBuffer::Vector(v) = &mut transfer.buffer {
                v[0] = PAYLOAD_HEADER_LEN as u8;
                v[1] = header_info;
                v[PAYLOAD_HEADER_LEN..PAYLOAD_HEADER_LEN + data_len]
                    .copy_from_slice(&stream.frame[stream.offset..stream.offset + data_len]);
            }
            stream.offset += data_len;
            stream.payload_sent = to_write;
            to_write
        } else {
            let payload_rem = stream.payload_target.saturating_sub(stream.payload_sent);
            let to_write = cmp::min(buffer_len, payload_rem);
            if let TransferBuffer::Vector(v) = &mut transfer.buffer {
                v[..to_write].copy_from_slice(&stream.frame[stream.offset..stream.offset + to_write]);
            }
            stream.offset += to_write;
            stream.payload_sent += to_write;
            to_write
        };

        transfer.actual_length = to_write;
        let end_of_frame = stream.offset >= stream.frame.len();
        if stream.payload_sent >= stream.payload_target {
            let hit_max_payload = stream.payload_target >= stream.max_payload;
            if !hit_max_payload && to_write == buffer_len {
                // The URB was completely filled while the payload transfer is
                // shorter than dwMaxPayloadTransferSize; send a ZLP next so the
                // guest driver observes a short transfer ending this payload.
                stream.need_zlp = true;
            } else {
                stream.payload_sent = 0;
                stream.payload_target = 0;
            }
            if end_of_frame {
                stream.frames_sent += 1;
                if stream.frames_sent % 60 == 0 {
                    info!(
                        "uvc: delivered {} frames, last frame {} bytes",
                        stream.frames_sent,
                        stream.frame.len()
                    );
                }
            }
        }

        stream.transfers += 1;
        if stream.transfers <= 8 || stream.transfers % 5000 == 0 {
            info!(
                "uvc: bulk transfer #{} buffer={} actual={} offset={} payload={}/{} fid={} eof={}",
                stream.transfers,
                buffer_len,
                transfer.actual_length,
                stream.offset,
                stream.payload_sent,
                stream.payload_target,
                stream.fid,
                end_of_frame
            );
        }
        Ok(())
    }

    /// Drops any stream the guest may be running and cancels parked bulk IN
    /// transfers.
    fn stop_stream(&self) {
        UvcDevice::stop_stream_inner(
            &self.stream,
            &self.has_pending_in,
            &self.transfer_job_queue,
            self.camera_slot,
        );
    }

    fn stop_stream_inner(
        stream: &Arc<Mutex<StreamState>>,
        has_pending_in: &Arc<AtomicBool>,
        job_queue: &Arc<AsyncJobQueue>,
        camera_slot: usize,
    ) {
        has_pending_in.store(false, Ordering::SeqCst);
        camera::set_streaming(camera_slot, None);
        let parked: Vec<Arc<Mutex<Option<UvcTransfer>>>> = {
            let mut guard = stream.lock();
            guard.committed = false;
            guard.restart();
            guard.pending_in.drain(..).collect()
        };
        for arc_transfer in parked {
            if let Some(mut transfer) = arc_transfer.lock().take() {
                transfer.set_status(TransferStatus::Cancelled);
                let slot = Mutex::new(Some(transfer));
                if let Err(e) = job_queue.queue_job(move || {
                    if let Some(t) = slot.lock().take() {
                        t.complete_transfer();
                    }
                }) {
                    error!("uvc: failed to complete cancelled transfer on stop_stream: {e:#}");
                }
            }
        }
    }
}

impl Drop for UvcDevice {
    fn drop(&mut self) {
        camera::set_frame_wake(self.camera_slot, None);
        self.stop_stream();
    }
}

impl AsRawDescriptor for UvcDevice {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        // The camera has no host file descriptor to wait on.
        -1
    }
}

impl BackendDevice for UvcDevice {
    fn submit_backend_transfer(
        &mut self,
        transfer: BackendTransferType,
    ) -> BackendResult<BackendTransferHandle> {
        let transfer = match transfer {
            BackendTransferType::UvcDevice(transfer) => transfer,
            _ => return Err(BackendError::MalformedBackendTransfer),
        };

        let endpoint = transfer.endpoint;
        let stream = self.stream.clone();
        let has_pending_in = self.has_pending_in.clone();
        let job_queue = self.transfer_job_queue.clone();
        let camera_slot = self.camera_slot;
        let arc_transfer = Arc::new(Mutex::new(Some(transfer)));
        let cancel_handle = UvcTransferHandle {
            weak_transfer: Arc::downgrade(&arc_transfer),
            job_queue: Arc::downgrade(&job_queue),
        };

        match endpoint {
            0 => {
                let job_queue_for_ctrl = job_queue.clone();
                job_queue
                    .queue_job(move || {
                        let mut transfer = match arc_transfer.lock().take() {
                            Some(transfer) => transfer,
                            None => return,
                        };
                        if let Err(e) = UvcDevice::handle_control(
                            &mut transfer,
                            &stream,
                            &has_pending_in,
                            &job_queue_for_ctrl,
                            camera_slot,
                        ) {
                            error!("uvc: control transfer failed: {e:#}");
                            transfer.set_status(TransferStatus::Error);
                        }
                        transfer.complete_transfer();
                    })
                    .map_err(BackendError::QueueAsyncJob)?;
            }
            descriptors::BULK_IN_ENDPOINT => {
                {
                    let mut guard = stream.lock();
                    guard.pending_in.push_back(arc_transfer);
                }
                has_pending_in.store(true, Ordering::SeqCst);
                camera::set_pending_in(camera_slot, true);
                job_queue
                    .queue_job(move || {
                        UvcDevice::drain_pending_in(&stream, &has_pending_in, camera_slot);
                    })
                    .map_err(BackendError::QueueAsyncJob)?;
            }
            _ => {
                error!("uvc: unsupported endpoint 0x{endpoint:02x}");
                return Err(BackendError::MalformedBackendTransfer);
            }
        }

        Ok(BackendTransferHandle::new(cancel_handle))
    }

    fn detach_event_handler(&self, _event_loop: &Arc<EventLoop>) -> BackendResult<()> {
        camera::set_frame_wake(self.camera_slot, None);
        self.stop_stream();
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
    ) -> BackendResult<BackendTransferType> {
        let buffer_len = match &transfer_buffer {
            TransferBuffer::Vector(v) => v.len(),
            _ => 0,
        };
        static BUILD_COUNT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let build_count = BUILD_COUNT.fetch_add(1, Ordering::Relaxed);
        if build_count < 4 || build_count % 2000 == 0 {
            info!("uvc: build bulk transfer #{build_count} ep=0x{ep_addr:02x} buffer={buffer_len}");
        }
        Ok(BackendTransferType::UvcDevice(UvcTransfer::new(
            ep_addr,
            transfer_buffer,
        )))
    }

    fn build_interrupt_transfer(
        &mut self,
        _ep_addr: u8,
        _transfer_buffer: TransferBuffer,
    ) -> BackendResult<BackendTransferType> {
        Err(BackendError::MalformedBackendTransfer)
    }

    fn build_isochronous_transfer(
        &mut self,
        _ep_addr: u8,
        _transfer_buffer: TransferBuffer,
        _packet_lengths: &[u32],
    ) -> BackendResult<BackendTransferType> {
        Err(BackendError::MalformedBackendTransfer)
    }

    fn get_control_transfer_state(&mut self) -> Arc<RwLock<ControlTransferState>> {
        self.control_transfer_state.clone()
    }

    fn get_device_state(&mut self) -> Arc<RwLock<DeviceState>> {
        self.state.clone()
    }

    fn get_active_config_descriptor(&mut self) -> BackendResult<ConfigDescriptorTree> {
        self.get_config_descriptor_by_index(0)
    }

    fn get_config_descriptor(&mut self, config: u8) -> BackendResult<ConfigDescriptorTree> {
        let device_descriptor = self.get_device_descriptor_tree()?;
        if let Some(config_descriptor) = device_descriptor.get_config_descriptor(config) {
            return Ok(config_descriptor.clone());
        }
        Err(BackendError::GetConfigDescriptor(
            UsbUtilError::DescriptorParse,
        ))
    }

    fn get_config_descriptor_by_index(
        &mut self,
        config_index: u8,
    ) -> BackendResult<ConfigDescriptorTree> {
        let device_descriptor = self.get_device_descriptor_tree()?;
        if let Some(config_descriptor) =
            device_descriptor.get_config_descriptor_by_index(config_index)
        {
            return Ok(config_descriptor.clone());
        }
        Err(BackendError::GetConfigDescriptor(
            UsbUtilError::DescriptorParse,
        ))
    }

    fn get_device_descriptor_tree(&mut self) -> BackendResult<DeviceDescriptorTree> {
        let frames = self.stream.lock().frames.clone();
        let mut descbuf = descriptors::device_descriptor(self.camera_slot).to_vec();
        descbuf.extend_from_slice(&descriptors::config_descriptor(&frames));
        parse_usbfs_descriptors(&descbuf).map_err(BackendError::GetDeviceDescriptor)
    }

    fn get_active_configuration(&mut self) -> BackendResult<u8> {
        let descriptor_tree = self.get_device_descriptor_tree()?;
        if let Some(config_descriptor) = descriptor_tree.get_config_descriptor_by_index(0) {
            return Ok(config_descriptor.bConfigurationValue);
        }
        Err(BackendError::GetActiveConfig(UsbUtilError::DescriptorParse))
    }

    fn set_active_configuration(&mut self, config: u8) -> BackendResult<()> {
        if config != 0 && config != descriptors::CONFIG_VALUE {
            error!("uvc: requested configuration {config}, only the default one exists");
            return Err(BackendError::BadBackendProviderState);
        }
        self.stop_stream();
        Ok(())
    }

    fn clear_feature(&mut self, value: u16, index: u16) -> BackendResult<TransferStatus> {
        if value == USB_FEATURE_ENDPOINT_HALT && index == descriptors::BULK_IN_ENDPOINT as u16 {
            info!("uvc: clear halt on bulk IN endpoint, stopping stream");
            self.stop_stream();
        }
        Ok(TransferStatus::Completed)
    }

    fn create_endpoints(&mut self, _config_descriptor: &ConfigDescriptorTree) -> BackendResult<()> {
        let device_state = self.get_device_state();
        let (fail_handle, job_queue) = {
            let state = device_state.read().unwrap();
            (state.fail_handle.clone(), state.job_queue.clone())
        };
        device_state.write().unwrap().endpoints = vec![UsbEndpoint::new(
            fail_handle,
            job_queue,
            1,
            EndpointDirection::DeviceToHost,
            EndpointType::Bulk,
        )];
        Ok(())
    }
}

impl XhciBackendDevice for UvcDevice {
    fn get_backend_type(&self) -> BackendType {
        BackendType::Usb2
    }

    fn get_vid(&self) -> u16 {
        descriptors::VENDOR_ID
    }

    fn get_pid(&self) -> u16 {
        descriptors::PRODUCT_ID
    }

    fn set_address(&mut self, _address: UsbDeviceAddress) {
        // The guest address is meaningful to the xhci layer only.
    }

    fn reset(&mut self) -> BackendResult<()> {
        self.stop_stream();
        Ok(())
    }

    fn get_speed(&self) -> Option<DeviceSpeed> {
        Some(DeviceSpeed::High)
    }

    fn alloc_streams(&self, _ep: u8, _num_streams: u16) -> BackendResult<()> {
        // Bulk endpoints of this camera do not support streams.
        Ok(())
    }

    fn free_streams(&self, _ep: u8) -> BackendResult<()> {
        Ok(())
    }

    fn stop(&mut self) {
        self.stop_stream();
    }
}

/// Creates the virtual camera and wraps it in the backend device enum, ready to
/// be connected to the xhci hub.
pub fn attach_virtual_camera(
    device_state: DeviceState,
    event_loop: Arc<EventLoop>,
    camera_slot: usize,
    camera_id: String,
) -> BackendResult<Arc<Mutex<BackendDeviceType>>> {
    let device = UvcDevice::new(device_state, event_loop, camera_slot, camera_id)?;
    Ok(Arc::new(Mutex::new(BackendDeviceType::UvcDevice(device))))
}
