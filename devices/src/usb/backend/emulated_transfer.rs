// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

use std::mem;
use std::sync::Arc;
use std::sync::Weak;

use sync::Mutex;
use usb_util::ControlRequestDataPhaseTransferDirection;
use usb_util::TransferBuffer;
use usb_util::TransferStatus;
use usb_util::UsbRequestSetup;
use zerocopy::FromBytes;

use crate::usb::backend::error::Error;
use crate::usb::backend::error::Result;
use crate::usb::backend::transfer::BackendTransfer;
use crate::usb::backend::transfer::BackendTransferType;
use crate::usb::backend::transfer::GenericTransferHandle;
use crate::utils::AsyncJobQueue;

/// A transfer that crosvm answers itself, for a device it emulates.
pub struct EmulatedTransfer {
    pub buffer: TransferBuffer,
    pub actual_length: usize,
    /// The endpoint's address, direction bit included; 0 is the control endpoint.
    pub endpoint: u8,
    status: TransferStatus,
    callback: Option<Box<dyn Fn(EmulatedTransfer) + Send + Sync>>,
}

impl EmulatedTransfer {
    pub fn new(endpoint: u8, buffer: TransferBuffer) -> EmulatedTransfer {
        EmulatedTransfer {
            buffer,
            actual_length: 0,
            endpoint,
            status: TransferStatus::Error,
            callback: None,
        }
    }

    /// Hands the transfer back to the xHCI. Not from inside `submit_backend_transfer` or a cancel:
    /// both are called with the xHCI's side of the transfer locked.
    pub fn complete(mut self, status: TransferStatus) {
        self.status = status;
        if let Some(callback) = self.callback.take() {
            callback(self);
        }
    }

    /// Completes a control transfer with what `handle` makes of its request and of the data stage
    /// that came with it: the bytes of the answer, none for a request without one, or None to
    /// stall.
    pub fn complete_control(
        mut self,
        handle: impl FnOnce(&UsbRequestSetup, &[u8]) -> Option<Vec<u8>>,
    ) {
        let TransferBuffer::Vector(buffer) = &mut self.buffer else {
            return self.complete(TransferStatus::Error);
        };
        let Ok((setup, data)) = UsbRequestSetup::read_from_prefix(buffer) else {
            return self.complete(TransferStatus::Error);
        };
        let status = match handle(&setup, data) {
            Some(mut answer) => {
                if setup.get_direction() == ControlRequestDataPhaseTransferDirection::DeviceToHost {
                    answer.truncate({ setup.length }.into());
                    self.actual_length = answer.len();
                    buffer.truncate(mem::size_of::<UsbRequestSetup>());
                    buffer.append(&mut answer);
                } else {
                    self.actual_length = { setup.length }.into();
                }
                TransferStatus::Completed
            }
            None => TransferStatus::Stalled,
        };
        self.complete(status);
    }
}

impl BackendTransfer for EmulatedTransfer {
    fn status(&self) -> TransferStatus {
        self.status
    }

    fn actual_length(&self) -> usize {
        self.actual_length
    }

    fn buffer(&self) -> &TransferBuffer {
        &self.buffer
    }

    fn set_callback<C: 'static + Fn(BackendTransferType) + Send + Sync>(&mut self, cb: C) {
        self.callback = Some(Box::new(move |t| cb(BackendTransferType::Emulated(t))));
    }
}

/// A submitted transfer, taken out by whichever comes first: its answer or its cancellation.
pub type PendingTransfer = Arc<Mutex<Option<EmulatedTransfer>>>;

pub struct EmulatedTransferHandle {
    pub transfer: Weak<Mutex<Option<EmulatedTransfer>>>,
    pub job_queue: Arc<AsyncJobQueue>,
}

impl GenericTransferHandle for EmulatedTransferHandle {
    fn cancel(&self) -> Result<()> {
        let transfer = self
            .transfer
            .upgrade()
            .and_then(|t| t.lock().take())
            .ok_or(Error::TransferHandleAlreadyComplete)?;
        let transfer = Mutex::new(Some(transfer));
        self.job_queue
            .queue_job(move || {
                let transfer = transfer.lock().take();
                if let Some(transfer) = transfer {
                    transfer.complete(TransferStatus::Cancelled);
                }
            })
            .map_err(Error::QueueAsyncJob)
    }
}
