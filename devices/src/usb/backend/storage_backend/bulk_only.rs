// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! The device's side of the bulk-only transport (USB Mass Storage Class, Bulk-Only Transport 1.0):
//! a command goes out, its data moves, and its status comes in, one command at a time.
//!
//! This is only the order of things. It takes the guest's transfers as they come, and gives them
//! back with what became of them; the ones to be filled from a disc it gives out as [`DiscRead`]s,
//! for someone who may wait for the disc.

use std::cmp;
use std::collections::VecDeque;
use std::mem;

use usb_util::TransferBuffer;
use usb_util::TransferStatus;

use super::cdrom::Answer;
use super::cdrom::CdRom;
use super::cdrom::Sense;
use crate::usb::backend::emulated_transfer::EmulatedTransfer;
use crate::usb::backend::emulated_transfer::PendingTransfer;

const COMMAND_SIGNATURE: u32 = 0x4342_5355;
const STATUS_SIGNATURE: u32 = 0x5342_5355;
const COMMAND_LENGTH: usize = 31;
const STATUS_LENGTH: usize = 13;

const PASSED: u8 = 0;
const FAILED: u8 = 1;
const PHASE_ERROR: u8 = 2;

/// What the guest's command wrapper says.
struct Command {
    tag: u32,
    /// How much data the guest expects to move.
    length: u32,
    to_guest: bool,
    lun: usize,
    cdb: [u8; 16],
}

impl Command {
    /// None when it is not one, or not a meaningful one.
    fn parse(wrapper: &[u8], drives: usize) -> Option<Command> {
        if wrapper.len() != COMMAND_LENGTH {
            return None;
        }
        let word = |at: usize| u32::from_le_bytes(wrapper[at..at + 4].try_into().unwrap());
        let lun = usize::from(wrapper[13] & 0xf);
        let cdb_length = usize::from(wrapper[14] & 0x1f);
        if word(0) != COMMAND_SIGNATURE || lun >= drives || !(1..=16).contains(&cdb_length) {
            return None;
        }
        let mut cdb = [0; 16];
        cdb[..cdb_length].copy_from_slice(&wrapper[15..15 + cdb_length]);
        Some(Command {
            tag: word(4),
            length: word(8),
            to_guest: wrapper[12] & 0x80 != 0,
            lun,
            cdb,
        })
    }
}

struct Status {
    tag: u32,
    /// How much less moved than the guest expected.
    residue: u32,
    status: u8,
}

impl Status {
    fn to_bytes(&self) -> [u8; STATUS_LENGTH] {
        let mut wrapper = [0; STATUS_LENGTH];
        wrapper[..4].copy_from_slice(&STATUS_SIGNATURE.to_le_bytes());
        wrapper[4..8].copy_from_slice(&self.tag.to_le_bytes());
        wrapper[8..12].copy_from_slice(&self.residue.to_le_bytes());
        wrapper[12] = self.status;
        wrapper
    }
}

/// Data on its way to the guest.
struct DataIn {
    lun: usize,
    answer: Answer,
    /// How much the guest still expects: more than there is, and zeroes make up for it.
    expected: u32,
    status: Status,
}

enum Phase {
    /// Waiting for a command.
    Command,
    DataIn(DataIn),
    /// As `DataIn`, while a transfer of it is out as a `DiscRead`.
    Reading(DataIn),
    /// Data from the guest, which no command here has a use for.
    DataOut {
        expected: u32,
        status: Status,
    },
    Status(Status),
    /// What came was not a command. Everything stalls until the guest resets the device, by a
    /// request of the class or by resetting its port.
    Broken,
}

/// A transfer to be filled from a disc. To be handed back to [`BulkOnly::finish_read`].
pub struct DiscRead {
    pub transfer: EmulatedTransfer,
    /// The drive the disc is in.
    pub drive: usize,
    /// Where on the disc, in bytes.
    pub offset: u64,
    /// How much; what the transfer has beyond it stays zeroes.
    pub length: usize,
    generation: u32,
}

/// A transfer that is over, and how it went.
pub type Finished = (EmulatedTransfer, TransferStatus);

pub struct BulkOnly {
    drives: Vec<CdRom>,
    phase: Phase,
    /// The guest's transfers that wait for their turn.
    to_guest: VecDeque<PendingTransfer>,
    from_guest: VecDeque<PendingTransfer>,
    /// Counts the resets, so that a read from before one does not count after it.
    generation: u32,
}

/// The next one nobody has cancelled.
fn take(queue: &mut VecDeque<PendingTransfer>) -> Option<EmulatedTransfer> {
    while let Some(transfer) = queue.pop_front() {
        if let Some(transfer) = transfer.lock().take() {
            return Some(transfer);
        }
    }
    None
}

fn bytes(transfer: &mut EmulatedTransfer) -> &mut [u8] {
    match &mut transfer.buffer {
        TransferBuffer::Vector(buffer) => buffer,
        // `request_transfer_buffer` makes vectors.
        TransferBuffer::Dma(_) => &mut [],
    }
}

impl BulkOnly {
    pub fn new(drives: Vec<CdRom>) -> Self {
        BulkOnly {
            drives,
            phase: Phase::Command,
            to_guest: VecDeque::new(),
            from_guest: VecDeque::new(),
            generation: 0,
        }
    }

    pub fn drives(&self) -> usize {
        self.drives.len()
    }

    /// Forgets the command under way.
    pub fn reset(&mut self) {
        self.phase = Phase::Command;
        self.generation = self.generation.wrapping_add(1);
        for drive in &mut self.drives {
            drive.reset();
        }
    }

    /// Queues a transfer of the guest's; `step` is what moves it.
    pub fn push(&mut self, transfer: PendingTransfer, to_guest: bool) {
        let queue = if to_guest {
            &mut self.to_guest
        } else {
            &mut self.from_guest
        };
        queue.retain(|t| t.lock().is_some());
        queue.push_back(transfer);
    }

    /// Takes every transfer that has not been answered.
    pub fn drain(&mut self) -> Vec<EmulatedTransfer> {
        let mut transfers = Vec::new();
        for queue in [&mut self.to_guest, &mut self.from_guest] {
            transfers.extend(std::iter::from_fn(|| take(queue)));
        }
        transfers
    }

    /// Goes as far as the transfers there are allow. Adds the ones that are over to `finished`;
    /// returns one that has to be filled first, after which there is no going further.
    pub fn step(&mut self, finished: &mut Vec<Finished>) -> Option<DiscRead> {
        loop {
            match mem::replace(&mut self.phase, Phase::Broken) {
                Phase::Command => {
                    let Some(mut transfer) = take(&mut self.from_guest) else {
                        self.phase = Phase::Command;
                        return None;
                    };
                    let wrapper = bytes(&mut transfer);
                    match Command::parse(wrapper, self.drives.len()) {
                        Some(command) => {
                            transfer.actual_length = COMMAND_LENGTH;
                            finished.push((transfer, TransferStatus::Completed));
                            self.phase = self.execute(command);
                        }
                        None => finished.push((transfer, TransferStatus::Stalled)),
                    }
                }
                Phase::DataIn(mut data) => {
                    if self.guest_gave_up() {
                        continue;
                    }
                    let Some(mut transfer) = take(&mut self.to_guest) else {
                        self.phase = Phase::DataIn(data);
                        return None;
                    };
                    let buffer = bytes(&mut transfer);
                    let length = cmp::min(buffer.len(), data.expected as usize);
                    let real = match &mut data.answer {
                        Answer::Data(rest) => {
                            let real = cmp::min(length, rest.len());
                            buffer[..real].copy_from_slice(&rest[..real]);
                            rest.drain(..real);
                            real
                        }
                        Answer::Disc {
                            offset,
                            length: rest,
                        } => {
                            let real = cmp::min(length as u64, *rest) as usize;
                            transfer.actual_length = length;
                            data.expected -= length as u32;
                            data.status.residue -= real as u32;
                            let read = DiscRead {
                                transfer,
                                drive: data.lun,
                                offset: *offset,
                                length: real,
                                generation: self.generation,
                            };
                            *offset += real as u64;
                            *rest -= real as u64;
                            self.phase = Phase::Reading(data);
                            return Some(read);
                        }
                    };
                    transfer.actual_length = length;
                    data.expected -= length as u32;
                    data.status.residue -= real as u32;
                    finished.push((transfer, TransferStatus::Completed));
                    self.phase = Self::after_data_in(data);
                }
                Phase::Reading(data) => {
                    self.phase = Phase::Reading(data);
                    return None;
                }
                Phase::DataOut {
                    mut expected,
                    status,
                } => {
                    let Some(mut transfer) = take(&mut self.from_guest) else {
                        self.phase = Phase::DataOut { expected, status };
                        return None;
                    };
                    let length = cmp::min(bytes(&mut transfer).len(), expected as usize);
                    transfer.actual_length = length;
                    expected -= length as u32;
                    finished.push((transfer, TransferStatus::Completed));
                    self.phase = if expected == 0 {
                        Phase::Status(status)
                    } else {
                        Phase::DataOut { expected, status }
                    };
                }
                Phase::Status(status) => {
                    if self.guest_gave_up() {
                        continue;
                    }
                    let Some(mut transfer) = take(&mut self.to_guest) else {
                        self.phase = Phase::Status(status);
                        return None;
                    };
                    let wrapper = status.to_bytes();
                    let buffer = bytes(&mut transfer);
                    let length = cmp::min(buffer.len(), wrapper.len());
                    buffer[..length].copy_from_slice(&wrapper[..length]);
                    transfer.actual_length = length;
                    finished.push((transfer, TransferStatus::Completed));
                    self.phase = Phase::Command;
                }
                Phase::Broken => {
                    let transfers = self.drain();
                    finished.extend(transfers.into_iter().map(|t| (t, TransferStatus::Stalled)));
                    return None;
                }
            }
        }
    }

    /// Whether the guest sends something while it is its turn to receive. It has given up on the
    /// command without saying so, and the stall it gets makes it do so.
    fn guest_gave_up(&mut self) -> bool {
        self.from_guest.retain(|t| t.lock().is_some());
        !self.from_guest.is_empty()
    }

    fn after_data_in(data: DataIn) -> Phase {
        if data.expected == 0 {
            Phase::Status(data.status)
        } else {
            Phase::DataIn(data)
        }
    }

    /// Runs a command, which leads to moving its data or, without any, to its status.
    fn execute(&mut self, command: Command) -> Phase {
        let drives = self.drives.len();
        let answer = self.drives[command.lun].execute(&command.cdb, drives);
        let mut status = Status {
            tag: command.tag,
            residue: command.length,
            status: if answer.is_some() { PASSED } else { FAILED },
        };
        let answer = answer.unwrap_or(Answer::Data(Vec::new()));
        // There is data, and the guest expects none, or to send some.
        if !answer.is_empty() && (command.length == 0 || !command.to_guest) {
            status.status = PHASE_ERROR;
        }
        if command.length == 0 {
            Phase::Status(status)
        } else if command.to_guest {
            Phase::DataIn(DataIn {
                lun: command.lun,
                answer,
                expected: command.length,
                status,
            })
        } else {
            Phase::DataOut {
                expected: command.length,
                status,
            }
        }
    }

    /// Takes back a read that is done, or failed. The transfer is over either way: how the command
    /// went is for its status to say.
    pub fn finish_read(&mut self, read: DiscRead, ok: bool, finished: &mut Vec<Finished>) {
        finished.push((read.transfer, TransferStatus::Completed));
        if read.generation != self.generation {
            return;
        }
        match mem::replace(&mut self.phase, Phase::Broken) {
            Phase::Reading(mut data) => {
                if !ok {
                    self.drives[data.lun].fail(Sense::READ_ERROR);
                    data.status.status = FAILED;
                    data.status.residue += read.length as u32;
                    data.answer = Answer::Data(Vec::new());
                }
                self.phase = Self::after_data_in(data);
            }
            phase => self.phase = phase,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use sync::Mutex;

    use super::*;

    const IN: bool = true;
    const OUT: bool = false;

    struct Guest {
        device: BulkOnly,
        finished: Vec<Finished>,
        read: Option<DiscRead>,
    }

    fn wrapper(tag: u32, length: u32, to_guest: bool, lun: u8, cdb: &[u8]) -> Vec<u8> {
        let mut wrapper = COMMAND_SIGNATURE.to_le_bytes().to_vec();
        wrapper.extend_from_slice(&tag.to_le_bytes());
        wrapper.extend_from_slice(&length.to_le_bytes());
        wrapper.extend_from_slice(&[u8::from(to_guest) << 7, lun, cdb.len() as u8]);
        wrapper.extend_from_slice(cdb);
        wrapper.resize(COMMAND_LENGTH, 0);
        wrapper
    }

    fn status(tag: u32, residue: u32, status: u8) -> Vec<u8> {
        Status {
            tag,
            residue,
            status,
        }
        .to_bytes()
        .to_vec()
    }

    impl Guest {
        fn new() -> Self {
            Guest {
                device: BulkOnly::new(vec![CdRom::new(0, 1 << 20), CdRom::new(1, 2 << 20)]),
                finished: Vec::new(),
                read: None,
            }
        }

        fn submit(&mut self, to_guest: bool, buffer: Vec<u8>) -> PendingTransfer {
            let transfer = EmulatedTransfer::new(1, TransferBuffer::Vector(buffer));
            let transfer = Arc::new(Mutex::new(Some(transfer)));
            self.device.push(transfer.clone(), to_guest);
            let read = self.device.step(&mut self.finished);
            assert!(self.read.is_none() || read.is_none());
            self.read = self.read.take().or(read);
            transfer
        }

        /// The one transfer that is over.
        fn finished(&mut self) -> (TransferStatus, Vec<u8>) {
            assert_eq!(self.finished.len(), 1);
            let (mut transfer, status) = self.finished.pop().unwrap();
            let length = transfer.actual_length;
            (status, bytes(&mut transfer)[..length].to_vec())
        }

        fn command(&mut self, wrapper: Vec<u8>) {
            self.submit(OUT, wrapper.clone());
            assert!(self.finished() == (TransferStatus::Completed, wrapper));
        }

        fn receive(&mut self, length: usize) -> Vec<u8> {
            self.submit(IN, vec![0; length]);
            let (status, data) = self.finished();
            assert!(status == TransferStatus::Completed);
            data
        }

        /// Fills the read that is out with sevens, or fails it.
        fn read(&mut self, ok: bool) {
            let mut read = self.read.take().unwrap();
            let length = read.length;
            if ok {
                bytes(&mut read.transfer)[..length].fill(7);
            }
            self.device.finish_read(read, ok, &mut self.finished);
            self.read = self.device.step(&mut self.finished);
        }
    }

    #[test]
    fn a_command_without_data_goes_straight_to_its_status() {
        let mut guest = Guest::new();
        guest.command(wrapper(9, 0, false, 0, &[0; 6]));
        assert_eq!(guest.receive(13), status(9, 0, PASSED));
        // And the next.
        guest.command(wrapper(10, 0, true, 1, &[0; 6]));
        assert_eq!(guest.receive(13), status(10, 0, PASSED));
    }

    #[test]
    fn an_answer_shorter_than_expected_is_padded_and_the_residue_says_so() {
        let mut guest = Guest::new();
        guest.command(wrapper(1, 40, true, 0, &[0x12, 0, 0, 0, 40, 0]));
        let data = guest.receive(40);
        assert_eq!(data.len(), 40);
        assert_eq!(data[..2], [0x05, 0x80]);
        assert_eq!(guest.receive(13), status(1, 4, PASSED));
        // One longer than expected is cut.
        guest.command(wrapper(2, 8, true, 0, &[0x12, 0, 0, 0, 40, 0]));
        assert_eq!(guest.receive(8)[..2], [0x05, 0x80]);
        assert_eq!(guest.receive(13), status(2, 0, PASSED));
    }

    #[test]
    fn a_failed_command_moves_its_data_all_the_same() {
        let mut guest = Guest::new();
        guest.command(wrapper(1, 64, true, 0, &[0xff; 6]));
        assert_eq!(guest.receive(64), [0; 64]);
        assert_eq!(guest.receive(13), status(1, 64, FAILED));
        // A write: taken, and not wanted.
        guest.command(wrapper(
            2,
            1024,
            false,
            0,
            &[0x2a, 0, 0, 0, 0, 0, 0, 0, 2, 0],
        ));
        guest.submit(OUT, vec![1; 512]);
        assert!(guest.finished().1 == vec![1; 512]);
        guest.submit(OUT, vec![1; 512]);
        assert!(guest.finished().1 == vec![1; 512]);
        assert_eq!(guest.receive(13), status(2, 1024, FAILED));
        // Each drive has its own sense, and this is the first one's.
        guest.command(wrapper(3, 18, true, 0, &[0x03, 0, 0, 0, 18, 0]));
        assert_eq!(guest.receive(18)[12], 0x20);
        assert_eq!(guest.receive(13), status(3, 0, PASSED));
    }

    #[test]
    fn a_read_goes_out_to_the_disc_transfer_by_transfer() {
        let mut guest = Guest::new();
        guest.command(wrapper(
            5,
            8192,
            true,
            1,
            &[0x28, 0, 0, 0, 0, 3, 0, 0, 4, 0],
        ));
        guest.submit(IN, vec![0; 6000]);
        assert!(guest.finished.is_empty());
        let read = guest.read.as_ref().unwrap();
        assert_eq!((read.drive, read.offset, read.length), (1, 3 * 2048, 6000));
        // The rest is asked for before the first part is there.
        guest.submit(IN, vec![0; 6000]);
        assert!(guest.finished.is_empty());
        guest.read(true);
        assert!(guest.finished().1 == vec![7; 6000]);
        let read = guest.read.as_ref().unwrap();
        assert_eq!((read.offset, read.length), (3 * 2048 + 6000, 2192));
        guest.read(true);
        assert!(guest.finished().1 == vec![7; 2192]);
        assert_eq!(guest.receive(13), status(5, 0, PASSED));
    }

    #[test]
    fn a_disc_that_cannot_be_read_fails_the_command() {
        let mut guest = Guest::new();
        guest.command(wrapper(
            5,
            4096,
            true,
            0,
            &[0x28, 0, 0, 0, 0, 0, 0, 0, 2, 0],
        ));
        guest.submit(IN, vec![0; 2048]);
        guest.read(false);
        assert!(guest.finished().1 == vec![0; 2048]);
        assert_eq!(guest.receive(2048), [0; 2048]);
        assert_eq!(guest.receive(13), status(5, 4096, FAILED));
        guest.command(wrapper(6, 18, true, 0, &[0x03, 0, 0, 0, 18, 0]));
        let sense = guest.receive(18);
        assert_eq!((sense[2], sense[12]), (3, 0x11));
    }

    #[test]
    fn what_is_no_command_stalls_everything_until_a_reset() {
        for bad in [
            vec![0; 31],
            wrapper(1, 0, false, 0, &[0; 6])[..30].to_vec(),
            wrapper(1, 0, false, 2, &[0; 6]), // no such drive
            wrapper(1, 0, false, 0, &[]),
        ] {
            let mut guest = Guest::new();
            guest.submit(OUT, bad);
            assert!(guest.finished().0 == TransferStatus::Stalled);
            guest.submit(IN, vec![0; 13]);
            assert!(guest.finished().0 == TransferStatus::Stalled);
            guest.submit(OUT, wrapper(1, 0, false, 0, &[0; 6]));
            assert!(guest.finished().0 == TransferStatus::Stalled);
            guest.device.reset();
            guest.command(wrapper(2, 0, false, 0, &[0; 6]));
            assert_eq!(guest.receive(13), status(2, 0, PASSED));
        }
    }

    #[test]
    fn a_new_command_in_the_middle_of_one_is_stalled() {
        let mut guest = Guest::new();
        guest.command(wrapper(1, 36, true, 0, &[0x12, 0, 0, 0, 36, 0]));
        guest.submit(OUT, wrapper(2, 0, false, 0, &[0; 6]));
        assert!(guest.finished().0 == TransferStatus::Stalled);
    }

    #[test]
    fn a_read_from_before_a_reset_does_not_count_after_it() {
        let mut guest = Guest::new();
        guest.command(wrapper(
            1,
            2048,
            true,
            0,
            &[0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0],
        ));
        guest.submit(IN, vec![0; 2048]);
        let old = guest.read.take().unwrap();
        guest.device.reset();
        guest.command(wrapper(
            2,
            2048,
            true,
            0,
            &[0x28, 0, 0, 0, 0, 9, 0, 0, 1, 0],
        ));
        guest.submit(IN, vec![0; 2048]);
        guest.device.finish_read(old, false, &mut guest.finished);
        assert!(guest.finished().0 == TransferStatus::Completed);
        assert_eq!(guest.read.as_ref().unwrap().offset, 9 * 2048);
        guest.read(true);
        assert!(guest.finished().1 == vec![7; 2048]);
        assert_eq!(guest.receive(13), status(2, 0, PASSED));
    }

    #[test]
    fn a_cancelled_transfer_is_passed_over() {
        let mut guest = Guest::new();
        let cancelled = guest.submit(IN, vec![0; 13]);
        cancelled.lock().take();
        guest.command(wrapper(1, 0, false, 0, &[0; 6]));
        assert_eq!(guest.receive(13), status(1, 0, PASSED));
    }

    #[test]
    fn data_nobody_expects_is_a_phase_error() {
        let mut guest = Guest::new();
        guest.command(wrapper(1, 0, false, 0, &[0x12, 0, 0, 0, 36, 0]));
        assert_eq!(guest.receive(13), status(1, 0, PHASE_ERROR));
        guest.command(wrapper(2, 36, false, 0, &[0x12, 0, 0, 0, 36, 0]));
        guest.submit(OUT, vec![0; 36]);
        guest.finished();
        assert_eq!(guest.receive(13), status(2, 36, PHASE_ERROR));
    }
}
