// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! What an optical drive answers to SCSI commands (SPC, MMC). It only knows the size of its disc:
//! what it holds is for the caller to read, when an answer says where.

use std::cmp;

/// The size of a block, on every disc of data.
pub const BLOCK_SIZE: u32 = 2048;

/// Above it the disc cannot be a CD (80 minutes at 75 blocks a second), so it is a DVD.
const CD_MAX_BLOCKS: u32 = 80 * 60 * 75;

const TEST_UNIT_READY: u8 = 0x00;
const REQUEST_SENSE: u8 = 0x03;
const INQUIRY: u8 = 0x12;
const MODE_SENSE_6: u8 = 0x1a;
const START_STOP_UNIT: u8 = 0x1b;
const PREVENT_ALLOW_MEDIUM_REMOVAL: u8 = 0x1e;
const READ_CAPACITY_10: u8 = 0x25;
const READ_10: u8 = 0x28;
const SEEK_10: u8 = 0x2b;
const VERIFY_10: u8 = 0x2f;
const SYNCHRONIZE_CACHE_10: u8 = 0x35;
const READ_TOC: u8 = 0x43;
const GET_CONFIGURATION: u8 = 0x46;
const GET_EVENT_STATUS_NOTIFICATION: u8 = 0x4a;
const READ_DISC_INFORMATION: u8 = 0x51;
const MODE_SENSE_10: u8 = 0x5a;
const REPORT_LUNS: u8 = 0xa0;
const READ_12: u8 = 0xa8;
const READ_DVD_STRUCTURE: u8 = 0xad;
const SET_CD_SPEED: u8 = 0xbb;
const MECHANISM_STATUS: u8 = 0xbd;

const PERIPHERAL_TYPE_CDROM: u8 = 0x05;
const PROFILE_CD_ROM: u16 = 0x0008;
const PROFILE_DVD_ROM: u16 = 0x0010;
/// Where the blocks of a DVD start being counted from.
const DVD_FIRST_SECTOR: u32 = 0x30000;
/// The event class GET EVENT STATUS NOTIFICATION reports, and its bit in the class masks.
const EVENT_CLASS_MEDIA: u8 = 4;
const EVENT_MASK_MEDIA: u8 = 1 << EVENT_CLASS_MEDIA;
/// The sole track: data, recorded uninterrupted; with Q channel position information.
const TRACK_ADR_CONTROL: u8 = 0x14;
/// A tray, that can be ejected, and locked.
const MECHANISM: u8 = 1 << 5 | 1 << 3 | 1;

/// Why the last command failed.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Sense {
    key: u8,
    code: u8,
    qualifier: u8,
}

impl Sense {
    const fn new(key: u8, code: u8, qualifier: u8) -> Self {
        Sense {
            key,
            code,
            qualifier,
        }
    }

    const NONE: Sense = Sense::new(0, 0, 0);
    /// Medium not present, tray open.
    const NO_MEDIUM: Sense = Sense::new(0x02, 0x3a, 0x02);
    /// Unrecovered read error.
    pub const READ_ERROR: Sense = Sense::new(0x03, 0x11, 0x00);
    /// Invalid command operation code.
    const UNKNOWN_COMMAND: Sense = Sense::new(0x05, 0x20, 0x00);
    /// Logical block address out of range.
    const OUT_OF_RANGE: Sense = Sense::new(0x05, 0x21, 0x00);
    /// Invalid field in CDB.
    const INVALID_FIELD: Sense = Sense::new(0x05, 0x24, 0x00);
    /// Cannot read medium, incompatible format.
    const INCOMPATIBLE_MEDIUM: Sense = Sense::new(0x05, 0x30, 0x02);
    /// Saving parameters not supported.
    const NO_SAVED_PAGES: Sense = Sense::new(0x05, 0x39, 0x00);
    /// Medium removal prevented.
    const REMOVAL_PREVENTED: Sense = Sense::new(0x05, 0x53, 0x02);
}

/// What a command that succeeds sends back.
#[derive(Debug, PartialEq, Eq)]
pub enum Answer {
    Data(Vec<u8>),
    /// `length` bytes of the disc, from byte `offset`.
    Disc {
        offset: u64,
        length: u64,
    },
}

impl Answer {
    fn none() -> Self {
        Answer::Data(Vec::new())
    }

    pub fn is_empty(&self) -> bool {
        match self {
            Answer::Data(data) => data.is_empty(),
            Answer::Disc { length, .. } => *length == 0,
        }
    }
}

#[derive(Copy, Clone)]
enum MediaEvent {
    New = 2,
    Removed = 3,
}

/// One drive, with a disc in it.
pub struct CdRom {
    /// The size of the disc.
    blocks: u32,
    /// Its number among the drives of the device.
    lun: u8,
    /// Whether the disc is in the drive. A guest can eject it, and take it back in; the VM starts
    /// with it.
    loaded: bool,
    /// Whether the guest keeps the disc from being ejected.
    locked: bool,
    event: Option<MediaEvent>,
    sense: Sense,
}

fn be16(bytes: &[u8]) -> u16 {
    u16::from_be_bytes([bytes[0], bytes[1]])
}

fn be32(bytes: &[u8]) -> u32 {
    u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
}

/// `address` as minute, second and frame, which a disc starts two seconds before block 0.
fn minute_second_frame(address: u32) -> [u8; 3] {
    let frames = address.saturating_add(150);
    let minutes = cmp::min(frames / (60 * 75), 0xff);
    [minutes as u8, (frames / 75 % 60) as u8, (frames % 75) as u8]
}

impl CdRom {
    /// The drive numbered `lun`, with a disc of `length` bytes.
    pub fn new(lun: u8, length: u64) -> Self {
        CdRom {
            blocks: length
                .div_ceil(BLOCK_SIZE.into())
                .try_into()
                .unwrap_or(u32::MAX),
            lun,
            loaded: true,
            locked: false,
            event: None,
            sense: Sense::NONE,
        }
    }

    /// The bus was reset: what the guest had asked of the drive is over.
    pub fn reset(&mut self) {
        self.locked = false;
        self.sense = Sense::NONE;
    }

    /// Records why a command failed whose answer had already started.
    pub fn fail(&mut self, sense: Sense) {
        self.sense = sense;
    }

    /// Runs command `cdb` of a device with `drives` drives. None when it failed; REQUEST SENSE
    /// says why.
    pub fn execute(&mut self, cdb: &[u8; 16], drives: usize) -> Option<Answer> {
        if cdb[0] == REQUEST_SENSE {
            return Some(self.request_sense(cdb));
        }
        match self.run(cdb, drives) {
            Ok(answer) => {
                self.sense = Sense::NONE;
                Some(answer)
            }
            Err(sense) => {
                self.sense = sense;
                None
            }
        }
    }

    fn run(&mut self, cdb: &[u8; 16], drives: usize) -> Result<Answer, Sense> {
        // Each with the most the guest has room for.
        let (data, room) = match cdb[0] {
            TEST_UNIT_READY => {
                self.disc()?;
                return Ok(Answer::none());
            }
            READ_10 => return self.read(be32(&cdb[2..]), be16(&cdb[7..]).into()),
            READ_12 => return self.read(be32(&cdb[2..]), be32(&cdb[6..])),
            // There is nothing to move, to compare with or to write out.
            SEEK_10 | VERIFY_10 | SYNCHRONIZE_CACHE_10 | SET_CD_SPEED => {
                return Ok(Answer::none());
            }
            START_STOP_UNIT => {
                self.start_stop(cdb[4])?;
                return Ok(Answer::none());
            }
            PREVENT_ALLOW_MEDIUM_REMOVAL => {
                self.locked = cdb[4] & 1 != 0;
                return Ok(Answer::none());
            }
            INQUIRY => (self.inquiry(cdb)?, be16(&cdb[3..]).into()),
            MODE_SENSE_6 => (self.mode_sense(cdb, 4)?, cdb[4].into()),
            MODE_SENSE_10 => (self.mode_sense(cdb, 8)?, be16(&cdb[7..]).into()),
            READ_CAPACITY_10 => {
                let last = self.disc()?.saturating_sub(1);
                let data = [last.to_be_bytes(), BLOCK_SIZE.to_be_bytes()].concat();
                (data, u32::MAX)
            }
            READ_TOC => (self.read_toc(cdb)?, be16(&cdb[7..]).into()),
            GET_CONFIGURATION => (self.configuration(cdb)?, be16(&cdb[7..]).into()),
            GET_EVENT_STATUS_NOTIFICATION => (self.event_status(cdb)?, be16(&cdb[7..]).into()),
            READ_DISC_INFORMATION => (self.disc_information(cdb)?, be16(&cdb[7..]).into()),
            READ_DVD_STRUCTURE => (self.dvd_structure(cdb)?, be16(&cdb[8..]).into()),
            // Idle, no changer.
            MECHANISM_STATUS => (vec![0; 8], be16(&cdb[8..]).into()),
            REPORT_LUNS => {
                let mut data = vec![0; 8];
                data[..4].copy_from_slice(&(drives as u32 * 8).to_be_bytes());
                for lun in 0..drives {
                    data.extend_from_slice(&[0, lun as u8, 0, 0, 0, 0, 0, 0]);
                }
                (data, be32(&cdb[6..]))
            }
            _ => return Err(Sense::UNKNOWN_COMMAND),
        };
        let mut data = data;
        data.truncate(room.try_into().unwrap_or(usize::MAX));
        Ok(Answer::Data(data))
    }

    /// The size of the disc, for the commands that need one in the drive.
    fn disc(&self) -> Result<u32, Sense> {
        if self.loaded {
            Ok(self.blocks)
        } else {
            Err(Sense::NO_MEDIUM)
        }
    }

    fn is_dvd(&self) -> bool {
        self.blocks > CD_MAX_BLOCKS
    }

    fn read(&self, start: u32, count: u32) -> Result<Answer, Sense> {
        let end = u64::from(start) + u64::from(count);
        if end > self.disc()?.into() {
            return Err(Sense::OUT_OF_RANGE);
        }
        Ok(Answer::Disc {
            offset: u64::from(start) * u64::from(BLOCK_SIZE),
            length: u64::from(count) * u64::from(BLOCK_SIZE),
        })
    }

    fn start_stop(&mut self, action: u8) -> Result<(), Sense> {
        let load_eject = action & 2 != 0;
        let start = action & 1 != 0;
        // A power condition, or the motor: neither is anything here.
        if action & 0xf0 != 0 || !load_eject || start == self.loaded {
            return Ok(());
        }
        if !start && self.locked {
            return Err(Sense::REMOVAL_PREVENTED);
        }
        self.loaded = start;
        self.event = Some(if start {
            MediaEvent::New
        } else {
            MediaEvent::Removed
        });
        Ok(())
    }

    fn request_sense(&mut self, cdb: &[u8; 16]) -> Answer {
        let sense = std::mem::take(&mut self.sense);
        let mut data = if cdb[1] & 1 != 0 {
            // Descriptor format, with no descriptor.
            vec![0x72, sense.key, sense.code, sense.qualifier, 0, 0, 0, 0]
        } else {
            let mut data = vec![0; 18];
            data[0] = 0x70;
            data[2] = sense.key;
            data[7] = 10; // bytes that follow
            data[12] = sense.code;
            data[13] = sense.qualifier;
            data
        };
        data.truncate(cdb[4].into());
        Answer::Data(data)
    }

    fn inquiry(&self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        let page = cdb[2];
        if cdb[1] & 1 == 0 {
            if page != 0 {
                return Err(Sense::INVALID_FIELD);
            }
            let mut data = vec![
                PERIPHERAL_TYPE_CDROM,
                0x80, // removable
                0x05, // SPC-3
                0x02, // the format of this
                31,   // bytes that follow
                0,
                0,
                0,
            ];
            data.extend_from_slice(b"CROSVM  ");
            data.extend_from_slice(b"USB CD-ROM      ");
            data.extend_from_slice(b"1.0 ");
            return Ok(data);
        }
        // Drives of one device have to tell themselves apart.
        let serial = format!("{:012}", u32::from(self.lun) + 1);
        let body = match page {
            // The pages there are.
            0x00 => vec![0x00, 0x80, 0x83],
            // Unit serial number.
            0x80 => serial.into_bytes(),
            // Device identification: in ASCII, by vendor, of the logical unit.
            0x83 => {
                let id = format!("CROSVM  USB CD-ROM {}", serial);
                let mut body = vec![0x02, 0x01, 0, id.len() as u8];
                body.extend_from_slice(id.as_bytes());
                body
            }
            _ => return Err(Sense::INVALID_FIELD),
        };
        let mut data = vec![PERIPHERAL_TYPE_CDROM, page, 0, body.len() as u8];
        data.extend(body);
        Ok(data)
    }

    /// The mode pages asked for behind a header of `header` bytes, which is what the two sizes of
    /// the command differ in.
    fn mode_sense(&self, cdb: &[u8; 16], header: usize) -> Result<Vec<u8>, Sense> {
        const ERROR_RECOVERY: u8 = 0x01;
        const CAPABILITIES: u8 = 0x2a;
        const ALL_PAGES: u8 = 0x3f;
        let wanted = cdb[2] & 0x3f;
        // Of the page controls, current and default are the same, and nothing can be changed.
        let changeable = match cdb[2] >> 6 {
            1 => true,
            3 => return Err(Sense::NO_SAVED_PAGES),
            _ => false,
        };
        let mut data = vec![0; header];
        for page in [ERROR_RECOVERY, CAPABILITIES] {
            if wanted != page && wanted != ALL_PAGES {
                continue;
            }
            let mut body = match page {
                ERROR_RECOVERY => vec![0; 10],
                _ => {
                    let mut body = vec![0; 20];
                    body[0] = 0x3f; // reads CD-R, CD-RW, method 2, DVD-ROM, DVD-R, DVD-RAM
                    body[2] = 0x70; // mode 2 form 1 and 2, multisession
                    body[4] = MECHANISM | u8::from(self.locked) << 1;
                    // Speed in KB/s, of old: the most and the current one. Then the buffer's.
                    let speed = (24u16 * 1385).to_be_bytes();
                    body[6..8].copy_from_slice(&speed);
                    body[10..12].copy_from_slice(&2048u16.to_be_bytes());
                    body[12..14].copy_from_slice(&speed);
                    body
                }
            };
            if changeable {
                body.fill(0);
            }
            data.extend_from_slice(&[page, body.len() as u8]);
            data.append(&mut body);
        }
        if data.len() == header {
            return Err(Sense::INVALID_FIELD);
        }
        // The header is this length, of what follows it, and zeroes: no block descriptors.
        if header == 4 {
            data[0] = (data.len() - 1) as u8;
        } else {
            let length = (data.len() - 2) as u16;
            data[..2].copy_from_slice(&length.to_be_bytes());
        }
        Ok(data)
    }

    /// The table of contents: one session, whose one track is the disc.
    fn read_toc(&self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        const LEAD_OUT: u8 = 0xaa;
        let blocks = self.disc()?;
        let msf = cdb[1] & 2 != 0;
        let start = cdb[6];
        // Where the format was before MMC.
        let format = match cdb[2] & 0xf {
            0 => cdb[9] >> 6,
            format => format,
        };
        let address = |block: u32| {
            if msf {
                let [m, s, f] = minute_second_frame(block);
                [0, m, s, f]
            } else {
                block.to_be_bytes()
            }
        };
        let mut data = vec![0, 0, 1, 1];
        let mut track = |number: u8, block: u32| {
            data.extend_from_slice(&[0, TRACK_ADR_CONTROL, number, 0]);
            data.extend_from_slice(&address(block));
        };
        match format {
            0 => {
                if start > 1 && start != LEAD_OUT {
                    return Err(Sense::INVALID_FIELD);
                }
                if start <= 1 {
                    track(1, 0);
                }
                track(LEAD_OUT, blocks);
            }
            // The first track of the last session.
            1 => track(1, 0),
            // As recorded in the lead-in.
            2 => {
                let [m, s, f] = minute_second_frame(blocks);
                for (point, position) in [
                    (0xa0, [1, 0, 0]), // the first track, and the type of the disc
                    (0xa1, [1, 0, 0]), // the last track
                    (0xa2, [m, s, f]), // the lead-out
                    (1, minute_second_frame(0)),
                ] {
                    data.extend_from_slice(&[1, TRACK_ADR_CONTROL, 0, point, 0, 0, 0, 0]);
                    data.extend_from_slice(&position);
                }
            }
            _ => return Err(Sense::INVALID_FIELD),
        }
        let length = (data.len() - 2) as u16;
        data[..2].copy_from_slice(&length.to_be_bytes());
        Ok(data)
    }

    /// The features of the drive: what it can do, and what it can with this disc.
    fn configuration(&self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        const PERSISTENT_AND_CURRENT: u8 = 3;
        let cd = self.loaded && !self.is_dvd();
        let dvd = self.loaded && self.is_dvd();
        let profile = |number: u16, current: bool| {
            let [high, low] = number.to_be_bytes();
            [high, low, current.into(), 0]
        };
        let block_size = BLOCK_SIZE.to_be_bytes();
        // Number, the flags that say whether it applies now, and what else there is to it.
        let features: [(u16, u8, Vec<u8>); 6] = [
            // The profiles.
            (
                0x0000,
                PERSISTENT_AND_CURRENT,
                [profile(PROFILE_DVD_ROM, dvd), profile(PROFILE_CD_ROM, cd)].concat(),
            ),
            // Core: attached over USB.
            (0x0001, PERSISTENT_AND_CURRENT, vec![0, 0, 0, 8]),
            // Removable medium.
            (0x0003, PERSISTENT_AND_CURRENT, vec![MECHANISM, 0, 0, 0]),
            // Random readable, so many blocks at a time.
            (
                0x0010,
                self.loaded.into(),
                [block_size, [0, if self.is_dvd() { 16 } else { 1 }, 0, 0]].concat(),
            ),
            // CD read.
            (0x001e, cd.into(), vec![0, 0, 0, 0]),
            // DVD read.
            (0x001f, dvd.into(), vec![]),
        ];
        let start = be16(&cdb[2..]);
        let mut data = vec![0; 8];
        if dvd || cd {
            let current = if dvd { PROFILE_DVD_ROM } else { PROFILE_CD_ROM };
            data[6..].copy_from_slice(&current.to_be_bytes());
        }
        for (number, flags, body) in features {
            let wanted = match cdb[1] & 3 {
                0 => number >= start,
                1 => number >= start && flags & 1 != 0,
                2 => number == start,
                _ => return Err(Sense::INVALID_FIELD),
            };
            if wanted {
                data.extend_from_slice(&number.to_be_bytes());
                data.extend_from_slice(&[flags, body.len() as u8]);
                data.extend(body);
            }
        }
        let length = (data.len() - 4) as u32;
        data[..4].copy_from_slice(&length.to_be_bytes());
        Ok(data)
    }

    /// Whether the disc went or came, for a guest that asks now and then; it cannot wait for it.
    fn event_status(&mut self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        const NO_EVENT_AVAILABLE: u8 = 0x80;
        if cdb[1] & 1 == 0 {
            return Err(Sense::INVALID_FIELD);
        }
        if cdb[4] & EVENT_MASK_MEDIA == 0 {
            return Ok(vec![0, 0, NO_EVENT_AVAILABLE, EVENT_MASK_MEDIA]);
        }
        let event = self.event.take().map_or(0, |event| event as u8);
        let status = if self.loaded { 2 } else { 1 }; // medium present, tray open
        Ok(vec![
            0,
            4,
            EVENT_CLASS_MEDIA,
            EVENT_MASK_MEDIA,
            event,
            status,
            0,
            0,
        ])
    }

    fn disc_information(&self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        self.disc()?;
        if cdb[1] & 7 != 0 {
            return Err(Sense::INVALID_FIELD);
        }
        let mut data = vec![0; 34];
        data[1] = 32; // bytes that follow
        data[2] = 0x0e; // the last session is complete, and so is the disc
        data[3] = 1; // first track
        data[4] = 1; // sessions
        data[5] = 1; // first track of the last session
        data[6] = 1; // last track of the last session
        data[7] = 0x20; // unrestricted use
        Ok(data)
    }

    fn dvd_structure(&self, cdb: &[u8; 16]) -> Result<Vec<u8>, Sense> {
        const STRUCTURES: [(u8, u16); 3] = [(0x00, 2048), (0x01, 4), (0x04, 2048)];
        let blocks = self.disc()?;
        if !self.is_dvd() {
            return Err(Sense::INCOMPATIBLE_MEDIUM);
        }
        // Of a DVD, not of a Blu-ray disc; the first layer is the only one.
        if cdb[1] & 0xf != 0 || cdb[6] != 0 {
            return Err(Sense::INVALID_FIELD);
        }
        let mut data = vec![0; 4];
        match cdb[7] {
            // Which of them there are.
            0xff => {
                for (format, length) in STRUCTURES {
                    data.extend_from_slice(&[format, 0x40]); // readable
                    data.extend_from_slice(&(length + 4).to_be_bytes());
                }
            }
            format => {
                let (_, length) = STRUCTURES
                    .into_iter()
                    .find(|(f, _)| *f == format)
                    .ok_or(Sense::INVALID_FIELD)?;
                data.resize(4 + usize::from(length), 0);
                if format == 0 {
                    // The physical format: a DVD-ROM of 12 cm, no maximum rate, one layer of
                    // pits, and the sectors it spans. The rest, copyright and manufacturing, is
                    // zeroes: neither protected nor of a region.
                    let end = DVD_FIRST_SECTOR.saturating_add(blocks - 1);
                    data[4..7].copy_from_slice(&[0x01, 0x0f, 0x01]);
                    data[8..12].copy_from_slice(&DVD_FIRST_SECTOR.to_be_bytes());
                    data[12..16].copy_from_slice(&cmp::min(end, 0xff_ffff).to_be_bytes());
                }
            }
        }
        let length = (data.len() - 2) as u16;
        data[..2].copy_from_slice(&length.to_be_bytes());
        Ok(data)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CD: u64 = 300 << 20;
    const DVD: u64 = 5 << 30;

    fn cdb(bytes: &[u8]) -> [u8; 16] {
        let mut cdb = [0; 16];
        cdb[..bytes.len()].copy_from_slice(bytes);
        cdb
    }

    fn data(drive: &mut CdRom, command: &[u8]) -> Vec<u8> {
        match drive.execute(&cdb(command), 1) {
            Some(Answer::Data(data)) => data,
            other => panic!("{:x?}: {:?}, {:?}", command, other, drive.sense),
        }
    }

    fn failure(drive: &mut CdRom, command: &[u8]) -> [u8; 3] {
        assert_eq!(drive.execute(&cdb(command), 1), None, "{:x?}", command);
        let sense = data(drive, &[REQUEST_SENSE, 0, 0, 0, 252]);
        assert_eq!(sense.len(), 18);
        // Told once.
        assert_eq!(data(drive, &[REQUEST_SENSE, 0, 0, 0, 252])[2], 0);
        [sense[2], sense[12], sense[13]]
    }

    #[test]
    fn it_is_a_removable_cdrom() {
        let mut drive = CdRom::new(1, CD);
        let inquiry = data(&mut drive, &[INQUIRY, 0, 0, 0, 255]);
        assert_eq!(inquiry.len(), 36);
        assert_eq!(inquiry[..2], [0x05, 0x80]);
        assert_eq!(usize::from(inquiry[4]) + 5, inquiry.len());
        assert_eq!(data(&mut drive, &[INQUIRY, 0, 0, 0, 5]).len(), 5);
        assert_eq!(
            data(&mut drive, &[INQUIRY, 1, 0x80, 0, 255])[4..],
            *b"000000000002"
        );
        for page in [0x00, 0x80, 0x83] {
            let vpd = data(&mut drive, &[INQUIRY, 1, page, 0, 255]);
            assert_eq!(usize::from(vpd[3]) + 4, vpd.len());
        }
        assert_eq!(
            failure(&mut drive, &[INQUIRY, 1, 0xb0, 0, 255]),
            [5, 0x24, 0]
        );
    }

    #[test]
    fn reads_are_in_blocks_of_2048_and_end_with_the_disc() {
        // One byte into its last block.
        let mut drive = CdRom::new(0, 10 * 2048 + 1);
        let capacity = data(&mut drive, &[READ_CAPACITY_10]);
        assert_eq!(capacity, [0, 0, 0, 10, 0, 0, 8, 0]);
        assert_eq!(
            drive.execute(&cdb(&[READ_10, 0, 0, 0, 0, 9, 0, 0, 2]), 1),
            Some(Answer::Disc {
                offset: 9 * 2048,
                length: 4096
            })
        );
        assert_eq!(
            drive.execute(&cdb(&[READ_12, 0, 0, 0, 0, 0, 0, 0, 0, 11]), 1),
            Some(Answer::Disc {
                offset: 0,
                length: 11 * 2048
            })
        );
        assert_eq!(
            failure(&mut drive, &[READ_10, 0, 0, 0, 0, 10, 0, 0, 2]),
            [5, 0x21, 0]
        );
        // The last block of all there can be.
        let read = [READ_12, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff];
        assert_eq!(failure(&mut drive, &read), [5, 0x21, 0]);
    }

    #[test]
    fn a_disc_past_4_gib_is_read_where_it_is() {
        let mut drive = CdRom::new(0, DVD);
        let [a, b, c, d] = (3u32 << 20 >> 1).to_be_bytes();
        assert_eq!(
            drive.execute(&cdb(&[READ_10, 0, a, b, c, d, 0, 0, 1]), 1),
            Some(Answer::Disc {
                offset: 3 << 30,
                length: 2048
            })
        );
        let capacity = data(&mut drive, &[READ_CAPACITY_10]);
        assert_eq!(be32(&capacity) as u64 + 1, DVD / 2048);
    }

    #[test]
    fn the_table_of_contents_is_one_data_track() {
        let mut drive = CdRom::new(0, 1000 * 2048);
        let toc = data(&mut drive, &[READ_TOC, 0, 0, 0, 0, 0, 0, 1, 0]);
        assert_eq!(
            toc,
            [0, 18, 1, 1, 0, 0x14, 1, 0, 0, 0, 0, 0, 0, 0x14, 0xaa, 0, 0, 0, 3, 0xe8]
        );
        // Block 1000 is 15 seconds and 25 frames from the start.
        let toc = data(&mut drive, &[READ_TOC, 2, 0, 0, 0, 0, 0xaa, 1, 0]);
        assert_eq!(toc, [0, 10, 1, 1, 0, 0x14, 0xaa, 0, 0, 0, 15, 25]);
        let sessions = data(&mut drive, &[READ_TOC, 0, 1, 0, 0, 0, 0, 1, 0]);
        assert_eq!(sessions, [0, 10, 1, 1, 0, 0x14, 1, 0, 0, 0, 0, 0]);
        // The same, asked for as before MMC.
        let before = data(&mut drive, &[READ_TOC, 0, 0, 0, 0, 0, 0, 1, 0, 0x40]);
        assert_eq!(before, sessions);
        let raw = data(&mut drive, &[READ_TOC, 2, 2, 0, 0, 0, 0, 1, 0]);
        assert_eq!(raw.len(), 4 + 4 * 11);
        assert_eq!(raw[4 + 3 * 11..], [1, 0x14, 0, 1, 0, 0, 0, 0, 0, 2, 0]);
        // Room for the header only, which is how its size is asked for.
        let header = data(&mut drive, &[READ_TOC, 0, 0, 0, 0, 0, 0, 0, 4]);
        assert_eq!(header, [0, 18, 1, 1]);
    }

    #[test]
    fn the_disc_is_a_cd_or_a_dvd_by_its_size() {
        for (length, profile) in [(CD, PROFILE_CD_ROM), (DVD, PROFILE_DVD_ROM)] {
            let mut drive = CdRom::new(0, length);
            let all = data(&mut drive, &[GET_CONFIGURATION, 0, 0, 0, 0, 0, 0, 1, 0]);
            assert_eq!(be32(&all) as usize + 4, all.len());
            assert_eq!(be16(&all[6..]), profile);
            // Every feature is as long as it says.
            let mut numbers = vec![];
            let mut rest = &all[8..];
            while !rest.is_empty() {
                numbers.push(be16(rest));
                assert_eq!(rest[3] % 4, 0);
                rest = &rest[4 + usize::from(rest[3])..];
            }
            assert_eq!(numbers, [0x00, 0x01, 0x03, 0x10, 0x1e, 0x1f]);
            let current = data(&mut drive, &[GET_CONFIGURATION, 1, 0, 0x1e, 0, 0, 0, 1, 0]);
            let read = if length == CD { 0x1e } else { 0x1f };
            assert_eq!(be16(&current[8..]), read);
            let one = data(&mut drive, &[GET_CONFIGURATION, 2, 0, 3, 0, 0, 0, 1, 0]);
            assert_eq!(one.len(), 16);
            let structure = [READ_DVD_STRUCTURE, 0, 0, 0, 0, 0, 0, 0, 0x10, 0];
            if length == CD {
                assert_eq!(failure(&mut drive, &structure), [5, 0x30, 2]);
            } else {
                let physical = data(&mut drive, &structure);
                assert_eq!(physical.len(), 2052);
                assert_eq!(be16(&physical), 2050);
                let end = be32(&physical[12..]);
                assert_eq!(end - DVD_FIRST_SECTOR + 1, (DVD / 2048) as u32);
            }
        }
    }

    #[test]
    fn mode_pages_say_how_long_they_are() {
        let mut drive = CdRom::new(0, CD);
        let short = data(&mut drive, &[MODE_SENSE_6, 0, 0x2a, 0, 255]);
        assert_eq!(usize::from(short[0]) + 1, short.len());
        assert_eq!(short[4..6], [0x2a, 20]);
        let long = data(&mut drive, &[MODE_SENSE_10, 0, 0x2a, 0, 0, 0, 0, 1, 0]);
        assert_eq!(usize::from(be16(&long)) + 2, long.len());
        assert_eq!(long[8..], short[4..]);
        let all = data(&mut drive, &[MODE_SENSE_10, 0, 0x3f, 0, 0, 0, 0, 1, 0]);
        assert_eq!(all.len(), 8 + 12 + 22);
        assert_eq!(
            failure(&mut drive, &[MODE_SENSE_6, 0, 0x08, 0, 255]),
            [5, 0x24, 0]
        );
        assert_eq!(
            failure(&mut drive, &[MODE_SENSE_6, 0, 0xea, 0, 255]),
            [5, 0x39, 0]
        );
    }

    #[test]
    fn the_guest_ejects_the_disc_and_takes_it_back() {
        let mut drive = CdRom::new(0, CD);
        let event = [GET_EVENT_STATUS_NOTIFICATION, 1, 0, 0, 0x10, 0, 0, 0, 8];
        assert_eq!(data(&mut drive, &event), [0, 4, 4, 0x10, 0, 2, 0, 0]);
        // Not while it is locked.
        data(&mut drive, &[PREVENT_ALLOW_MEDIUM_REMOVAL, 0, 0, 0, 1]);
        assert_eq!(
            failure(&mut drive, &[START_STOP_UNIT, 0, 0, 0, 2]),
            [5, 0x53, 2]
        );
        data(&mut drive, &[PREVENT_ALLOW_MEDIUM_REMOVAL]);
        data(&mut drive, &[START_STOP_UNIT, 0, 0, 0, 2]);
        assert_eq!(failure(&mut drive, &[TEST_UNIT_READY]), [2, 0x3a, 2]);
        assert_eq!(failure(&mut drive, &[READ_CAPACITY_10]), [2, 0x3a, 2]);
        assert_eq!(data(&mut drive, &event), [0, 4, 4, 0x10, 3, 1, 0, 0]);
        assert_eq!(data(&mut drive, &event), [0, 4, 4, 0x10, 0, 1, 0, 0]);
        let nothing = data(&mut drive, &[GET_CONFIGURATION, 1, 0, 0, 0, 0, 0, 1, 0]);
        assert_eq!(be16(&nothing[6..]), 0);
        data(&mut drive, &[START_STOP_UNIT, 0, 0, 0, 3]);
        data(&mut drive, &[TEST_UNIT_READY]);
        assert_eq!(data(&mut drive, &event), [0, 4, 4, 0x10, 2, 2, 0, 0]);
        // Asked to wait for one, or of another class.
        assert_eq!(
            failure(&mut drive, &[GET_EVENT_STATUS_NOTIFICATION, 0, 0, 0, 0x10]),
            [5, 0x24, 0]
        );
        let other = [GET_EVENT_STATUS_NOTIFICATION, 1, 0, 0, 0x02, 0, 0, 0, 8];
        assert_eq!(data(&mut drive, &other), [0, 0, 0x80, 0x10]);
    }

    #[test]
    fn a_write_is_no_command_of_its() {
        let mut drive = CdRom::new(0, CD);
        assert_eq!(failure(&mut drive, &[0x2a]), [5, 0x20, 0]);
    }
}
