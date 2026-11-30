//! The SCSI commands USB hosts send to a removable direct-access device
//! (subclass 06h, "SCSI transparent command set").

use crate::block::{BlockDevice, BlockError, ErrorKind, Medium, BLOCK_SIZE};

const TEST_UNIT_READY: u8 = 0x00;
const REQUEST_SENSE: u8 = 0x03;
const INQUIRY: u8 = 0x12;
const MODE_SENSE_6: u8 = 0x1A;
const START_STOP_UNIT: u8 = 0x1B;
const PREVENT_ALLOW_MEDIUM_REMOVAL: u8 = 0x1E;
const READ_FORMAT_CAPACITIES: u8 = 0x23;
const READ_CAPACITY_10: u8 = 0x25;
const READ_10: u8 = 0x28;
const WRITE_10: u8 = 0x2A;
const VERIFY_10: u8 = 0x2F;
const SYNCHRONIZE_CACHE_10: u8 = 0x35;
const MODE_SENSE_10: u8 = 0x5A;

/// Sense key, additional sense code, additional sense code qualifier.
pub type SenseCode = (u8, u8, u8);

pub const NO_SENSE: SenseCode = (0x0, 0x00, 0x00);
pub const BECOMING_READY: SenseCode = (0x2, 0x04, 0x01);
pub const INCOMPATIBLE_MEDIUM: SenseCode = (0x2, 0x30, 0x00);
pub const MEDIUM_NOT_PRESENT: SenseCode = (0x2, 0x3A, 0x00);
pub const WRITE_ERROR: SenseCode = (0x3, 0x0C, 0x00);
pub const UNRECOVERED_READ_ERROR: SenseCode = (0x3, 0x11, 0x00);
pub const INTERNAL_TARGET_FAILURE: SenseCode = (0x4, 0x44, 0x00);
pub const INVALID_COMMAND: SenseCode = (0x5, 0x20, 0x00);
pub const LBA_OUT_OF_RANGE: SenseCode = (0x5, 0x21, 0x00);
pub const INVALID_FIELD_IN_CDB: SenseCode = (0x5, 0x24, 0x00);
pub const LUN_NOT_SUPPORTED: SenseCode = (0x5, 0x25, 0x00);
pub const SAVING_NOT_SUPPORTED: SenseCode = (0x5, 0x39, 0x00);
pub const REMOVAL_PREVENTED: SenseCode = (0x5, 0x53, 0x02);
pub const MEDIUM_MAY_HAVE_CHANGED: SenseCode = (0x6, 0x28, 0x00);
pub const WRITE_PROTECTED: SenseCode = (0x7, 0x27, 0x00);

/// Length of the standard INQUIRY data and of fixed-format sense data.
const INQUIRY_LEN: usize = 36;
const SENSE_LEN: usize = 18;

/// Mode page 08h (caching), reporting that there is no write cache to
/// flush: the slot turns the card's cache off, or flushes after every write
/// where it cannot.
const CACHING_PAGE: [u8; 20] = [
    0x08, 0x12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];
const PAGE_CACHING: u8 = 0x08;
const PAGE_ALL: u8 = 0x3F;

/// The smallest scratch buffer [`Scsi::execute`] needs for its responses.
pub const MIN_BUFFER: usize = INQUIRY_LEN;

/// Text reported by INQUIRY, space-padded.
#[derive(Clone, Copy)]
pub struct Identity {
    pub vendor: [u8; 8],
    pub product: [u8; 16],
    pub revision: [u8; 4],
}

/// What a command needs from the transport after it has been accepted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Nothing; the command is complete.
    Done,
    /// Send the first `n` bytes of the scratch buffer.
    Respond(usize),
    /// Stream blocks from the device to the host.
    Read { lba: u32, blocks: u32 },
    /// Stream blocks from the host to the device.
    Write { lba: u32, blocks: u32 },
}

/// The command ended with CHECK CONDITION; sense data is waiting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CheckCondition;

pub type Outcome = Result<Action, CheckCondition>;

/// Logical unit 0: command decoding plus the state SCSI keeps between commands.
pub struct Scsi {
    identity: Identity,
    sense: SenseCode,
    /// Failing block, for sense data that carries one.
    sense_lba: Option<u32>,
    /// A medium change the host has not been told about yet.
    unit_attention: bool,
    removal_prevented: bool,
}

impl Scsi {
    pub fn new(identity: Identity) -> Self {
        Scsi {
            identity,
            sense: NO_SENSE,
            sense_lba: None,
            unit_attention: false,
            removal_prevented: false,
        }
    }

    /// A USB bus reset: the host starts over and holds no lock on the medium.
    pub fn bus_reset(&mut self) {
        self.removal_prevented = false;
    }

    /// Decodes and, as far as it can be done without a data phase, carries
    /// out the command in `cdb`. Responses are written to `buf`, which must
    /// hold at least [`MIN_BUFFER`] bytes.
    pub fn execute<D: BlockDevice>(
        &mut self,
        lun: u8,
        cdb: &[u8; 16],
        dev: &mut D,
        buf: &mut [u8],
    ) -> Outcome {
        // These two answer for any logical unit and leave a pending unit
        // attention in place.
        match cdb[0] {
            REQUEST_SENSE => return Ok(self.request_sense(lun, cdb, buf)),
            INQUIRY => return self.inquiry(lun, cdb, buf),
            _ => {}
        }

        self.sense = NO_SENSE;
        self.sense_lba = None;
        if lun != 0 {
            return self.check(LUN_NOT_SUPPORTED);
        }
        if dev.take_medium_changed() {
            self.unit_attention = true;
        }
        let medium = dev.medium();
        if medium == Medium::Absent {
            self.removal_prevented = false;
        }
        if self.unit_attention {
            self.unit_attention = false;
            return self.check(MEDIUM_MAY_HAVE_CHANGED);
        }

        match cdb[0] {
            TEST_UNIT_READY => {
                self.ready(medium)?;
                Ok(Action::Done)
            }
            MODE_SENSE_6 => self.mode_sense(cdb, medium, buf, false),
            MODE_SENSE_10 => self.mode_sense(cdb, medium, buf, true),
            START_STOP_UNIT => self.start_stop_unit(cdb, medium, dev),
            PREVENT_ALLOW_MEDIUM_REMOVAL => {
                self.removal_prevented = cdb[4] & 0x01 != 0;
                Ok(Action::Done)
            }
            READ_CAPACITY_10 => {
                let (blocks, _) = self.ready(medium)?;
                buf[..4].copy_from_slice(&(blocks - 1).to_be_bytes());
                buf[4..8].copy_from_slice(&(BLOCK_SIZE as u32).to_be_bytes());
                Ok(Action::Respond(8))
            }
            READ_FORMAT_CAPACITIES => {
                let (blocks, _) = self.ready(medium)?;
                // Capacity list header, then one descriptor: formatted medium.
                buf[..4].copy_from_slice(&[0, 0, 0, 8]);
                buf[4..8].copy_from_slice(&blocks.to_be_bytes());
                buf[8..12].copy_from_slice(&(0x0200_0000 | BLOCK_SIZE as u32).to_be_bytes());
                Ok(Action::Respond(allocation(12, be16(cdb, 7))))
            }
            READ_10 => match self.extent(cdb, medium)? {
                (_, 0, _) => Ok(Action::Done),
                (lba, blocks, _) => Ok(Action::Read { lba, blocks }),
            },
            WRITE_10 => match self.extent(cdb, medium)? {
                (_, _, true) => self.check(WRITE_PROTECTED),
                (_, 0, _) => Ok(Action::Done),
                (lba, blocks, _) => Ok(Action::Write { lba, blocks }),
            },
            VERIFY_10 => {
                // BYTCHK would have the host send data to compare against.
                if cdb[1] & 0x02 != 0 {
                    return self.check(INVALID_FIELD_IN_CDB);
                }
                let (lba, blocks, _) = self.extent(cdb, medium)?;
                dev.verify(lba, blocks)
                    .or_else(|e| self.io_error(e, false))?;
                Ok(Action::Done)
            }
            SYNCHRONIZE_CACHE_10 => {
                self.ready(medium)?;
                dev.flush().or_else(|e| self.io_error(e, true))?;
                Ok(Action::Done)
            }
            _ => self.check(INVALID_COMMAND),
        }
    }

    /// Records the sense data for a block transfer that failed during the
    /// data phase.
    pub fn io_error<T>(&mut self, error: BlockError, writing: bool) -> Result<T, CheckCondition> {
        self.sense = match error.kind {
            ErrorKind::NoMedium => MEDIUM_NOT_PRESENT,
            ErrorKind::WriteProtected => WRITE_PROTECTED,
            ErrorKind::Medium if writing => WRITE_ERROR,
            ErrorKind::Medium => UNRECOVERED_READ_ERROR,
            ErrorKind::Device => INTERNAL_TARGET_FAILURE,
        };
        self.sense_lba = (error.kind == ErrorKind::Medium).then_some(error.lba);
        Err(CheckCondition)
    }

    fn check<T>(&mut self, sense: SenseCode) -> Result<T, CheckCondition> {
        self.sense = sense;
        self.sense_lba = None;
        Err(CheckCondition)
    }

    /// The medium's size and write protection, or the reason it is not usable.
    fn ready(&mut self, medium: Medium) -> Result<(u32, bool), CheckCondition> {
        match medium {
            Medium::Ready {
                blocks,
                write_protected,
            } => Ok((blocks, write_protected)),
            Medium::Absent => self.check(MEDIUM_NOT_PRESENT),
            Medium::Loading => self.check(BECOMING_READY),
            Medium::Incompatible => self.check(INCOMPATIBLE_MEDIUM),
        }
    }

    /// The (lba, blocks, write protected) of a 10-byte read/write/verify CDB,
    /// checked against the medium's capacity.
    fn extent(
        &mut self,
        cdb: &[u8; 16],
        medium: Medium,
    ) -> Result<(u32, u32, bool), CheckCondition> {
        let (capacity, write_protected) = self.ready(medium)?;
        let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]);
        let blocks = be16(cdb, 7) as u32;
        if lba > capacity || blocks > capacity - lba {
            return self.check(LBA_OUT_OF_RANGE);
        }
        Ok((lba, blocks, write_protected))
    }

    fn request_sense(&mut self, lun: u8, cdb: &[u8; 16], buf: &mut [u8]) -> Action {
        let (key, asc, ascq) = if lun == 0 {
            self.sense
        } else {
            LUN_NOT_SUPPORTED
        };
        let data = &mut buf[..SENSE_LEN];
        data.fill(0);
        data[0] = 0x70; // current error, fixed format
        data[2] = key;
        if let Some(lba) = self.sense_lba {
            data[0] |= 0x80; // INFORMATION is valid
            data[3..7].copy_from_slice(&lba.to_be_bytes());
        }
        data[7] = (SENSE_LEN - 8) as u8;
        data[12] = asc;
        data[13] = ascq;
        self.sense = NO_SENSE;
        self.sense_lba = None;
        Action::Respond(allocation(SENSE_LEN, cdb[4] as u16))
    }

    fn inquiry(&mut self, lun: u8, cdb: &[u8; 16], buf: &mut [u8]) -> Outcome {
        // No vital product data pages.
        if cdb[1] & 0x01 != 0 || cdb[2] != 0 {
            return self.check(INVALID_FIELD_IN_CDB);
        }
        let data = &mut buf[..INQUIRY_LEN];
        data.fill(0);
        // Direct-access device; "no device here" for other logical units.
        data[0] = if lun == 0 { 0x00 } else { 0x7F };
        data[1] = 0x80; // removable medium
        data[2] = 0x04; // SPC-2
        data[3] = 0x02; // response data format
        data[4] = (INQUIRY_LEN - 5) as u8;
        data[8..16].copy_from_slice(&self.identity.vendor);
        data[16..32].copy_from_slice(&self.identity.product);
        data[32..36].copy_from_slice(&self.identity.revision);
        Ok(Action::Respond(allocation(INQUIRY_LEN, be16(cdb, 3))))
    }

    fn mode_sense(&mut self, cdb: &[u8; 16], medium: Medium, buf: &mut [u8], ten: bool) -> Outcome {
        let page_control = cdb[2] >> 6;
        let page = cdb[2] & 0x3F;
        if page_control == 3 {
            return self.check(SAVING_NOT_SUPPORTED);
        }
        if !matches!(page, PAGE_CACHING | PAGE_ALL) || !matches!(cdb[3], 0x00 | 0xFF) {
            return self.check(INVALID_FIELD_IN_CDB);
        }
        let write_protected = matches!(
            medium,
            Medium::Ready {
                write_protected: true,
                ..
            }
        );
        let device_specific = if write_protected { 0x80 } else { 0x00 };

        // Header (no block descriptors), then the one page there is. Nothing
        // in it is changeable, and current, default and changeable values
        // are all zero.
        let header = if ten { 8 } else { 4 };
        let len = header + CACHING_PAGE.len();
        buf[..header].fill(0);
        if ten {
            buf[..2].copy_from_slice(&(len as u16 - 2).to_be_bytes());
            buf[3] = device_specific;
        } else {
            buf[0] = len as u8 - 1;
            buf[2] = device_specific;
        }
        buf[header..len].copy_from_slice(&CACHING_PAGE);
        let allocated = if ten { be16(cdb, 7) } else { cdb[4] as u16 };
        Ok(Action::Respond(allocation(len, allocated)))
    }

    fn start_stop_unit<D: BlockDevice>(
        &mut self,
        cdb: &[u8; 16],
        medium: Medium,
        dev: &mut D,
    ) -> Outcome {
        let start = cdb[4] & 0x01 != 0;
        let load_eject = cdb[4] & 0x02 != 0;
        match (load_eject, start) {
            (false, true) => {
                self.ready(medium)?;
            }
            (false, false) => dev.stop(),
            (true, false) if self.removal_prevented => return self.check(REMOVAL_PREVENTED),
            (true, false) => dev.eject(),
            (true, true) => dev.load(),
        }
        Ok(Action::Done)
    }
}

/// Response length after truncation to the CDB's allocation length.
fn allocation(len: usize, allocated: u16) -> usize {
    len.min(allocated as usize)
}

fn be16(cdb: &[u8; 16], at: usize) -> u16 {
    u16::from_be_bytes([cdb[at], cdb[at + 1]])
}
