//! ATA PIO commands for a PC Card ATA function in an I/O-mapped configuration.
//!
//! Every command polls the status register and blocks until the device is
//! done, has failed, has been pulled out, or [`TIMEOUT_MS`] has passed.

use crate::socket::Socket;

pub const SECTOR_SIZE: usize = 512;

/// Most sectors one READ / WRITE / VERIFY command can cover.
pub const MAX_SECTORS: u32 = 256;

/// Upper bound for one command, generous enough for a hard disk that has to
/// spin up first and still below the command timeouts USB hosts use.
pub const TIMEOUT_MS: u32 = 7_000;

// Command block registers, as offsets from `Port::command`.
const REG_DATA: u16 = 0;
const REG_ERROR: u16 = 1;
const REG_FEATURES: u16 = 1;
const REG_COUNT: u16 = 2;
const REG_LBA0: u16 = 3;
const REG_LBA1: u16 = 4;
const REG_LBA2: u16 = 5;
const REG_DEVICE: u16 = 6;
const REG_STATUS: u16 = 7;
const REG_COMMAND: u16 = 7;

pub const STATUS_BSY: u8 = 0x80;
pub const STATUS_DRDY: u8 = 0x40;
pub const STATUS_DF: u8 = 0x20;
pub const STATUS_DRQ: u8 = 0x08;
pub const STATUS_ERR: u8 = 0x01;

pub const ERROR_BBK: u8 = 0x80;
/// Uncorrectable data on reads; write-protected medium on writes.
pub const ERROR_UNC_WP: u8 = 0x40;
pub const ERROR_IDNF: u8 = 0x10;
pub const ERROR_ABRT: u8 = 0x04;
pub const ERROR_AMNF: u8 = 0x01;

const CMD_READ_SECTORS: u8 = 0x20;
const CMD_WRITE_SECTORS: u8 = 0x30;
const CMD_READ_VERIFY_SECTORS: u8 = 0x40;
const CMD_STANDBY_IMMEDIATE: u8 = 0xE0;
const CMD_FLUSH_CACHE: u8 = 0xE7;
const CMD_IDENTIFY_DEVICE: u8 = 0xEC;
const CMD_SET_FEATURES: u8 = 0xEF;

const FEATURE_DISABLE_WRITE_CACHE: u8 = 0x82;

/// Device register: the always-one bits, device 0.
const DEVICE_CHS: u8 = 0xA0;
const DEVICE_LBA: u8 = 0xE0;

/// Device control: nIEN. The adapter polls, so the card's interrupt stays off.
const CONTROL_NIEN: u8 = 0x02;
/// Device control: software reset, for as long as the bit is set.
const CONTROL_SRST: u8 = 0x04;
/// How long SRST is held, and how long the device is then left alone before
/// its status is read (the standard asks for 5 µs and 2 ms).
const SOFT_RESET_MS: u32 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtaError {
    /// The device stayed busy, or never asked for data, until the deadline.
    Timeout,
    /// The card was pulled out mid-command.
    Removed,
    /// The device reported ERR or DF; `error` is its error register.
    Device { status: u8, error: u8 },
    /// IDENTIFY DEVICE describes something this driver cannot address.
    Unsupported,
}

/// A failed transfer: what went wrong, and at which sector of the request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub error: AtaError,
    pub sector: u32,
}

/// Where the device's registers are in I/O space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    pub command: u16,
    pub control: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Addressing {
    Lba,
    /// Drives that predate LBA: sectors are addressed by cylinder/head/sector
    /// in the translation the drive powers up with.
    Chs {
        heads: u32,
        sectors: u32,
    },
}

/// An identified ATA device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Drive {
    port: Port,
    addressing: Addressing,
    sectors: u32,
    has_write_cache: bool,
}

#[derive(Default)]
struct Registers {
    features: u8,
    count: u8,
    lba0: u8,
    lba1: u8,
    lba2: u8,
    device: u8,
}

enum Until {
    /// The device is ready to transfer a sector.
    DataRequest,
    /// The command has finished.
    Done,
}

impl Port {
    /// Masks the card's interrupt; to be done once after configuration.
    pub fn disable_interrupt<S: Socket>(self, s: &mut S) {
        s.io_write(self.control, CONTROL_NIEN);
    }

    /// Has the device finished its power-on initialisation?
    pub fn is_ready<S: Socket>(self, s: &mut S) -> bool {
        s.io_read(self.command + REG_STATUS) & (STATUS_BSY | STATUS_DRDY) == STATUS_DRDY
    }

    /// Loads the task file and issues `command`, once the device is idle.
    fn issue<S: Socket>(
        self,
        s: &mut S,
        start: u32,
        regs: Registers,
        command: u8,
    ) -> Result<(), AtaError> {
        if self.idle(s, start)? & STATUS_DRQ != 0 {
            // The previous command ended with data still on offer. Drives
            // from the early days of ATA do that when a read fails, and only
            // a reset makes them take a new command.
            self.soft_reset(s, start)?;
        }
        s.io_write(self.command + REG_DEVICE, regs.device);
        s.io_write(self.command + REG_FEATURES, regs.features);
        s.io_write(self.command + REG_COUNT, regs.count);
        s.io_write(self.command + REG_LBA0, regs.lba0);
        s.io_write(self.command + REG_LBA1, regs.lba1);
        s.io_write(self.command + REG_LBA2, regs.lba2);
        s.io_write(self.command + REG_COMMAND, command);
        self.settle(s);
        Ok(())
    }

    /// The device may take 400 ns to raise BSY after a command or a sector of
    /// data, and until then its status is that of the step before. One bus
    /// cycle to the control block covers that.
    fn settle<S: Socket>(self, s: &mut S) {
        let _ = s.io_read(self.control);
    }

    /// Waits for BSY to clear and returns the status.
    fn idle<S: Socket>(self, s: &mut S, start: u32) -> Result<u8, AtaError> {
        loop {
            let status = s.io_read(self.command + REG_STATUS);
            if status & STATUS_BSY == 0 {
                return Ok(status);
            }
            check_abort(s, start)?;
        }
    }

    /// Resets the device's command state. The card's configuration and the
    /// drive's addressing are not affected.
    fn soft_reset<S: Socket>(self, s: &mut S, start: u32) -> Result<(), AtaError> {
        s.io_write(self.control, CONTROL_SRST | CONTROL_NIEN);
        pause(s, SOFT_RESET_MS);
        s.io_write(self.control, CONTROL_NIEN);
        pause(s, SOFT_RESET_MS);
        self.idle(s, start).map(drop)
    }

    fn wait<S: Socket>(self, s: &mut S, start: u32, until: Until) -> Result<(), AtaError> {
        loop {
            let status = s.io_read(self.command + REG_STATUS);
            if status & STATUS_BSY == 0 {
                if status & (STATUS_ERR | STATUS_DF) != 0 {
                    let error = s.io_read(self.command + REG_ERROR);
                    return Err(AtaError::Device { status, error });
                }
                match until {
                    Until::Done => return Ok(()),
                    Until::DataRequest if status & STATUS_DRQ != 0 => return Ok(()),
                    Until::DataRequest => {}
                }
            }
            check_abort(s, start)?;
        }
    }

    fn no_data<S: Socket>(self, s: &mut S, regs: Registers, command: u8) -> Result<(), AtaError> {
        let start = s.now_ms();
        self.issue(s, start, regs, command)?;
        self.wait(s, start, Until::Done)
    }
}

/// Blocks for at least `ms` milliseconds.
fn pause<S: Socket>(s: &mut S, ms: u32) {
    let start = s.now_ms();
    // One tick more than asked: the first may be about to end.
    while s.now_ms().wrapping_sub(start) <= ms {}
}

fn check_abort<S: Socket>(s: &mut S, start: u32) -> Result<(), AtaError> {
    if !s.card_detected() {
        return Err(AtaError::Removed);
    }
    if s.now_ms().wrapping_sub(start) >= TIMEOUT_MS {
        return Err(AtaError::Timeout);
    }
    Ok(())
}

impl Drive {
    /// Issues IDENTIFY DEVICE and works out how to address the device.
    pub fn identify<S: Socket>(s: &mut S, port: Port) -> Result<Drive, AtaError> {
        let start = s.now_ms();
        let regs = Registers {
            device: DEVICE_CHS,
            ..Registers::default()
        };
        port.issue(s, start, regs, CMD_IDENTIFY_DEVICE)?;
        port.wait(s, start, Until::DataRequest)?;
        let mut data = [0; SECTOR_SIZE];
        s.io_read_data(port.command + REG_DATA, &mut data);
        port.settle(s);
        Drive::from_identify_data(port, &data)
    }

    fn from_identify_data(port: Port, data: &[u8; SECTOR_SIZE]) -> Result<Drive, AtaError> {
        let word = |n: usize| u16::from_le_bytes([data[2 * n], data[2 * n + 1]]);

        let lba_sectors = (word(61) as u32) << 16 | word(60) as u32;
        let supports_lba = word(49) & 1 << 9 != 0;
        let (addressing, sectors) = if supports_lba && lba_sectors != 0 {
            // 28-bit addressing; larger devices are used up to that limit.
            (Addressing::Lba, lba_sectors.min(0x0FFF_FFFF))
        } else {
            // Words 54-56 give the translation in effect if word 53 says so,
            // otherwise the power-on default in words 1, 3 and 6 applies.
            let (cylinders, heads, sectors) = if word(53) & 1 != 0 {
                (word(54), word(55), word(56))
            } else {
                (word(1), word(3), word(6))
            };
            let (cylinders, heads, sectors) = (cylinders as u32, heads as u32, sectors as u32);
            if cylinders == 0 || !(1..=16).contains(&heads) || !(1..=255).contains(&sectors) {
                return Err(AtaError::Unsupported);
            }
            (
                Addressing::Chs { heads, sectors },
                cylinders * heads * sectors,
            )
        };

        // Words 82-83 are only defined when word 83 carries its validity mark.
        let has_write_cache = word(83) & 0xC000 == 0x4000 && word(82) & 1 << 5 != 0;

        Ok(Drive {
            port,
            addressing,
            sectors,
            has_write_cache,
        })
    }

    pub fn sectors(&self) -> u32 {
        self.sectors
    }

    /// Reads `buf.len() / 512` sectors (1 to [`MAX_SECTORS`]) starting at `lba`.
    pub fn read<S: Socket>(&self, s: &mut S, lba: u32, buf: &mut [u8]) -> Result<(), Fault> {
        let start = s.now_ms();
        let regs = self.address(lba, sector_count(buf.len()));
        self.port
            .issue(s, start, regs, CMD_READ_SECTORS)
            .map_err(|error| Fault { error, sector: 0 })?;
        for (i, sector) in buf.chunks_exact_mut(SECTOR_SIZE).enumerate() {
            self.port
                .wait(s, start, Until::DataRequest)
                .map_err(|error| Fault {
                    error,
                    sector: i as u32,
                })?;
            s.io_read_data(self.port.command + REG_DATA, sector);
            self.port.settle(s);
        }
        Ok(())
    }

    /// Writes `buf.len() / 512` sectors (1 to [`MAX_SECTORS`]) starting at `lba`.
    pub fn write<S: Socket>(&self, s: &mut S, lba: u32, buf: &[u8]) -> Result<(), Fault> {
        let start = s.now_ms();
        let count = sector_count(buf.len());
        let regs = self.address(lba, count);
        self.port
            .issue(s, start, regs, CMD_WRITE_SECTORS)
            .map_err(|error| Fault { error, sector: 0 })?;
        for (i, sector) in buf.chunks_exact(SECTOR_SIZE).enumerate() {
            // The device reports a failed sector when asked to take the next
            // one, so an error seen here belongs to the sector before.
            self.port
                .wait(s, start, Until::DataRequest)
                .map_err(|error| Fault {
                    error,
                    sector: (i as u32).saturating_sub(1),
                })?;
            s.io_write_data(self.port.command + REG_DATA, sector);
            self.port.settle(s);
        }
        self.port
            .wait(s, start, Until::Done)
            .map_err(|error| Fault {
                error,
                sector: count - 1,
            })
    }

    /// Has the device check `count` sectors (1 to [`MAX_SECTORS`]) from `lba`.
    pub fn verify<S: Socket>(&self, s: &mut S, lba: u32, count: u32) -> Result<(), AtaError> {
        self.port
            .no_data(s, self.address(lba, count), CMD_READ_VERIFY_SECTORS)
    }

    pub fn flush<S: Socket>(&self, s: &mut S) -> Result<(), AtaError> {
        self.command(s, CMD_FLUSH_CACHE, 0)
    }

    pub fn standby<S: Socket>(&self, s: &mut S) -> Result<(), AtaError> {
        self.command(s, CMD_STANDBY_IMMEDIATE, 0)
    }

    /// Turns the write cache off if the device has one, so that a completed
    /// write is on the medium and the card can be pulled without a flush.
    /// An error means the cache is still on.
    pub fn disable_write_cache<S: Socket>(&self, s: &mut S) -> Result<(), AtaError> {
        if !self.has_write_cache {
            return Ok(());
        }
        self.command(s, CMD_SET_FEATURES, FEATURE_DISABLE_WRITE_CACHE)
    }

    fn command<S: Socket>(&self, s: &mut S, command: u8, features: u8) -> Result<(), AtaError> {
        let regs = Registers {
            features,
            device: DEVICE_CHS,
            ..Registers::default()
        };
        self.port.no_data(s, regs, command)
    }

    fn address(&self, lba: u32, count: u32) -> Registers {
        // A count of 256 is written as 0.
        let count = count as u8;
        match self.addressing {
            Addressing::Lba => Registers {
                features: 0,
                count,
                lba0: lba as u8,
                lba1: (lba >> 8) as u8,
                lba2: (lba >> 16) as u8,
                device: DEVICE_LBA | (lba >> 24) as u8 & 0x0F,
            },
            Addressing::Chs { heads, sectors } => {
                let cylinder = lba / (heads * sectors);
                let head = lba / sectors % heads;
                let sector = lba % sectors + 1;
                Registers {
                    features: 0,
                    count,
                    lba0: sector as u8,
                    lba1: cylinder as u8,
                    lba2: (cylinder >> 8) as u8,
                    device: DEVICE_CHS | head as u8,
                }
            }
        }
    }
}

fn sector_count(bytes: usize) -> u32 {
    debug_assert!(
        bytes.is_multiple_of(SECTOR_SIZE)
            && bytes != 0
            && bytes <= MAX_SECTORS as usize * SECTOR_SIZE
    );
    (bytes / SECTOR_SIZE) as u32
}
