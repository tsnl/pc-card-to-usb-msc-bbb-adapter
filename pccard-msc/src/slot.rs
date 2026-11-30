//! The card's life in the socket: insertion, power-up, reset, configuration,
//! use as a disk, ejection and removal.

use crate::ata::{self, AtaError, Drive, Fault, Port, MAX_SECTORS, SECTOR_SIZE};
use crate::block::{BlockDevice, BlockError, ErrorKind, Medium};
use crate::cis::{self, AtaConfig, PRR_OFFSET};
use crate::socket::Socket;

/// Both card-detect pins must stay low this long before power is applied.
pub const DEBOUNCE_MS: u32 = 100;
/// Time for Vcc to ramp and settle before the reset pulse.
pub const POWER_SETTLE_MS: u32 = 300;
/// Width of the reset pulse (the standard asks for at least 10 µs).
pub const RESET_PULSE_MS: u32 = 10;
/// No access for this long after reset is released (the standard's 20 ms, doubled).
pub const RESET_RECOVERY_MS: u32 = 40;
/// How long the card may take to raise READY after reset.
pub const READY_TIMEOUT_MS: u32 = 5_000;
/// How long the drive may stay busy after configuration (disks spin up here).
pub const DRIVE_TIMEOUT_MS: u32 = 10_000;

/// Configuration Option Register: level-mode interrupt request.
const COR_LEVEL_IREQ: u8 = 0x40;
/// Pin Replacement Register: state of the write-protect switch.
const PRR_WRITE_PROTECT: u8 = 0x01;
/// Bit of the register presence mask announcing the Pin Replacement Register.
const HAS_PRR: u8 = 0x04;

#[derive(Clone, Copy)]
enum State {
    Empty,
    Debounce {
        since: u32,
    },
    PowerUp {
        since: u32,
    },
    Reset {
        since: u32,
    },
    ResetRecovery {
        since: u32,
    },
    WaitReady {
        since: u32,
    },
    WaitDrive {
        since: u32,
        port: Port,
        write_protected: bool,
    },
    Ready(Disk),
    /// Powered down after a failed start; waits for the card to be pulled.
    Unusable,
    /// Powered down on request; waits for the card to be pulled or reloaded.
    Ejected,
}

/// A started drive, and what was learned about the card on the way.
#[derive(Clone, Copy)]
struct Disk {
    drive: Drive,
    write_protected: bool,
    /// The drive has a write cache that it would not turn off, so every
    /// write is followed by a flush.
    flush_writes: bool,
}

/// A PC Card socket and whatever is in it, presented as a removable disk.
pub struct Slot<S: Socket> {
    socket: S,
    state: State,
    changed: bool,
}

impl<S: Socket> Slot<S> {
    pub fn new(mut socket: S) -> Self {
        socket.set_power(false);
        Slot {
            socket,
            state: State::Empty,
            changed: false,
        }
    }

    pub fn socket(&mut self) -> &mut S {
        &mut self.socket
    }

    pub fn is_ready(&self) -> bool {
        matches!(self.state, State::Ready(_))
    }

    /// Advances the insertion and start-up sequence. Call continuously.
    pub fn poll(&mut self) {
        if !self.socket.card_detected() {
            if !matches!(self.state, State::Empty) {
                self.power_down(State::Empty);
            }
            return;
        }

        let now = self.socket.now_ms();
        let elapsed = |since: u32, duration: u32| now.wrapping_sub(since) >= duration;
        match self.state {
            State::Empty => self.state = State::Debounce { since: now },
            State::Debounce { since } if elapsed(since, DEBOUNCE_MS) => {
                self.socket.set_power(true);
                self.state = State::PowerUp { since: now };
            }
            State::PowerUp { since } if elapsed(since, POWER_SETTLE_MS) => {
                self.socket.set_reset(true);
                self.state = State::Reset { since: now };
            }
            State::Reset { since } if elapsed(since, RESET_PULSE_MS) => {
                self.socket.set_reset(false);
                self.state = State::ResetRecovery { since: now };
            }
            State::ResetRecovery { since } if elapsed(since, RESET_RECOVERY_MS) => {
                self.state = State::WaitReady { since: now };
            }
            State::WaitReady { since } => {
                if self.socket.ready() {
                    self.configure(now);
                } else if elapsed(since, READY_TIMEOUT_MS) {
                    self.power_down(State::Unusable);
                }
            }
            State::WaitDrive {
                since,
                port,
                write_protected,
            } => {
                if port.is_ready(&mut self.socket) {
                    self.start_drive(port, write_protected);
                } else if elapsed(since, DRIVE_TIMEOUT_MS) {
                    self.power_down(State::Unusable);
                }
            }
            _ => {}
        }
    }

    /// Reads the CIS and switches an ATA card to its I/O configuration.
    fn configure(&mut self, now: u32) {
        let socket = &mut self.socket;
        let Ok(config) = cis::parse(|n| socket.attr_read(2 * n)) else {
            self.power_down(State::Unusable);
            return;
        };
        let AtaConfig {
            config_base,
            registers,
            index,
            command,
            control,
        } = config;
        socket.attr_write(config_base, COR_LEVEL_IREQ | index);
        // In an I/O configuration the WP pin is reused, and the switch is
        // readable here instead.
        let write_protected = registers & HAS_PRR != 0
            && socket.attr_read(config_base + PRR_OFFSET) & PRR_WRITE_PROTECT != 0;
        let port = Port { command, control };
        port.disable_interrupt(socket);
        self.state = State::WaitDrive {
            since: now,
            port,
            write_protected,
        };
    }

    fn start_drive(&mut self, port: Port, write_protected: bool) {
        match Drive::identify(&mut self.socket, port) {
            Ok(drive) => {
                // Not every device that advertises a write cache lets it be
                // turned off.
                let flush_writes = drive.disable_write_cache(&mut self.socket).is_err();
                self.state = State::Ready(Disk {
                    drive,
                    write_protected,
                    flush_writes,
                });
                self.changed = true;
            }
            Err(_) => self.power_down(State::Unusable),
        }
    }

    fn power_down(&mut self, next: State) {
        self.socket.set_power(false);
        self.state = next;
    }

    fn disk(&self, lba: u32) -> Result<Disk, BlockError> {
        match self.state {
            State::Ready(disk) => Ok(disk),
            _ => Err(BlockError {
                kind: ErrorKind::NoMedium,
                lba,
            }),
        }
    }

    /// Turns a transfer that seemed to complete into an error if the card
    /// has left.
    ///
    /// On a floating bus, a missing card can read as one that is idle and has
    /// data on offer. The card-detect pins are the shortest in the connector
    /// and open first, so a card that is still detected now was connected
    /// throughout.
    fn confirm(&mut self, lba: u32) -> Result<(), BlockError> {
        if self.socket.card_detected() {
            Ok(())
        } else {
            Err(BlockError {
                kind: ErrorKind::NoMedium,
                lba,
            })
        }
    }

    fn fail(&mut self, error: AtaError, lba: u32, writing: bool) -> BlockError {
        let kind = match error {
            AtaError::Removed => ErrorKind::NoMedium,
            AtaError::Device { error, .. } if writing && error & ata::ERROR_UNC_WP != 0 => {
                ErrorKind::WriteProtected
            }
            AtaError::Device { error, .. }
                if error
                    & (ata::ERROR_BBK | ata::ERROR_UNC_WP | ata::ERROR_IDNF | ata::ERROR_AMNF)
                    != 0 =>
            {
                ErrorKind::Medium
            }
            AtaError::Device { .. } | AtaError::Unsupported => ErrorKind::Device,
            AtaError::Timeout => {
                // The device is stuck mid-command. Cycling its power is the
                // one recovery that always works; `poll` then starts it afresh.
                self.power_down(State::Empty);
                ErrorKind::Device
            }
        };
        BlockError { kind, lba }
    }
}

impl<S: Socket> BlockDevice for Slot<S> {
    fn medium(&mut self) -> Medium {
        match self.state {
            State::Empty | State::Debounce { .. } | State::Ejected => Medium::Absent,
            State::PowerUp { .. }
            | State::Reset { .. }
            | State::ResetRecovery { .. }
            | State::WaitReady { .. }
            | State::WaitDrive { .. } => Medium::Loading,
            State::Unusable => Medium::Incompatible,
            State::Ready(disk) => Medium::Ready {
                blocks: disk.drive.sectors(),
                write_protected: disk.write_protected,
            },
        }
    }

    fn take_medium_changed(&mut self) -> bool {
        core::mem::take(&mut self.changed)
    }

    fn read(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), BlockError> {
        let Disk { drive, .. } = self.disk(lba)?;
        let mut lba = lba;
        for chunk in buf.chunks_mut(MAX_SECTORS as usize * SECTOR_SIZE) {
            drive
                .read(&mut self.socket, lba, chunk)
                .map_err(|Fault { error, sector }| self.fail(error, lba + sector, false))?;
            self.confirm(lba)?;
            lba += (chunk.len() / SECTOR_SIZE) as u32;
        }
        Ok(())
    }

    fn write(&mut self, lba: u32, buf: &[u8]) -> Result<(), BlockError> {
        let disk = self.disk(lba)?;
        if disk.write_protected {
            return Err(BlockError {
                kind: ErrorKind::WriteProtected,
                lba,
            });
        }
        let first = lba;
        let mut lba = lba;
        for chunk in buf.chunks(MAX_SECTORS as usize * SECTOR_SIZE) {
            disk.drive
                .write(&mut self.socket, lba, chunk)
                .map_err(|Fault { error, sector }| self.fail(error, lba + sector, true))?;
            self.confirm(lba)?;
            lba += (chunk.len() / SECTOR_SIZE) as u32;
        }
        if disk.flush_writes {
            disk.drive
                .flush(&mut self.socket)
                .map_err(|error| self.fail(error, first, true))?;
        }
        Ok(())
    }

    fn verify(&mut self, lba: u32, blocks: u32) -> Result<(), BlockError> {
        let Disk { drive, .. } = self.disk(lba)?;
        let (mut lba, mut left) = (lba, blocks);
        while left > 0 {
            let count = left.min(MAX_SECTORS);
            drive
                .verify(&mut self.socket, lba, count)
                .map_err(|error| self.fail(error, lba, false))?;
            self.confirm(lba)?;
            lba += count;
            left -= count;
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), BlockError> {
        let Disk { drive, .. } = self.disk(0)?;
        match drive.flush(&mut self.socket) {
            // Devices without a cache may not know the command at all.
            Ok(()) | Err(AtaError::Device { .. }) => self.confirm(0),
            Err(error) => Err(self.fail(error, 0, true)),
        }
    }

    fn stop(&mut self) {
        if let State::Ready(Disk { drive, .. }) = self.state {
            let _ = drive.flush(&mut self.socket);
            let _ = drive.standby(&mut self.socket);
        }
    }

    fn eject(&mut self) {
        if matches!(self.state, State::Ready(_)) {
            self.stop();
            self.power_down(State::Ejected);
        }
    }

    fn load(&mut self) {
        if matches!(self.state, State::Ejected) {
            // `poll` takes it from here, exactly as for a fresh insertion.
            self.state = State::Empty;
        }
    }
}
