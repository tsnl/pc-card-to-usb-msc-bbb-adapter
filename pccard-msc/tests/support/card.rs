//! A register-level model of a PC Card ATA card and the socket it sits in.
//!
//! The model is strict where a real card would silently misbehave: bus cycles
//! to an unpowered or reset card, commands issued to a busy device and data
//! transfers without DRQ all panic, so driver mistakes fail tests loudly.

use pccard_msc::socket::Socket;

pub const SECTOR: usize = 512;

/// CIS of a typical ATA flash card: one memory-mapped and three I/O
/// configurations, each with a 3.3 V variant, laid out as the CompactFlash
/// specification describes.
pub const CIS_FLASH: &[u8] = &[
    0x01, 0x04, 0xDF, 0x4A, 0x01, 0xFF, // DEVICE
    0x1C, 0x04, 0x02, 0xD9, 0x01, 0xFF, // DEVICE_OC
    0x18, 0x02, 0xDF, 0x01, // JEDEC_C
    0x20, 0x04, 0x45, 0x00, 0x01, 0x04, // MANFID
    0x15, 0x0E, 0x04, 0x01, b'A', b'C', b'M', b'E', 0x00, b'F', b'L', b'A', b'S', b'H', 0x00,
    0xFF, // VERS_1
    0x21, 0x02, 0x04, 0x01, // FUNCID: fixed disk
    0x22, 0x02, 0x01, 0x01, // FUNCE: PC Card ATA interface
    0x22, 0x03, 0x02, 0x0C, 0x0F, // FUNCE: features
    0x1A, 0x05, 0x01, 0x03, 0x00, 0x02, 0x0F, // CONFIG: registers at 0x200, COR CCSR PRR SCR
    0x1B, 0x08, 0xC0, 0xC0, 0xA1, 0x01, 0x55, 0x08, 0x00, 0x20, // entry 0: memory mapped
    0x1B, 0x06, 0x00, 0x01, 0x21, 0xB5, 0x1E, 0x4D, //            3.3 V
    0x1B, 0x0A, 0xC1, 0x41, 0x99, 0x01, 0x55, 0x64, 0xF0, 0xFF, 0xFF,
    0x20, // entry 1: contiguous I/O
    0x1B, 0x06, 0x01, 0x01, 0x21, 0xB5, 0x1E, 0x4D, //            3.3 V
    0x1B, 0x0F, 0xC2, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0xF0, 0x01, 0x07, 0xF6, 0x03, 0x01, 0xEE,
    0x20, // entry 2: I/O at 1F0h/3F6h
    0x1B, 0x06, 0x02, 0x01, 0x21, 0xB5, 0x1E, 0x4D, //            3.3 V
    0x1B, 0x0F, 0xC3, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0x70, 0x01, 0x07, 0x76, 0x03, 0x01, 0xEE,
    0x20, // entry 3: I/O at 170h/376h
    0x1B, 0x06, 0x03, 0x01, 0x21, 0xB5, 0x1E, 0x4D, //            3.3 V
    0x14, 0x00, // NO_LINK
    0xFF, // END
];

/// CIS of a card that only offers the two PC-compatible I/O configurations.
pub const CIS_PRIMARY_SECONDARY: &[u8] = &[
    0x01, 0x03, 0xD9, 0x01, 0xFF, // DEVICE
    0x21, 0x02, 0x04, 0x01, // FUNCID: fixed disk
    0x1A, 0x05, 0x01, 0x03, 0x00, 0x02, 0x0F, // CONFIG
    0x1B, 0x0F, 0xC2, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0xF0, 0x01, 0x07, 0xF6, 0x03, 0x01, 0xEE,
    0x20, // entry 2
    0x1B, 0x0F, 0xC3, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0x70, 0x01, 0x07, 0x76, 0x03, 0x01, 0xEE,
    0x20, // entry 3
    0xFF, // END
];

/// CIS of an Ethernet card: a valid tuple chain, but not a disk.
pub const CIS_NETWORK: &[u8] = &[
    0x01, 0x03, 0x00, 0x00, 0xFF, // DEVICE
    0x21, 0x02, 0x06, 0x00, // FUNCID: network adapter
    0x1A, 0x05, 0x01, 0x01, 0x00, 0x02, 0x03, // CONFIG
    0x1B, 0x07, 0xC1, 0x01, 0x19, 0x01, 0x55, 0x65, 0x25, // entry 1: 32 I/O ports, IRQ 5
    0xFF, // END
];

const ADDR_CONFIG: u16 = 0x200;

const BSY: u8 = 0x80;
const DRDY: u8 = 0x40;
const DSC: u8 = 0x10;
const DRQ: u8 = 0x08;
const ERR: u8 = 0x01;

const ERR_UNC_WP: u8 = 0x40;
const ERR_IDNF: u8 = 0x10;
const ERR_ABRT: u8 = 0x04;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Transfer {
    Idle,
    Identify,
    Read { lba: u32, left: u32 },
    Write { lba: u32, left: u32 },
}

pub struct SimCard {
    pub cis: Vec<u8>,
    /// Contents of the sectors from `hole` upwards.
    pub disk: Vec<u8>,
    /// Number of leading sectors that have no backing store: they read as
    /// `pattern` and cannot be written. Lets a test model a large device.
    pub hole: u32,
    /// Whether IDENTIFY advertises LBA and LBA commands are accepted.
    pub lba: bool,
    /// Cylinders, heads, sectors per track.
    pub geometry: (u16, u16, u16),
    pub write_cache: bool,
    pub write_protect: bool,
    /// Sectors that fail to read and to write.
    pub bad_sectors: Vec<u32>,
    /// Delay from the end of reset until READY rises.
    pub ready_delay_ms: u32,
    /// How long the drive stays busy after being configured.
    pub spinup_ms: u32,
    /// Status reads that report BSY after each command and each sector.
    pub busy_polls: u32,
    /// Once set, the drive never leaves BSY.
    pub hang: bool,
    /// The drive refuses to turn its write cache off.
    pub write_cache_locked: bool,
    /// Like drives from the early days of ATA, keeps DRQ set (the flawed
    /// sector on offer) when a read fails.
    pub drq_after_error: bool,
    /// Device soft resets (SRST) performed.
    pub soft_resets: u32,
    /// Every command opcode the drive has been given.
    pub commands: Vec<u8>,
    /// Feature codes received through SET FEATURES.
    pub features_set: Vec<u8>,

    cor: u8,
    features: u8,
    count: u8,
    lba0: u8,
    lba1: u8,
    lba2: u8,
    device: u8,
    control: u8,
    error: u8,
    status: u8,
    busy: u32,
    busy_until_ms: u32,
    ready_at_ms: u32,
    transfer: Transfer,
    /// What the status registers still show during the bus cycle right after
    /// a command or a block of data: the device has 400 ns to raise BSY.
    stale_status: Option<u8>,
    in_soft_reset: bool,
}

impl SimCard {
    /// An LBA flash card of `sectors` sectors, each filled with a pattern
    /// derived from its number.
    pub fn flash(sectors: u32) -> SimCard {
        let mut disk = vec![0; sectors as usize * SECTOR];
        for (lba, sector) in disk.chunks_exact_mut(SECTOR).enumerate() {
            sector.copy_from_slice(&pattern(lba as u32));
        }
        SimCard {
            cis: CIS_FLASH.to_vec(),
            disk,
            hole: 0,
            lba: true,
            geometry: ((sectors / 32).max(1) as u16, 2, 16),
            write_cache: false,
            write_protect: false,
            bad_sectors: Vec::new(),
            ready_delay_ms: 5,
            spinup_ms: 0,
            busy_polls: 2,
            hang: false,
            write_cache_locked: false,
            drq_after_error: false,
            soft_resets: 0,
            commands: Vec::new(),
            features_set: Vec::new(),
            cor: 0,
            features: 0,
            count: 0,
            lba0: 0,
            lba1: 0,
            lba2: 0,
            device: 0,
            control: 0,
            error: 0,
            status: DRDY | DSC,
            busy: 0,
            busy_until_ms: 0,
            ready_at_ms: 0,
            transfer: Transfer::Idle,
            stale_status: None,
            in_soft_reset: false,
        }
    }

    /// An early hard disk card: CHS addressing only, PC-compatible I/O
    /// configurations only, slow to become ready.
    pub fn old_disk(cylinders: u16, heads: u16, sectors: u16) -> SimCard {
        SimCard {
            cis: CIS_PRIMARY_SECONDARY.to_vec(),
            lba: false,
            geometry: (cylinders, heads, sectors),
            ready_delay_ms: 300,
            spinup_ms: 2_500,
            ..SimCard::flash(cylinders as u32 * heads as u32 * sectors as u32)
        }
    }

    /// The card with `change` applied, for building variants in one expression.
    pub fn with(mut self, change: impl FnOnce(&mut SimCard)) -> SimCard {
        change(&mut self);
        self
    }

    pub fn sectors(&self) -> u32 {
        self.hole + (self.disk.len() / SECTOR) as u32
    }

    pub fn sector(&self, lba: u32) -> [u8; SECTOR] {
        match lba.checked_sub(self.hole) {
            Some(backed) => self.disk[backed as usize * SECTOR..][..SECTOR]
                .try_into()
                .unwrap(),
            None => pattern(lba),
        }
    }

    /// The configuration index the host selected.
    pub fn config_index(&self) -> u8 {
        self.cor & 0x3F
    }

    /// Whether the host masked the interrupt (nIEN).
    pub fn interrupt_disabled(&self) -> bool {
        self.control & 0x02 != 0
    }

    fn reset(&mut self) {
        self.cor = 0;
        self.control = 0;
        self.error = 0;
        self.status = DRDY | DSC;
        self.busy = 0;
        self.transfer = Transfer::Idle;
        self.stale_status = None;
        self.in_soft_reset = false;
    }

    fn is_busy(&self, now_ms: u32) -> bool {
        self.hang || self.in_soft_reset || self.busy > 0 || now_ms < self.busy_until_ms
    }

    fn attr_read(&mut self, addr: u16) -> u8 {
        match addr {
            _ if addr % 2 == 1 => 0xFF,
            ADDR_CONFIG => self.cor,
            0x204 => self.write_protect as u8,
            0x202 | 0x206 => 0x00,
            _ => self.cis.get(addr as usize / 2).copied().unwrap_or(0xFF),
        }
    }

    fn attr_write(&mut self, addr: u16, value: u8, now_ms: u32) {
        if addr == ADDR_CONFIG {
            self.cor = value & 0x7F;
            self.busy_until_ms = now_ms + self.spinup_ms;
        }
    }

    /// Maps an I/O address to a task-file register: 0–7 for the command
    /// block, 8 for the control block.
    fn decode(&self, addr: u16) -> Option<u16> {
        match self.config_index() {
            // Sixteen contiguous registers; only four address lines decoded.
            1 => match addr & 0x0F {
                reg @ 0..=7 => Some(reg),
                0x0E => Some(8),
                _ => None,
            },
            2 => decode_pc(addr, 0x1F0, 0x3F6),
            3 => decode_pc(addr, 0x170, 0x376),
            _ => None,
        }
    }

    fn io_read(&mut self, addr: u16, now_ms: u32) -> u8 {
        let Some(reg) = self.decode(addr) else {
            return 0xFF;
        };
        let stale_status = self.stale_status.take();
        match reg {
            0 => panic!("8-bit read of the data register"),
            1 => self.error,
            2 => self.count,
            3 => self.lba0,
            4 => self.lba1,
            5 => self.lba2,
            6 => self.device,
            7 | 8 => {
                if let Some(status) = stale_status {
                    status
                } else if self.hang || self.in_soft_reset || now_ms < self.busy_until_ms {
                    BSY
                } else if self.busy > 0 {
                    // Only the status register proper counts the busy time down.
                    self.busy -= (reg == 7) as u32;
                    BSY
                } else {
                    self.status
                }
            }
            _ => unreachable!(),
        }
    }

    fn io_write(&mut self, addr: u16, value: u8, now_ms: u32) {
        let Some(reg) = self.decode(addr) else {
            return;
        };
        self.stale_status = None;
        if reg == 8 {
            let was_in_reset = self.in_soft_reset;
            self.control = value;
            self.in_soft_reset = value & 0x04 != 0;
            if was_in_reset && !self.in_soft_reset {
                // SRST released: the device starts over, the card's
                // configuration (COR) stays.
                self.soft_resets += 1;
                self.error = 0x01;
                self.status = DRDY | DSC;
                self.busy = 0;
                self.busy_until_ms = now_ms + 2;
                self.transfer = Transfer::Idle;
            }
            return;
        }
        assert!(
            !self.is_busy(now_ms) && self.status & DRQ == 0,
            "task file written while the drive is busy or mid-transfer"
        );
        match reg {
            0 => panic!("8-bit write of the data register"),
            1 => self.features = value,
            2 => self.count = value,
            3 => self.lba0 = value,
            4 => self.lba1 = value,
            5 => self.lba2 = value,
            6 => self.device = value,
            7 => self.execute(value),
            _ => unreachable!(),
        }
    }

    fn execute(&mut self, command: u8) {
        self.commands.push(command);
        self.stale_status = Some(self.status);
        self.error = 0;
        self.busy = self.busy_polls;
        let count = if self.count == 0 {
            256
        } else {
            self.count as u32
        };
        match command {
            0xEC => {
                self.transfer = Transfer::Identify;
                self.status = DRDY | DSC | DRQ;
            }
            0x20 | 0x30 | 0x40 => match self.address(count) {
                Ok(lba) if command == 0x20 => self.read_next(lba, count),
                Ok(_) if command == 0x30 && self.write_protect => self.fail(ERR_UNC_WP | ERR_ABRT),
                Ok(lba) if command == 0x30 => {
                    self.transfer = Transfer::Write { lba, left: count };
                    self.status = DRDY | DSC | DRQ;
                }
                Ok(lba) => match (lba..lba + count).find(|n| self.bad_sectors.contains(n)) {
                    Some(_) => self.fail(ERR_UNC_WP),
                    None => self.status = DRDY | DSC,
                },
                Err(error) => self.fail(error),
            },
            0xEF if self.features == 0x82 && self.write_cache_locked => self.fail(ERR_ABRT),
            0xEF => {
                self.features_set.push(self.features);
                self.status = DRDY | DSC;
            }
            0xE0 | 0xE7 => self.status = DRDY | DSC,
            _ => self.fail(ERR_ABRT),
        }
    }

    fn fail(&mut self, error: u8) {
        self.error = error;
        self.status = DRDY | DSC | ERR;
        self.transfer = Transfer::Idle;
    }

    /// The first sector the task file addresses, if all `count` exist.
    fn address(&self, count: u32) -> Result<u32, u8> {
        let lba = if self.device & 0x40 != 0 {
            if !self.lba {
                return Err(ERR_ABRT);
            }
            (self.device as u32 & 0x0F) << 24
                | (self.lba2 as u32) << 16
                | (self.lba1 as u32) << 8
                | self.lba0 as u32
        } else {
            let (cylinders, heads, sectors) = self.geometry;
            let cylinder = (self.lba2 as u32) << 8 | self.lba1 as u32;
            let head = self.device as u32 & 0x0F;
            let sector = self.lba0 as u32;
            if cylinder >= cylinders as u32
                || head >= heads as u32
                || sector == 0
                || sector > sectors as u32
            {
                return Err(ERR_IDNF);
            }
            (cylinder * heads as u32 + head) * sectors as u32 + sector - 1
        };
        if lba + count > self.sectors() {
            return Err(ERR_IDNF);
        }
        Ok(lba)
    }

    fn read_next(&mut self, lba: u32, left: u32) {
        if self.bad_sectors.contains(&lba) {
            self.fail(ERR_UNC_WP);
            if self.drq_after_error {
                self.status |= DRQ;
            }
        } else {
            self.transfer = Transfer::Read { lba, left };
            self.status = DRDY | DSC | DRQ;
        }
    }

    fn check_data_phase(&self, len: usize, now_ms: u32) {
        assert!(
            !self.is_busy(now_ms) && self.status & DRQ != 0,
            "data register accessed without DRQ"
        );
        assert_eq!(len, SECTOR, "data must move one whole sector at a time");
    }

    fn data_in(&mut self, buf: &mut [u8], now_ms: u32) {
        self.check_data_phase(buf.len(), now_ms);
        self.stale_status = Some(self.status);
        self.busy = self.busy_polls;
        match self.transfer {
            Transfer::Identify => {
                buf.copy_from_slice(&self.identify_data());
                self.transfer = Transfer::Idle;
                self.status = DRDY | DSC;
            }
            Transfer::Read { lba, left } => {
                buf.copy_from_slice(&self.sector(lba));
                if left > 1 {
                    self.read_next(lba + 1, left - 1);
                } else {
                    self.transfer = Transfer::Idle;
                    self.status = DRDY | DSC;
                }
            }
            other => panic!("data read during {other:?}"),
        }
    }

    fn data_out(&mut self, buf: &[u8], now_ms: u32) {
        self.check_data_phase(buf.len(), now_ms);
        self.stale_status = Some(self.status);
        self.busy = self.busy_polls;
        let Transfer::Write { lba, left } = self.transfer else {
            panic!("data written during {:?}", self.transfer);
        };
        if self.bad_sectors.contains(&lba) {
            self.fail(0x80);
            return;
        }
        let backed = lba
            .checked_sub(self.hole)
            .expect("write into the unbacked part of the disk");
        self.disk[backed as usize * SECTOR..][..SECTOR].copy_from_slice(buf);
        if left > 1 {
            self.transfer = Transfer::Write {
                lba: lba + 1,
                left: left - 1,
            };
        } else {
            self.transfer = Transfer::Idle;
            self.status = DRDY | DSC;
        }
    }

    fn identify_data(&self) -> [u8; SECTOR] {
        let mut words = [0u16; 256];
        let (cylinders, heads, sectors) = self.geometry;
        words[0] = 0x848A;
        words[1] = cylinders;
        words[3] = heads;
        words[6] = sectors;
        if self.lba {
            words[49] = 1 << 9;
            words[60] = self.sectors() as u16;
            words[61] = (self.sectors() >> 16) as u16;
        }
        if self.write_cache {
            words[82] = 1 << 5;
            words[83] = 0x4000;
            words[85] = 1 << 5;
        }
        let mut data = [0; SECTOR];
        for (bytes, word) in data.chunks_exact_mut(2).zip(words) {
            bytes.copy_from_slice(&word.to_le_bytes());
        }
        data
    }
}

fn decode_pc(addr: u16, command: u16, control: u16) -> Option<u16> {
    if (command..command + 8).contains(&addr) {
        Some(addr - command)
    } else if addr == control {
        Some(8)
    } else {
        None
    }
}

/// The contents `SimCard::flash` gives sector `lba`.
pub fn pattern(lba: u32) -> [u8; SECTOR] {
    let mut sector = [0; SECTOR];
    for (i, byte) in sector.iter_mut().enumerate() {
        *byte = (lba as usize * 7 + i * 13 + (i >> 8)) as u8;
    }
    sector[..4].copy_from_slice(&lba.to_le_bytes());
    sector
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    PowerOn,
    PowerOff,
    ResetAsserted,
    ResetReleased,
    Configured,
}

/// Simulated time advances a little on every socket call, so code that polls
/// while waiting makes the clock run.
const MICROS_PER_CALL: u64 = 20;

pub struct SimSocket {
    pub card: Option<SimCard>,
    pub powered: bool,
    pub reset: bool,
    /// Whether the host drives the bus (it must not before the first reset).
    pub driven: bool,
    /// Socket signal changes with their timestamps in milliseconds.
    pub signals: Vec<(u32, Signal)>,
    /// What the data bus reads as when no card drives it.
    pub floating: u8,
    micros: u64,
    /// When set, the card vanishes from the socket at this time.
    pull_at_micros: Option<u64>,
}

impl SimSocket {
    pub fn new() -> SimSocket {
        SimSocket {
            card: None,
            powered: false,
            reset: false,
            driven: false,
            signals: Vec::new(),
            floating: 0xFF,
            micros: 0,
            pull_at_micros: None,
        }
    }

    /// Has the card pulled out `ms` from now, whatever the host is doing then.
    pub fn pull_in_ms(&mut self, ms: u32) {
        self.pull_at_micros = Some(self.micros + ms as u64 * 1000);
    }

    pub fn advance_ms(&mut self, ms: u32) {
        self.micros += ms as u64 * 1000;
    }

    pub fn time_ms(&self) -> u32 {
        (self.micros / 1000) as u32
    }

    pub fn card(&mut self) -> &mut SimCard {
        self.card.as_mut().expect("no card in the socket")
    }

    fn tick(&mut self) -> u32 {
        self.micros += MICROS_PER_CALL;
        if self.pull_at_micros.is_some_and(|at| self.micros >= at) {
            self.pull_at_micros = None;
            self.card = None;
        }
        self.time_ms()
    }

    /// The card for a bus cycle, which is only legal on a running card.
    fn bus(&mut self) -> (Option<&mut SimCard>, u32) {
        assert!(
            self.powered && self.driven && !self.reset,
            "bus cycle while the card is off or in reset"
        );
        let now = self.tick();
        (self.card.as_mut(), now)
    }
}

impl Socket for SimSocket {
    fn now_ms(&mut self) -> u32 {
        self.tick()
    }

    fn card_detected(&mut self) -> bool {
        self.tick();
        self.card.is_some()
    }

    fn set_power(&mut self, on: bool) {
        let now = self.tick();
        if on != self.powered {
            self.signals.push((
                now,
                if on {
                    Signal::PowerOn
                } else {
                    Signal::PowerOff
                },
            ));
        }
        self.powered = on;
        self.driven = false;
        self.reset = false;
        if let Some(card) = &mut self.card {
            card.reset();
        }
    }

    fn set_reset(&mut self, asserted: bool) {
        assert!(self.powered, "RESET driven into an unpowered card");
        let now = self.tick();
        self.signals.push((
            now,
            if asserted {
                Signal::ResetAsserted
            } else {
                Signal::ResetReleased
            },
        ));
        self.driven = true;
        self.reset = asserted;
        if let Some(card) = &mut self.card {
            card.reset();
            card.ready_at_ms = now + card.ready_delay_ms;
        }
    }

    fn ready(&mut self) -> bool {
        let now = self.tick();
        assert!(self.powered, "READY sampled on an unpowered card");
        match &self.card {
            Some(card) => self.driven && !self.reset && now >= card.ready_at_ms,
            None => false,
        }
    }

    fn attr_read(&mut self, addr: u16) -> u8 {
        let floating = self.floating;
        let (card, _) = self.bus();
        card.map_or(floating, |card| card.attr_read(addr))
    }

    fn attr_write(&mut self, addr: u16, value: u8) {
        let (card, now) = self.bus();
        if let Some(card) = card {
            card.attr_write(addr, value, now);
        }
        if addr == ADDR_CONFIG {
            self.signals.push((now, Signal::Configured));
        }
    }

    fn io_read(&mut self, addr: u16) -> u8 {
        let floating = self.floating;
        let (card, now) = self.bus();
        card.map_or(floating, |card| card.io_read(addr, now))
    }

    fn io_write(&mut self, addr: u16, value: u8) {
        let (card, now) = self.bus();
        if let Some(card) = card {
            card.io_write(addr, value, now);
        }
    }

    fn io_read_data(&mut self, addr: u16, buf: &mut [u8]) {
        let floating = self.floating;
        let (card, now) = self.bus();
        match card {
            Some(card) => {
                assert_eq!(
                    card.decode(addr),
                    Some(0),
                    "16-bit read outside the data register"
                );
                card.data_in(buf, now);
            }
            None => buf.fill(floating),
        }
    }

    fn io_write_data(&mut self, addr: u16, buf: &[u8]) {
        let (card, now) = self.bus();
        if let Some(card) = card {
            assert_eq!(
                card.decode(addr),
                Some(0),
                "16-bit write outside the data register"
            );
            card.data_out(buf, now);
        }
    }
}
