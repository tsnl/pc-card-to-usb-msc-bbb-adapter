//! Card Information Structure parsing — only as much as it takes to recognise
//! a PC Card ATA function and choose one of its I/O configurations.

use crate::socket::ADDRESS_SPACE;

const CISTPL_NULL: u8 = 0x00;
const CISTPL_DEVICE: u8 = 0x01;
const CISTPL_CONFIG: u8 = 0x1A;
const CISTPL_CFTABLE_ENTRY: u8 = 0x1B;
const CISTPL_FUNCID: u8 = 0x21;
const CISTPL_END: u8 = 0xFF;

const FUNCID_FIXED_DISK: u8 = 0x04;

/// Tuple bytes sit at even attribute-memory addresses, so this many are reachable.
const CIS_BYTES: u16 = ADDRESS_SPACE / 2;

/// Offset of the Pin Replacement Register, the highest configuration register used.
pub const PRR_OFFSET: u16 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CisError {
    /// Attribute memory does not start with a CIS.
    NoCis,
    /// The card has a CIS but is not a disk.
    NotAta,
    /// The card is a disk, but no configuration this adapter can drive was found.
    Unusable,
}

/// How to switch an ATA card to I/O mode and where its registers then are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AtaConfig {
    /// Attribute-memory address of the Configuration Option Register.
    pub config_base: u16,
    /// Which configuration registers exist (bit 0 = COR, 1 = CCSR, 2 = PRR, 3 = SCR).
    pub registers: u8,
    /// Configuration index to write to the COR.
    pub index: u8,
    /// I/O address of the ATA command block (data … status/command).
    pub command: u16,
    /// I/O address of alternate status / device control.
    pub control: u16,
}

/// Walks the tuple chain; `read(n)` returns the n-th CIS byte.
pub fn parse(mut read: impl FnMut(u16) -> u8) -> Result<AtaConfig, CisError> {
    let mut pos = 0;
    let mut started = false;
    let mut is_disk = false;
    let mut config = None;
    let mut best: Option<(TaskFile, u8)> = None;

    while pos + 1 < CIS_BYTES {
        let code = read(pos);
        if code == CISTPL_END {
            break;
        }
        if code == CISTPL_NULL {
            pos += 1;
            continue;
        }
        // A CIS in attribute memory starts with the device tuple. Requiring it
        // keeps blank cards and memory cards without a CIS from being walked
        // as if their contents were tuples.
        if !started && code != CISTPL_DEVICE {
            return Err(CisError::NoCis);
        }
        started = true;

        let link = read(pos + 1);
        let body = pos + 2;
        let mut buf = [0; 64];
        let len = (link as usize)
            .min(buf.len())
            .min((CIS_BYTES - body) as usize);
        let data = &mut buf[..len];
        if matches!(code, CISTPL_FUNCID | CISTPL_CONFIG | CISTPL_CFTABLE_ENTRY) {
            for (i, byte) in data.iter_mut().enumerate() {
                *byte = read(body + i as u16);
            }
        }
        match code {
            CISTPL_FUNCID => is_disk = data.first() == Some(&FUNCID_FIXED_DISK),
            CISTPL_CONFIG => config = parse_config(data),
            CISTPL_CFTABLE_ENTRY => {
                if let Some((index, task_file)) = parse_cftable_entry(data) {
                    if best.is_none_or(|(current, _)| task_file.rank > current.rank) {
                        best = Some((task_file, index));
                    }
                }
            }
            _ => {}
        }

        if link == 0xFF {
            break;
        }
        pos = body + link as u16;
    }

    if !started {
        return Err(CisError::NoCis);
    }
    if !is_disk {
        return Err(CisError::NotAta);
    }
    match (config, best) {
        (Some((config_base, registers)), Some((task_file, index))) => Ok(AtaConfig {
            config_base,
            registers,
            index,
            command: task_file.command,
            control: task_file.control,
        }),
        _ => Err(CisError::Unusable),
    }
}

/// CISTPL_CONFIG → (address of the configuration registers, presence mask).
fn parse_config(data: &[u8]) -> Option<(u16, u8)> {
    let sizes = *data.first()?;
    let addr_bytes = (sizes & 0x03) as usize + 1;
    let base = little_endian(data.get(2..2 + addr_bytes)?);
    let registers = *data.get(2 + addr_bytes)?;
    let reachable =
        base.is_multiple_of(2) && base.saturating_add(PRR_OFFSET as u32) < ADDRESS_SPACE as u32;
    reachable.then_some((base as u16, registers))
}

#[derive(Clone, Copy)]
struct TaskFile {
    command: u16,
    control: u16,
    /// Higher is preferred.
    rank: u8,
}

/// CISTPL_CFTABLE_ENTRY → (configuration index, ATA register addresses), for
/// entries that describe an I/O space laid out the way PC Card ATA defines.
fn parse_cftable_entry(mut data: &[u8]) -> Option<(u8, TaskFile)> {
    let d = &mut data;
    let first = take(d)?;
    let index = first & 0x3F;
    if first & 0x80 != 0 {
        take(d)?; // interface description
    }
    let features = take(d)?;
    for _ in 0..features & 0x03 {
        skip_power(d)?;
    }
    if features & 0x04 != 0 {
        skip_timing(d)?;
    }
    if features & 0x08 == 0 {
        return None; // no I/O space: a memory-mapped or power-only entry
    }

    let io = take(d)?;
    let task_file = if io & 0x80 == 0 {
        // No address ranges: the card decodes just this many address lines,
        // so its registers appear from address 0.
        let lines = io & 0x1F;
        contiguous(0, 1u32.checked_shl(lines as u32)?)?
    } else {
        let ranges = take(d)?;
        let count = (ranges & 0x0F) + 1;
        let addr_bytes = field_size(ranges >> 4);
        let len_bytes = field_size(ranges >> 6);
        let mut range = || {
            let base = little_endian(take_n(d, addr_bytes)?);
            let len = little_endian(take_n(d, len_bytes)?).saturating_add(1);
            Some((base, len))
        };
        match count {
            1 => {
                let (base, len) = range()?;
                contiguous(base, len)?
            }
            2 => {
                // The PC-compatible layout: command block, then control block.
                let (command, command_len) = range()?;
                let (control, _) = range()?;
                if command_len < 8 || !usable_base(command, 8) {
                    return None;
                }
                TaskFile {
                    command: command as u16,
                    control: u16::try_from(control).ok().filter(|&c| c < ADDRESS_SPACE)?,
                    rank: 1,
                }
            }
            _ => return None,
        }
    };
    Some((index, task_file))
}

/// Sixteen registers in one block: command block at +0, alternate status /
/// device control at +14. Preferred, as the card decodes four address lines only.
fn contiguous(base: u32, len: u32) -> Option<TaskFile> {
    if len < 16 || !usable_base(base, 16) {
        return None;
    }
    Some(TaskFile {
        command: base as u16,
        control: base as u16 + 0x0E,
        rank: 2,
    })
}

/// Can `len` registers at `base` be reached? The base must be even as well:
/// the data register is accessed 16 bits wide.
fn usable_base(base: u32, len: u32) -> bool {
    base.is_multiple_of(2) && base.saturating_add(len) <= ADDRESS_SPACE as u32
}

/// A power description: a parameter-selection byte, then for each selected
/// parameter one byte plus extension bytes for as long as bit 7 is set.
fn skip_power(d: &mut &[u8]) -> Option<()> {
    let selected = take(d)?;
    for _ in 0..(selected & 0x7F).count_ones() {
        while take(d)? & 0x80 != 0 {}
    }
    Some(())
}

/// A timing description: a scale byte whose three fields each announce one
/// more byte unless they are all ones.
fn skip_timing(d: &mut &[u8]) -> Option<()> {
    let scales = take(d)?;
    let present = (scales & 0x03 != 0x03) as usize
        + (scales & 0x1C != 0x1C) as usize
        + (scales & 0xE0 != 0xE0) as usize;
    take_n(d, present)?;
    Some(())
}

/// Decodes the 2-bit "size of field" codes of an I/O range descriptor.
fn field_size(code: u8) -> usize {
    match code & 0x03 {
        3 => 4,
        n => n as usize,
    }
}

fn take(d: &mut &[u8]) -> Option<u8> {
    let (&first, rest) = d.split_first()?;
    *d = rest;
    Some(first)
}

fn take_n<'a>(d: &mut &'a [u8], n: usize) -> Option<&'a [u8]> {
    if n > d.len() {
        return None;
    }
    let (head, rest) = d.split_at(n);
    *d = rest;
    Some(head)
}

fn little_endian(bytes: &[u8]) -> u32 {
    bytes.iter().rev().fold(0, |acc, &b| acc << 8 | b as u32)
}
