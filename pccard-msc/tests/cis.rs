mod support;

use pccard_msc::cis::{parse, AtaConfig, CisError};
use support::card::{CIS_FLASH, CIS_NETWORK, CIS_PRIMARY_SECONDARY};

/// Parses `cis` as the start of attribute memory that reads `beyond` after it.
fn parse_padded(cis: &[u8], beyond: u8) -> Result<AtaConfig, CisError> {
    parse(|n| cis.get(n as usize).copied().unwrap_or(beyond))
}

fn parse_bytes(cis: &[u8]) -> Result<AtaConfig, CisError> {
    parse_padded(cis, 0xFF)
}

/// Replaces the one occurrence of `from` in `cis`.
fn patched(cis: &[u8], from: &[u8], to: &[u8]) -> Vec<u8> {
    let at = cis
        .windows(from.len())
        .position(|w| w == from)
        .expect("pattern not in CIS");
    let mut out = cis.to_vec();
    out.splice(at..at + from.len(), to.iter().copied());
    out
}

#[test]
fn flash_card_is_configured_for_contiguous_io() {
    assert_eq!(
        parse_bytes(CIS_FLASH),
        Ok(AtaConfig {
            config_base: 0x200,
            registers: 0x0F,
            index: 1,
            command: 0x000,
            control: 0x00E,
        })
    );
}

#[test]
fn pc_compatible_configuration_is_used_when_it_is_all_there_is() {
    assert_eq!(
        parse_bytes(CIS_PRIMARY_SECONDARY),
        Ok(AtaConfig {
            config_base: 0x200,
            registers: 0x0F,
            index: 2,
            command: 0x1F0,
            control: 0x3F6,
        })
    );
}

#[test]
fn contiguous_io_described_as_a_range_is_placed_at_its_base() {
    // Entry 1 rewritten from "4 address lines" to one explicit range 0x100..0x110.
    let cis = patched(
        CIS_FLASH,
        &[0x1B, 0x0A, 0xC1, 0x41, 0x99, 0x01, 0x55, 0x64],
        &[
            0x1B, 0x0E, 0xC1, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x60, 0x00, 0x01, 0x0F,
        ],
    );
    let config = parse_bytes(&cis).unwrap();
    assert_eq!(
        (config.index, config.command, config.control),
        (1, 0x100, 0x10E)
    );
}

#[test]
fn power_and_timing_descriptions_are_skipped() {
    let cis = [
        0x01, 0x03, 0xD9, 0x01, 0xFF, // DEVICE
        0x21, 0x02, 0x04, 0x01, // FUNCID
        0x1A, 0x05, 0x01, 0x01, 0x00, 0x02, 0x03, // CONFIG
        0x1B, 0x12, 0xC1, 0x41, 0x0F, // entry 1: three power descriptions, timing, I/O
        0x07, 0x55, 0xB5, 0x1E, 0x55, // Vcc: nominal, minimum (with extension), maximum
        0x01, 0x55, // Vpp1: nominal
        0x03, 0x8E, 0x8E, 0x00, 0x55, // Vpp2: nominal (two extensions), minimum
        0xFC, 0x0A, // timing: WAIT scale only
        0x64, // I/O: four address lines
        0xFF,
    ];
    let config = parse_bytes(&cis).unwrap();
    assert_eq!(
        (config.index, config.command, config.control),
        (1, 0x000, 0x00E)
    );
    assert_eq!(config.registers, 0x03);
}

#[test]
fn other_functions_are_not_ata() {
    assert_eq!(parse_bytes(CIS_NETWORK), Err(CisError::NotAta));
    // No FUNCID at all.
    let cis = patched(CIS_FLASH, &[0x21, 0x02, 0x04, 0x01], &[]);
    assert_eq!(parse_bytes(&cis), Err(CisError::NotAta));
}

#[test]
fn memory_without_a_cis_is_recognised() {
    assert_eq!(parse_bytes(&[]), Err(CisError::NoCis));
    assert_eq!(parse_padded(&[], 0x00), Err(CisError::NoCis));
    // Whatever a memory card happens to hold.
    assert_eq!(
        parse_bytes(&[0x55, 0xAA, 0x12, 0x34, 0x56]),
        Err(CisError::NoCis)
    );
    assert_eq!(parse_padded(&[], 0x1B), Err(CisError::NoCis));
}

#[test]
fn disks_without_a_usable_configuration_are_rejected() {
    // Only the memory-mapped entry is left.
    let end_of_entry_0 = CIS_FLASH
        .windows(2)
        .position(|w| w == [0x1B, 0x06])
        .unwrap();
    let mut cis = CIS_FLASH[..end_of_entry_0].to_vec();
    cis.push(0xFF);
    assert_eq!(parse_bytes(&cis), Err(CisError::Unusable));

    // Configuration registers beyond the eleven address lines.
    let cis = patched(
        CIS_FLASH,
        &[0x1A, 0x05, 0x01, 0x03, 0x00, 0x02],
        &[0x1A, 0x05, 0x01, 0x03, 0x00, 0x08],
    );
    assert_eq!(parse_bytes(&cis), Err(CisError::Unusable));

    // No CISTPL_CONFIG.
    let cis = patched(CIS_FLASH, &[0x1A, 0x05, 0x01, 0x03, 0x00, 0x02, 0x0F], &[]);
    assert_eq!(parse_bytes(&cis), Err(CisError::Unusable));

    // I/O ranges beyond the eleven address lines.
    let cis = patched(
        CIS_PRIMARY_SECONDARY,
        &[0xF0, 0x01, 0x07, 0xF6, 0x03, 0x01],
        &[0xF0, 0x11, 0x07, 0xF6, 0x13, 0x01],
    );
    let cis = patched(
        &cis,
        &[0x70, 0x01, 0x07, 0x76, 0x03, 0x01],
        &[0x70, 0x11, 0x07, 0x76, 0x13, 0x01],
    );
    assert_eq!(parse_bytes(&cis), Err(CisError::Unusable));

    // A command block at an odd address: its data register could not be
    // accessed 16 bits wide.
    let cis = patched(
        CIS_PRIMARY_SECONDARY,
        &[0xF0, 0x01, 0x07],
        &[0xF1, 0x01, 0x07],
    );
    let cis = patched(&cis, &[0x70, 0x01, 0x07], &[0x71, 0x01, 0x07]);
    assert_eq!(parse_bytes(&cis), Err(CisError::Unusable));
}

#[test]
fn damaged_chains_never_panic() {
    // Every truncation of a good CIS, continued by different kinds of junk,
    // and every single-byte corruption of it.
    for cis in [CIS_FLASH, CIS_PRIMARY_SECONDARY, CIS_NETWORK] {
        for len in 0..cis.len() {
            for beyond in [0x00, 0x1B, 0x7F, 0x80, 0xFE, 0xFF] {
                let _ = parse_padded(&cis[..len], beyond);
            }
        }
        for at in 0..cis.len() {
            for value in [0x00, 0x01, 0x0F, 0x1A, 0x1B, 0x7F, 0x80, 0xC0, 0xFE, 0xFF] {
                let mut damaged = cis.to_vec();
                damaged[at] = value;
                let _ = parse_bytes(&damaged);
            }
        }
    }
}
