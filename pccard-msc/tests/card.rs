//! The slot state machine and the ATA driver against a simulated card.

mod support;

use pccard_msc::ata::TIMEOUT_MS;
use pccard_msc::block::{BlockDevice, BlockError, ErrorKind, Medium};
use pccard_msc::slot::{
    Slot, DEBOUNCE_MS, DRIVE_TIMEOUT_MS, POWER_SETTLE_MS, READY_TIMEOUT_MS, RESET_PULSE_MS,
    RESET_RECOVERY_MS,
};
use support::card::{pattern, Signal, SimCard, SimSocket, CIS_FLASH, CIS_NETWORK, SECTOR};
use support::fresh_data;

const READ_SECTORS: u8 = 0x20;
const WRITE_SECTORS: u8 = 0x30;
const READ_VERIFY: u8 = 0x40;
const STANDBY_IMMEDIATE: u8 = 0xE0;
const FLUSH_CACHE: u8 = 0xE7;

fn empty_slot() -> Slot<SimSocket> {
    Slot::new(SimSocket::new())
}

fn run_ms(slot: &mut Slot<SimSocket>, ms: u32) {
    let end = slot.socket().time_ms() + ms;
    while slot.socket().time_ms() < end {
        slot.poll();
    }
}

fn run_until_ready(slot: &mut Slot<SimSocket>) {
    let deadline = slot.socket().time_ms() + 30_000;
    while !slot.is_ready() {
        assert!(
            slot.socket().time_ms() < deadline,
            "card never became ready"
        );
        slot.poll();
    }
}

/// A slot whose card has been started and whose "changed" flag was consumed.
fn ready_slot(card: SimCard) -> Slot<SimSocket> {
    let mut slot = empty_slot();
    slot.socket().card = Some(card);
    run_until_ready(&mut slot);
    assert!(slot.take_medium_changed());
    slot
}

fn expected(lba: u32, sectors: u32) -> Vec<u8> {
    (lba..lba + sectors).flat_map(pattern).collect()
}

fn count(card: &SimCard, command: u8) -> usize {
    card.commands.iter().filter(|&&c| c == command).count()
}

#[test]
fn empty_socket_stays_unpowered() {
    let mut slot = empty_slot();
    run_ms(&mut slot, 1_000);
    assert_eq!(slot.medium(), Medium::Absent);
    assert!(slot.socket().signals.is_empty());
    assert!(!slot.take_medium_changed());
}

#[test]
fn insertion_runs_the_power_up_sequence() {
    let mut slot = empty_slot();
    run_ms(&mut slot, 50);
    let inserted = slot.socket().time_ms();
    slot.socket().card = Some(SimCard::flash(4096));

    run_ms(&mut slot, DEBOUNCE_MS / 2);
    assert_eq!(slot.medium(), Medium::Absent);
    assert!(
        !slot.socket().powered,
        "power applied before the contacts settled"
    );

    run_ms(&mut slot, DEBOUNCE_MS);
    assert_eq!(slot.medium(), Medium::Loading);
    assert!(slot.socket().powered && !slot.socket().driven);

    run_until_ready(&mut slot);
    let signals = slot.socket().signals.clone();
    let [(on, Signal::PowerOn), (asserted, Signal::ResetAsserted), (released, Signal::ResetReleased), (configured, Signal::Configured)] =
        signals[..]
    else {
        panic!("unexpected signal sequence: {signals:?}");
    };
    assert!(on - inserted >= DEBOUNCE_MS);
    assert!(asserted - on >= POWER_SETTLE_MS);
    assert!(released - asserted >= RESET_PULSE_MS);
    assert!(configured - released >= RESET_RECOVERY_MS);

    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: 4096,
            write_protected: false
        }
    );
    assert!(slot.take_medium_changed());
    assert!(!slot.take_medium_changed());
    let card = slot.socket().card();
    assert_eq!(card.config_index(), 1);
    assert!(card.interrupt_disabled());
}

#[test]
fn contact_bounce_restarts_the_debounce() {
    let mut slot = empty_slot();
    slot.socket().card = Some(SimCard::flash(64));
    run_ms(&mut slot, DEBOUNCE_MS - 20);
    let card = slot.socket().card.take();
    run_ms(&mut slot, 5);
    slot.socket().card = card;
    run_ms(&mut slot, DEBOUNCE_MS - 20);
    assert!(!slot.socket().powered);
    run_ms(&mut slot, 30);
    assert!(slot.socket().powered);
}

#[test]
fn removal_powers_the_socket_down() {
    let mut slot = ready_slot(SimCard::flash(64));
    let card = slot.socket().card.take();
    slot.poll();
    assert!(!slot.socket().powered);
    assert_eq!(slot.medium(), Medium::Absent);
    assert_eq!(
        slot.read(0, &mut [0; SECTOR]),
        Err(BlockError {
            kind: ErrorKind::NoMedium,
            lba: 0
        })
    );

    slot.socket().card = card;
    run_until_ready(&mut slot);
    assert!(slot.take_medium_changed());
}

#[test]
fn removal_during_start_up_powers_the_socket_down() {
    let mut slot = empty_slot();
    slot.socket().card = Some(SimCard::flash(64));
    run_ms(&mut slot, DEBOUNCE_MS + POWER_SETTLE_MS / 2);
    assert!(slot.socket().powered);
    slot.socket().card = None;
    slot.poll();
    assert!(!slot.socket().powered);
    assert_eq!(slot.medium(), Medium::Absent);
}

#[test]
fn cards_that_are_not_disks_are_powered_down() {
    for cis in [CIS_NETWORK.to_vec(), vec![0xFF; 16], vec![0x00; 16]] {
        let mut slot = empty_slot();
        slot.socket().card = Some(SimCard::flash(64).with(|c| c.cis = cis));
        run_ms(&mut slot, 1_000);
        assert_eq!(slot.medium(), Medium::Incompatible);
        assert!(!slot.socket().powered);
        assert!(!slot.take_medium_changed());
        // No configuration was attempted.
        assert_eq!(slot.socket().card().config_index(), 0);

        // It stays that way until the card is pulled.
        run_ms(&mut slot, 20_000);
        assert_eq!(slot.medium(), Medium::Incompatible);
        assert!(!slot.socket().powered);
        slot.socket().card = None;
        slot.poll();
        assert_eq!(slot.medium(), Medium::Absent);
    }
}

#[test]
fn card_that_never_raises_ready_is_given_up() {
    let mut slot = empty_slot();
    slot.socket().card = Some(SimCard::flash(64).with(|c| c.ready_delay_ms = u32::MAX / 2));
    run_ms(&mut slot, READY_TIMEOUT_MS);
    assert_eq!(slot.medium(), Medium::Loading);
    run_ms(&mut slot, 1_000);
    assert_eq!(slot.medium(), Medium::Incompatible);
    assert!(!slot.socket().powered);
}

#[test]
fn drive_that_stays_busy_is_given_up() {
    let mut slot = empty_slot();
    slot.socket().card = Some(SimCard::flash(64).with(|c| c.hang = true));
    run_ms(&mut slot, DRIVE_TIMEOUT_MS);
    assert_eq!(slot.medium(), Medium::Loading);
    run_ms(&mut slot, 1_000);
    assert_eq!(slot.medium(), Medium::Incompatible);
    assert!(!slot.socket().powered);
    assert!(slot.socket().card().commands.is_empty());
}

#[test]
fn old_disk_is_given_time_to_spin_up_and_addressed_by_chs() {
    let mut slot = empty_slot();
    slot.socket().card = Some(SimCard::old_disk(40, 4, 17));
    run_ms(&mut slot, 2_500);
    assert_eq!(slot.medium(), Medium::Loading);
    run_until_ready(&mut slot);
    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: 40 * 4 * 17,
            write_protected: false
        }
    );
    assert_eq!(slot.socket().card().config_index(), 2);

    // Single sectors at every kind of boundary, then runs across them.
    for lba in [0, 1, 16, 17, 67, 68, 1000, 2719] {
        let mut sector = [0; SECTOR];
        slot.read(lba, &mut sector).unwrap();
        assert_eq!(sector, pattern(lba), "sector {lba}");
    }
    for (lba, sectors) in [(0, 40), (10, 100), (2700, 20)] {
        let mut buf = vec![0; sectors as usize * SECTOR];
        slot.read(lba, &mut buf).unwrap();
        assert_eq!(buf, expected(lba, sectors));
    }

    let data = fresh_data(70, 3);
    slot.write(60, &data).unwrap();
    let card = slot.socket().card();
    assert_eq!(&card.disk[60 * SECTOR..130 * SECTOR], &data[..]);
    assert_eq!(card.sector(59), pattern(59));
    assert_eq!(card.sector(130), pattern(130));
}

#[test]
fn blocks_round_trip() {
    let mut slot = ready_slot(SimCard::flash(4096));

    let mut buf = vec![0; 8 * SECTOR];
    slot.read(100, &mut buf).unwrap();
    assert_eq!(buf, expected(100, 8));

    let data = fresh_data(8, 1);
    slot.write(100, &data).unwrap();
    slot.read(100, &mut buf).unwrap();
    assert_eq!(buf, data);

    // The neighbours are untouched, and so is the far end of the card.
    let mut buf = vec![0; SECTOR];
    for lba in [99, 108, 4095] {
        slot.read(lba, &mut buf).unwrap();
        assert_eq!(buf, pattern(lba));
    }
}

#[test]
fn large_transfers_are_split_into_256_sector_commands() {
    let mut slot = ready_slot(SimCard::flash(4096));

    let mut buf = vec![0; 600 * SECTOR];
    slot.read(1000, &mut buf).unwrap();
    assert_eq!(buf, expected(1000, 600));
    assert_eq!(count(slot.socket().card(), READ_SECTORS), 3);

    let data = fresh_data(600, 9);
    slot.write(2000, &data).unwrap();
    let card = slot.socket().card();
    assert_eq!(count(card, WRITE_SECTORS), 3);
    assert_eq!(&card.disk[2000 * SECTOR..2600 * SECTOR], &data[..]);

    slot.verify(0, 4096).unwrap();
    assert_eq!(count(slot.socket().card(), READ_VERIFY), 16);
}

#[test]
fn addresses_above_24_bits_reach_the_device_register() {
    // A device of 2^24 + 32 sectors, of which only the last 32 are backed.
    let hole = 1 << 24;
    let mut slot = ready_slot(SimCard::flash(32).with(|c| c.hole = hole));
    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: hole + 32,
            write_protected: false
        }
    );

    let data = fresh_data(2, 5);
    slot.write(hole + 3, &data).unwrap();
    let mut buf = vec![0; 2 * SECTOR];
    slot.read(hole + 3, &mut buf).unwrap();
    assert_eq!(buf, data);
    assert_eq!(
        &slot.socket().card().disk[3 * SECTOR..5 * SECTOR],
        &data[..]
    );

    // Sectors on either side of the 24-bit boundary are told apart.
    for lba in [3, hole - 1, 0x00FF_FF03] {
        slot.read(lba, &mut buf[..SECTOR]).unwrap();
        assert_eq!(buf[..SECTOR], pattern(lba));
    }
}

#[test]
fn unreadable_sector_is_reported_with_its_address() {
    let mut slot = ready_slot(SimCard::flash(4096).with(|c| c.bad_sectors = vec![37]));
    let mut buf = vec![0; 16 * SECTOR];
    assert_eq!(
        slot.read(32, &mut buf),
        Err(BlockError {
            kind: ErrorKind::Medium,
            lba: 37
        })
    );
    // The sectors before it did arrive, and the drive is usable afterwards.
    assert_eq!(buf[..5 * SECTOR], expected(32, 5)[..]);
    slot.read(38, &mut buf).unwrap();
    assert_eq!(buf, expected(38, 16));

    assert_eq!(
        slot.verify(0, 100),
        Err(BlockError {
            kind: ErrorKind::Medium,
            lba: 0
        })
    );
}

#[test]
fn unwritable_sector_is_reported_with_its_address() {
    for bad in [32, 37, 47] {
        let mut slot = ready_slot(SimCard::flash(4096).with(|c| c.bad_sectors = vec![bad]));
        assert_eq!(
            slot.write(32, &fresh_data(16, 2)),
            Err(BlockError {
                kind: ErrorKind::Medium,
                lba: bad
            })
        );
        slot.write(48, &fresh_data(16, 2)).unwrap();
    }
}

#[test]
fn write_protect_switch_is_read_from_the_pin_replacement_register() {
    let mut slot = ready_slot(SimCard::flash(64).with(|c| c.write_protect = true));
    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: 64,
            write_protected: true
        }
    );
    assert_eq!(
        slot.write(3, &fresh_data(1, 0)),
        Err(BlockError {
            kind: ErrorKind::WriteProtected,
            lba: 3
        })
    );
    assert_eq!(count(slot.socket().card(), WRITE_SECTORS), 0);
    let mut buf = [0; SECTOR];
    slot.read(3, &mut buf).unwrap();
    assert_eq!(buf, pattern(3));
}

#[test]
fn write_protection_reported_by_the_drive_itself() {
    // Without a Pin Replacement Register the switch cannot be read up front.
    let at = CIS_FLASH
        .windows(3)
        .position(|w| w == [0x00, 0x02, 0x0F])
        .unwrap();
    let mut cis = CIS_FLASH.to_vec();
    cis[at + 2] = 0x03;
    let mut slot = ready_slot(SimCard::flash(64).with(|c| {
        c.cis = cis;
        c.write_protect = true;
    }));
    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: 64,
            write_protected: false
        }
    );
    assert_eq!(
        slot.write(3, &fresh_data(1, 0)),
        Err(BlockError {
            kind: ErrorKind::WriteProtected,
            lba: 3
        })
    );
    assert_eq!(slot.socket().card().sector(3), pattern(3));
}

#[test]
fn card_pulled_mid_command_fails_fast() {
    let mut slot = ready_slot(SimCard::flash(64));
    slot.socket().card().hang = true;
    slot.socket().pull_in_ms(50);
    let before = slot.socket().time_ms();
    assert_eq!(
        slot.read(0, &mut [0; SECTOR]),
        Err(BlockError {
            kind: ErrorKind::NoMedium,
            lba: 0
        })
    );
    assert!(slot.socket().time_ms() - before < 100);
    slot.poll();
    assert!(!slot.socket().powered);
    assert_eq!(slot.medium(), Medium::Absent);
}

#[test]
fn stuck_drive_times_out_and_is_power_cycled() {
    let mut slot = ready_slot(SimCard::flash(64));
    slot.socket().card().hang = true;
    let before = slot.socket().time_ms();
    assert_eq!(
        slot.write(5, &fresh_data(1, 0)),
        Err(BlockError {
            kind: ErrorKind::Device,
            lba: 5
        })
    );
    let waited = slot.socket().time_ms() - before;
    assert!(
        (TIMEOUT_MS..TIMEOUT_MS + 100).contains(&waited),
        "waited {waited} ms"
    );
    assert!(!slot.socket().powered);
    assert!(!slot.is_ready());

    // Whatever upset the drive is gone after the power cycle.
    slot.socket().card().hang = false;
    run_until_ready(&mut slot);
    assert!(slot.take_medium_changed());
    let mut buf = [0; SECTOR];
    slot.read(5, &mut buf).unwrap();
    assert_eq!(buf, pattern(5));
}

#[test]
fn eject_flushes_parks_and_powers_down_until_reload() {
    let mut slot = ready_slot(SimCard::flash(64));
    slot.eject();
    assert!(!slot.socket().powered);
    assert_eq!(slot.medium(), Medium::Absent);
    let card = slot.socket().card();
    assert_eq!(
        card.commands[card.commands.len() - 2..],
        [FLUSH_CACHE, STANDBY_IMMEDIATE]
    );

    // Still in the socket, but left alone.
    run_ms(&mut slot, 5_000);
    assert_eq!(slot.medium(), Medium::Absent);
    assert!(!slot.socket().powered);

    slot.load();
    run_until_ready(&mut slot);
    assert!(slot.take_medium_changed());

    // Pulling an ejected card and inserting another starts normally.
    slot.eject();
    slot.socket().card = None;
    run_ms(&mut slot, 10);
    slot.socket().card = Some(SimCard::flash(128));
    run_until_ready(&mut slot);
    assert_eq!(
        slot.medium(),
        Medium::Ready {
            blocks: 128,
            write_protected: false
        }
    );
}

#[test]
fn stop_flushes_and_parks_but_keeps_the_medium() {
    let mut slot = ready_slot(SimCard::flash(64));
    slot.stop();
    let card = slot.socket().card();
    assert_eq!(
        card.commands[card.commands.len() - 2..],
        [FLUSH_CACHE, STANDBY_IMMEDIATE]
    );
    assert!(slot.is_ready());
    slot.flush().unwrap();
}

#[test]
fn write_cache_is_switched_off_where_there_is_one() {
    let mut slot = ready_slot(SimCard::flash(64).with(|c| c.write_cache = true));
    assert_eq!(slot.socket().card().features_set, [0x82]);

    let mut slot = ready_slot(SimCard::flash(64));
    assert!(slot.socket().card().features_set.is_empty());
}

#[test]
fn drive_that_keeps_drq_after_a_failed_read_is_reset_not_power_cycled() {
    let mut slot = ready_slot(SimCard::flash(4096).with(|c| {
        c.bad_sectors = vec![37];
        c.drq_after_error = true;
    }));
    slot.socket().signals.clear();
    let mut buf = vec![0; 16 * SECTOR];
    assert_eq!(
        slot.read(32, &mut buf),
        Err(BlockError {
            kind: ErrorKind::Medium,
            lba: 37
        })
    );

    // The next command gets through at once, after one soft reset.
    let before = slot.socket().time_ms();
    slot.read(38, &mut buf).unwrap();
    assert_eq!(buf, expected(38, 16));
    assert!(slot.socket().time_ms() - before < 100);
    assert_eq!(slot.socket().card().soft_resets, 1);
    assert!(
        slot.socket().signals.is_empty(),
        "the socket was power-cycled"
    );
    assert_eq!(slot.socket().card().config_index(), 1);

    // Drives that clear DRQ themselves are never reset.
    let mut slot = ready_slot(SimCard::flash(4096).with(|c| c.bad_sectors = vec![37]));
    assert!(slot.read(32, &mut buf).is_err());
    slot.read(38, &mut buf).unwrap();
    slot.write(38, &buf).unwrap();
    assert_eq!(slot.socket().card().soft_resets, 0);
}

#[test]
fn write_cache_that_cannot_be_switched_off_is_flushed_after_every_write() {
    let mut slot = ready_slot(SimCard::flash(4096).with(|c| {
        c.write_cache = true;
        c.write_cache_locked = true;
    }));
    slot.write(10, &fresh_data(600, 1)).unwrap();
    let commands = &slot.socket().card().commands;
    assert_eq!(
        commands[commands.len() - 4..],
        [WRITE_SECTORS, WRITE_SECTORS, WRITE_SECTORS, FLUSH_CACHE]
    );
    slot.write(700, &fresh_data(1, 2)).unwrap();
    assert_eq!(count(slot.socket().card(), FLUSH_CACHE), 2);

    // Where the cache could be switched off, writes are not slowed down.
    let mut slot = ready_slot(SimCard::flash(64).with(|c| c.write_cache = true));
    slot.write(10, &fresh_data(2, 1)).unwrap();
    assert_eq!(count(slot.socket().card(), FLUSH_CACHE), 0);
}

#[test]
fn empty_socket_that_reads_like_a_ready_drive_is_not_mistaken_for_one() {
    // The card is gone but the slot has not polled yet, and the undriven bus
    // happens to read 58h: not busy, ready, data on offer.
    let mut slot = ready_slot(SimCard::flash(64));
    slot.socket().floating = 0x58;
    slot.socket().card = None;

    let gone = |lba| {
        Err(BlockError {
            kind: ErrorKind::NoMedium,
            lba,
        })
    };
    let mut buf = [0; SECTOR];
    assert_eq!(slot.read(3, &mut buf), gone(3));
    assert_eq!(slot.write(3, &buf), gone(3));
    assert_eq!(slot.verify(3, 1), gone(3));
    assert_eq!(slot.flush(), gone(0));
}
