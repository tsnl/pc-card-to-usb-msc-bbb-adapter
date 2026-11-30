//! The whole stack as a USB host sees it: `usb-device`, the Bulk-Only
//! Transport class, the SCSI layer and the slot, with a simulated card behind.

mod support;

use support::card::{pattern, SimCard, SECTOR};
use support::fresh_data;
use support::usb::{
    cbw, rw10, Data, Refusal, Rig, TransferError, BULK, FAILED, PASSED, PHASE_ERROR,
};
use usb_device::UsbDirection;

const BULK_IN: u8 = 0x80 | BULK as u8;
const BULK_OUT: u8 = BULK as u8;

const TEST_UNIT_READY: [u8; 6] = [0x00, 0, 0, 0, 0, 0];
const READ_CAPACITY: [u8; 10] = [0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0];

const NOT_READY_NO_MEDIUM: (u8, u8, u8) = (0x2, 0x3A, 0x00);
const NOT_READY_BECOMING_READY: (u8, u8, u8) = (0x2, 0x04, 0x01);
const UNIT_ATTENTION_MEDIUM_CHANGED: (u8, u8, u8) = (0x6, 0x28, 0x00);

fn ready_rig() -> Rig {
    Rig::with_card(SimCard::flash(4096))
}

fn expected(lba: u32, sectors: u32) -> Vec<u8> {
    (lba..lba + sectors).flat_map(pattern).collect()
}

fn inquiry(alloc: u8) -> [u8; 6] {
    [0x12, 0, 0, 0, alloc, 0]
}

/// Both bulk pipes answer with STALL.
fn assert_wedged(rig: &mut Rig) {
    rig.pump();
    assert_eq!(rig.host.send(BULK, &[0; 31]), Err(Refusal::Stall));
    assert_eq!(rig.host.receive(BULK), Err(Refusal::Stall));
}

#[test]
fn enumerates_as_bulk_only_scsi_mass_storage() {
    let mut rig = Rig::new(16);

    let device = rig.control_in(0x80, 6, 0x0100, 0, 18).unwrap();
    assert_eq!(device.len(), 18);
    assert_eq!(device[4..7], [0, 0, 0], "class is defined per interface");
    assert_eq!(device[17], 1, "one configuration");

    rig.control_out(0x00, 5, 7, 0).unwrap();
    assert_eq!(rig.host.address(), 7);

    let config = rig.control_in(0x80, 6, 0x0200, 0, 255).unwrap();
    assert_eq!(config.len(), 9 + 9 + 7 + 7);
    assert_eq!(u16::from_le_bytes([config[2], config[3]]), 32);
    assert_eq!(config[4], 1, "one interface");
    let interface = &config[9..18];
    assert_eq!(interface[4], 2, "two endpoints");
    assert_eq!(
        interface[5..8],
        [0x08, 0x06, 0x50],
        "mass storage, SCSI, bulk-only"
    );
    let mut endpoints: Vec<_> = config[18..].chunks(7).map(<[u8]>::to_vec).collect();
    endpoints.sort();
    // length, type, address, attributes (bulk), max packet size (64), interval
    assert_eq!(endpoints[0], [7, 5, BULK_OUT, 0x02, 64, 0, 0]);
    assert_eq!(endpoints[1], [7, 5, BULK_IN, 0x02, 64, 0, 0]);

    rig.control_out(0x00, 9, 1, 0).unwrap();
    assert_eq!(rig.get_max_lun().unwrap(), [0]);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
}

#[test]
fn malformed_class_requests_are_stalled() {
    let mut rig = ready_rig();
    // Get Max LUN with a wValue, a wrong length, or for another interface.
    assert_eq!(
        rig.control_in(0xA1, 0xFE, 1, 0, 1),
        Err(TransferError::Stall)
    );
    assert_eq!(
        rig.control_in(0xA1, 0xFE, 0, 0, 2),
        Err(TransferError::Stall)
    );
    assert_eq!(
        rig.control_in(0xA1, 0xFE, 0, 1, 1),
        Err(TransferError::Stall)
    );
    // Mass Storage Reset with a wValue; an undefined class request.
    assert_eq!(rig.control_out(0x21, 0xFF, 1, 0), Err(TransferError::Stall));
    assert_eq!(rig.control_out(0x21, 0xFD, 0, 0), Err(TransferError::Stall));
    assert_eq!(
        rig.control_in(0xA1, 0xFD, 0, 0, 1),
        Err(TransferError::Stall)
    );
    // None of that disturbed the transport.
    assert_eq!(rig.get_max_lun().unwrap(), [0]);
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn inquiry_describes_a_removable_disk() {
    let mut rig = Rig::new(16);
    let (data, csw) = rig.command(&inquiry(36), Data::In(36));
    assert_eq!((csw.status, csw.residue), (PASSED, 0));
    assert_eq!(data.len(), 36);
    assert_eq!(data[..8], [0x00, 0x80, 0x04, 0x02, 31, 0, 0, 0]);
    assert_eq!(&data[8..16], b"TESTVEND");
    assert_eq!(&data[16..32], b"Test Card Reader");
    assert_eq!(&data[32..36], b"1.23");

    // A host that asks for more gets what there is, and is told the difference.
    let (data, csw) = rig.command(&inquiry(255), Data::In(255));
    assert_eq!((data.len(), csw.status, csw.residue), (36, PASSED, 219));
    // A host that asks for less gets less.
    let (data, csw) = rig.command(&inquiry(5), Data::In(5));
    assert_eq!(
        (data, csw.status, csw.residue),
        (vec![0x00, 0x80, 0x04, 0x02, 31], PASSED, 0)
    );

    // Vital product data pages are not offered.
    let (data, csw) = rig.command(&[0x12, 0x01, 0x80, 0, 255, 0], Data::In(255));
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 255));
    assert_eq!(rig.request_sense(), (0x5, 0x24, 0x00));
}

#[test]
fn empty_socket_reports_medium_not_present() {
    let mut rig = Rig::new(16);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    // Sense data is reported once.
    assert_eq!(rig.request_sense(), (0, 0, 0));

    // Commands that need the medium fail without a data phase.
    let (data, csw) = rig.command(&READ_CAPACITY, Data::In(8));
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 8));
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    let (data, csw) = rig.read10(0, 1);
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 512));
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    let csw = rig.write10(0, &fresh_data(1, 0));
    assert_eq!((csw.status, csw.residue), (FAILED, 512));
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
}

#[test]
fn insertion_is_announced_once_as_a_unit_attention() {
    let mut rig = Rig::new(16);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);

    rig.insert(SimCard::flash(4096));
    rig.run_ms(250);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_BECOMING_READY);

    rig.run_until_ready();
    // INQUIRY and REQUEST SENSE neither report nor consume the attention.
    assert_eq!(rig.command(&inquiry(36), Data::In(36)).1.status, PASSED);
    assert_eq!(rig.request_sense(), (0, 0, 0));
    let (data, csw) = rig.command(&READ_CAPACITY, Data::In(8));
    assert_eq!((data.len(), csw.status), (0, FAILED));
    assert_eq!(rig.request_sense(), UNIT_ATTENTION_MEDIUM_CHANGED);

    assert_eq!(rig.test_unit_ready(), PASSED);
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn capacity_is_reported_in_both_formats() {
    let mut rig = ready_rig();
    let (data, csw) = rig.command(&READ_CAPACITY, Data::In(8));
    assert_eq!((csw.status, csw.residue), (PASSED, 0));
    assert_eq!(data, [0x00, 0x00, 0x0F, 0xFF, 0x00, 0x00, 0x02, 0x00]);

    let (data, csw) = rig.command(&[0x23, 0, 0, 0, 0, 0, 0, 0, 252, 0], Data::In(252));
    assert_eq!((csw.status, csw.residue), (PASSED, 240));
    assert_eq!(
        data,
        [0, 0, 0, 8, 0x00, 0x00, 0x10, 0x00, 0x02, 0x00, 0x02, 0x00]
    );
}

#[test]
fn read10_returns_the_cards_data() {
    // The rig's buffer holds 16 blocks: cover less, exactly, and more than that.
    let mut rig = ready_rig();
    for (lba, blocks) in [(0, 1), (5, 16), (7, 17), (100, 100), (4095, 1), (3840, 256)] {
        let (data, csw) = rig.read10(lba, blocks);
        assert_eq!(
            (csw.status, csw.residue),
            (PASSED, 0),
            "read of {blocks} at {lba}"
        );
        assert!(
            data == expected(lba, blocks as u32),
            "read of {blocks} at {lba}"
        );
    }
    assert!(rig.msc.take_activity());
    assert!(!rig.msc.take_activity());
}

#[test]
fn write10_stores_the_hosts_data() {
    let mut rig = ready_rig();
    for (lba, blocks, seed) in [(10, 1, 1), (20, 16, 2), (40, 33, 3), (4000, 96, 4)] {
        let data = fresh_data(blocks, seed);
        let csw = rig.write10(lba, &data);
        assert_eq!((csw.status, csw.residue), (PASSED, 0));
        let start = lba as usize * SECTOR;
        assert!(rig.card().disk[start..start + data.len()] == data[..]);
        let (read_back, _) = rig.read10(lba, blocks as u16);
        assert!(read_back == data);
    }
    // Blocks next to the written ranges are untouched.
    for lba in [9, 11, 19, 36, 39, 73, 3999] {
        assert_eq!(rig.card().sector(lba), pattern(lba), "block {lba}");
    }
}

#[test]
fn random_io_matches_a_model() {
    for buffer_blocks in [1, 3, 16] {
        let sectors = 512;
        let mut rig = Rig::new(buffer_blocks);
        rig.insert(SimCard::flash(sectors));
        rig.run_until_ready();
        rig.test_unit_ready();
        let mut model = expected(0, sectors);

        let mut state = 0x2545_F491u32;
        let mut random = |bound: u32| {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state % bound
        };
        for step in 0..150 {
            let blocks = 1 + random(40);
            let lba = random(sectors - blocks + 1);
            let range = lba as usize * SECTOR..(lba + blocks) as usize * SECTOR;
            if random(2) == 0 {
                let data = fresh_data(blocks as usize, step as u8);
                assert_eq!(rig.write10(lba, &data).status, PASSED);
                model[range].copy_from_slice(&data);
            } else {
                let (data, csw) = rig.read10(lba, blocks as u16);
                assert_eq!((csw.status, csw.residue), (PASSED, 0));
                assert!(
                    data == model[range],
                    "step {step}: read of {blocks} at {lba}"
                );
            }
        }
        assert!(rig.card().disk == model);
    }
}

#[test]
fn transfers_beyond_the_end_are_refused() {
    let mut rig = ready_rig();
    let (data, csw) = rig.read10(4090, 10);
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 5120));
    assert_eq!(rig.request_sense(), (0x5, 0x21, 0x00));
    let (data, csw) = rig.read10(4096, 1);
    assert_eq!((data.len(), csw.status), (0, FAILED));
    assert_eq!(rig.request_sense(), (0x5, 0x21, 0x00));
    let (_, csw) = rig.read10(u32::MAX, 2);
    assert_eq!(csw.status, FAILED);

    let csw = rig.write10(4090, &fresh_data(10, 0));
    assert_eq!((csw.status, csw.residue), (FAILED, 5120));
    assert_eq!(rig.request_sense(), (0x5, 0x21, 0x00));
    assert_eq!(rig.card().sector(4090), pattern(4090));

    // Zero blocks are fine anywhere up to and including the end.
    for lba in [0, 4096] {
        assert_eq!(
            rig.command(&rw10(0x28, lba, 0), Data::None).1.status,
            PASSED
        );
        assert_eq!(
            rig.command(&rw10(0x2A, lba, 0), Data::None).1.status,
            PASSED
        );
    }
}

/// Section 6.7 of the Bulk-Only Transport specification: every combination
/// of what the host announces (Hn, Hi, Ho) and what the device intends
/// (Dn, Di, Do).
#[test]
fn the_thirteen_cases() {
    let mut rig = ready_rig();
    let read = |blocks| rw10(0x28, 8, blocks);
    let write = |blocks| rw10(0x2A, 8, blocks);
    let block = fresh_data(1, 7);
    let two_blocks = fresh_data(2, 8);
    let untouched = |rig: &mut Rig| (8..12).all(|lba| rig.card().sector(lba) == pattern(lba));

    // (1) Hn = Dn
    let (_, csw) = rig.command(&TEST_UNIT_READY, Data::None);
    assert_eq!((csw.status, csw.residue), (PASSED, 0));

    // (2) Hn < Di
    assert_eq!(rig.command(&read(1), Data::None).1.status, PHASE_ERROR);
    rig.reset_recovery();

    // (3) Hn < Do
    assert_eq!(rig.command(&write(1), Data::None).1.status, PHASE_ERROR);
    rig.reset_recovery();
    assert!(untouched(&mut rig));

    // (4) Hi > Dn: the data phase is ended by a zero-length packet.
    let (data, csw) = rig.command(&TEST_UNIT_READY, Data::In(512));
    assert_eq!((data.len(), csw.status, csw.residue), (0, PASSED, 512));

    // (5) Hi > Di: likewise after the data, as it ends on a packet boundary.
    let (data, csw) = rig.command(&read(1), Data::In(2048));
    assert_eq!((csw.status, csw.residue), (PASSED, 1536));
    assert!(data == expected(8, 1));

    // (6) Hi = Di
    let (data, csw) = rig.command(&read(2), Data::In(1024));
    assert_eq!((csw.status, csw.residue), (PASSED, 0));
    assert!(data == expected(8, 2));

    // (7) Hi < Di
    let (data, csw) = rig.command(&read(2), Data::In(512));
    assert_eq!((data.len(), csw.status), (0, PHASE_ERROR));
    rig.reset_recovery();

    // (8) Hi <> Do
    let (data, csw) = rig.command(&write(1), Data::In(512));
    assert_eq!((data.len(), csw.status), (0, PHASE_ERROR));
    rig.reset_recovery();
    assert!(untouched(&mut rig));

    // (9) Ho > Dn: the data is accepted and dropped.
    let (_, csw) = rig.command(&TEST_UNIT_READY, Data::Out(&block));
    assert_eq!((csw.status, csw.residue), (PASSED, 512));

    // (10) Ho <> Di
    assert_eq!(
        rig.command(&read(1), Data::Out(&block)).1.status,
        PHASE_ERROR
    );
    rig.reset_recovery();

    // (13) Ho < Do
    assert_eq!(
        rig.command(&write(2), Data::Out(&block)).1.status,
        PHASE_ERROR
    );
    rig.reset_recovery();
    assert!(untouched(&mut rig));

    // (11) Ho > Do: what the command covers is written, the rest dropped.
    let (_, csw) = rig.command(&write(1), Data::Out(&two_blocks));
    assert_eq!((csw.status, csw.residue), (PASSED, 512));
    assert!(rig.card().sector(8)[..] == two_blocks[..512]);
    assert_eq!(rig.card().sector(9), pattern(9));

    // (12) Ho = Do
    let (_, csw) = rig.command(&write(2), Data::Out(&two_blocks));
    assert_eq!((csw.status, csw.residue), (PASSED, 0));
    assert!(rig.card().disk[8 * SECTOR..10 * SECTOR] == two_blocks[..]);

    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn invalid_cbw_stalls_both_pipes_until_reset_recovery() {
    let good = cbw(1, 0, false, 0, &TEST_UNIT_READY);
    let mut bad_signature = good;
    bad_signature[0] = b'X';
    let mut reserved_flags = good;
    reserved_flags[12] = 0x01;
    let mut no_command = good;
    no_command[14] = 0;
    let mut long_command = good;
    long_command[14] = 17;
    let mut too_long = good.to_vec();
    too_long.push(0);

    for packet in [
        &bad_signature[..],
        &reserved_flags,
        &no_command,
        &long_command,
        &good[..30],
        &too_long,
        &[],
    ] {
        let mut rig = ready_rig();
        rig.host.send(BULK, packet).unwrap();
        assert_wedged(&mut rig);

        // Clear Feature is answered, but the halt stays.
        rig.clear_halt(BULK_IN).unwrap();
        rig.clear_halt(BULK_OUT).unwrap();
        assert_wedged(&mut rig);
        // Get Status agrees.
        assert_eq!(
            rig.control_in(0x82, 0, 0, BULK_IN as u16, 2).unwrap(),
            [1, 0]
        );
        assert_eq!(
            rig.control_in(0x82, 0, 0, BULK_OUT as u16, 2).unwrap(),
            [1, 0]
        );

        // The reset itself leaves the halts for the host to clear.
        rig.mass_storage_reset().unwrap();
        assert_wedged(&mut rig);
        rig.clear_halt(BULK_IN).unwrap();
        rig.clear_halt(BULK_OUT).unwrap();
        assert!(!rig.host.is_stalled(BULK, UsbDirection::In));
        assert!(!rig.host.is_stalled(BULK, UsbDirection::Out));

        assert_eq!(rig.test_unit_ready(), PASSED);
        let (data, _) = rig.read10(3, 1);
        assert!(data == expected(3, 1));
    }
}

#[test]
fn bus_reset_ends_the_wedge_and_any_transfer() {
    let mut rig = ready_rig();
    rig.host.send(BULK, b"not a command block wrapper").unwrap();
    assert_wedged(&mut rig);
    rig.host.bus_reset();
    rig.pump();
    assert_eq!(rig.test_unit_ready(), PASSED);

    // In the middle of a data-in phase.
    rig.send_cbw(&rw10(0x28, 0, 64), Data::In(64 * 512), 0);
    rig.bulk_in(1024).unwrap();
    rig.host.bus_reset();
    rig.pump();
    assert_eq!(rig.test_unit_ready(), PASSED);

    // In the middle of a data-out phase.
    rig.send_cbw(&rw10(0x2A, 0, 64), Data::Out(&[0; 64 * 512]), 0);
    rig.bulk_out(&[0xEE; 1000]).unwrap();
    rig.host.bus_reset();
    rig.pump();
    assert_eq!(rig.test_unit_ready(), PASSED);
    assert_eq!(
        rig.card().sector(0),
        pattern(0),
        "a partial chunk must not be written"
    );
}

#[test]
fn selecting_the_configuration_again_restarts_the_transport() {
    let mut rig = ready_rig();

    // Out of the wedged state.
    rig.host.send(BULK, b"not a command block wrapper").unwrap();
    assert_wedged(&mut rig);
    rig.control_out(0x00, 9, 1, 0).unwrap();
    assert!(!rig.host.is_stalled(BULK, UsbDirection::In));
    assert!(!rig.host.is_stalled(BULK, UsbDirection::Out));
    assert_eq!(rig.test_unit_ready(), PASSED);

    // Out of the middle of a data phase. As with a Mass Storage Reset, the
    // packet already queued is the controller glue's to withdraw.
    rig.send_cbw(&rw10(0x28, 0, 64), Data::In(64 * 512), 0);
    rig.bulk_in(1024).unwrap();
    rig.control_out(0x00, 9, 1, 0).unwrap();
    let _stale = rig.host.receive(BULK);
    assert_eq!(rig.test_unit_ready(), PASSED);
    let (data, csw) = rig.read10(9, 2);
    assert_eq!(csw.status, PASSED);
    assert!(data == expected(9, 2));
}

#[test]
fn mass_storage_reset_abandons_the_command_in_progress() {
    let mut rig = ready_rig();

    // Data-out: the host gives up half way through.
    let data = fresh_data(64, 1);
    rig.send_cbw(&rw10(0x2A, 0, 64), Data::Out(&data), 0);
    rig.bulk_out(&data[..20 * SECTOR + 100]).unwrap();
    rig.reset_recovery();
    assert_eq!(rig.test_unit_ready(), PASSED);
    // Whole buffers that had arrived were written; the partial one was not.
    assert!(rig.card().disk[..16 * SECTOR] == data[..16 * SECTOR]);
    assert_eq!(rig.card().sector(16), pattern(16));

    // Data-in: likewise. One packet was already queued for the host when the
    // reset came; the firmware flushes it out of the controller's FIFO, which
    // the test stands in for by discarding it.
    rig.send_cbw(&rw10(0x28, 100, 64), Data::In(64 * 512), 0);
    rig.bulk_in(4096).unwrap();
    rig.reset_recovery();
    let _stale = rig.host.receive(BULK);
    assert_eq!(rig.test_unit_ready(), PASSED);
    let (data, csw) = rig.read10(100, 4);
    assert_eq!(csw.status, PASSED);
    assert!(data == expected(100, 4));
}

#[test]
fn mode_sense_reports_write_protection_and_no_write_cache() {
    for write_protect in [false, true] {
        let mut rig = Rig::with_card(SimCard::flash(64).with(|c| c.write_protect = write_protect));
        let wp = if write_protect { 0x80 } else { 0x00 };

        let mut caching_page = vec![0x08, 0x12];
        caching_page.resize(20, 0);

        // The six-byte form, all pages, as Windows and Linux ask for it.
        let (data, csw) = rig.command(&[0x1A, 0, 0x3F, 0, 192, 0], Data::In(192));
        assert_eq!((csw.status, csw.residue), (PASSED, 192 - 24));
        assert_eq!(data[..4], [23, 0, wp, 0]);
        assert_eq!(data[4..], caching_page[..]);

        // The ten-byte form, caching page only.
        let (data, csw) = rig.command(&[0x5A, 0, 0x08, 0, 0, 0, 0, 0, 192, 0], Data::In(192));
        assert_eq!((csw.status, csw.residue), (PASSED, 192 - 28));
        assert_eq!(data[..8], [0, 26, 0, wp, 0, 0, 0, 0]);
        assert_eq!(data[8..], caching_page[..]);

        // Just the header.
        let (data, _) = rig.command(&[0x1A, 0, 0x3F, 0, 4, 0], Data::In(4));
        assert_eq!(data, [23, 0, wp, 0]);

        // A page that does not exist; saved values.
        let (data, csw) = rig.command(&[0x1A, 0, 0x1C, 0, 192, 0], Data::In(192));
        assert_eq!((data.len(), csw.status), (0, FAILED));
        assert_eq!(rig.request_sense(), (0x5, 0x24, 0x00));
        let (_, csw) = rig.command(&[0x1A, 0, 0xC8, 0, 192, 0], Data::In(192));
        assert_eq!(csw.status, FAILED);
        assert_eq!(rig.request_sense(), (0x5, 0x39, 0x00));
    }

    // It also answers with no card in the socket.
    let mut rig = Rig::new(16);
    let (data, csw) = rig.command(&[0x1A, 0, 0x3F, 0, 192, 0], Data::In(192));
    assert_eq!((csw.status, data[2]), (PASSED, 0x00));
}

#[test]
fn data_out_is_counted_in_bytes_not_packets() {
    // Hosts send full packets, but nothing in the protocol depends on it.
    let mut rig = ready_rig();
    let data = fresh_data(1, 9);
    rig.send_cbw(&rw10(0x2A, 77, 1), Data::Out(&data), 0);
    let mut rest = &data[..];
    for len in [50, 50, 0, 64, 64, 64, 64, 64, 64, 28] {
        let (packet, tail) = rest.split_at(len);
        rig.host.send(BULK, packet).unwrap();
        rig.pump();
        rest = tail;
    }
    assert!(rest.is_empty());
    let csw = rig.read_csw();
    assert_eq!((csw.status, csw.residue), (PASSED, 0));
    assert!(rig.card().sector(77)[..] == data[..]);
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn write_protected_card_refuses_writes() {
    let mut rig = Rig::with_card(SimCard::flash(64).with(|c| c.write_protect = true));
    let csw = rig.write10(3, &fresh_data(4, 0));
    assert_eq!((csw.status, csw.residue), (FAILED, 2048));
    assert_eq!(rig.request_sense(), (0x7, 0x27, 0x00));
    assert_eq!(rig.card().sector(3), pattern(3));
    let (data, csw) = rig.read10(3, 4);
    assert_eq!(csw.status, PASSED);
    assert!(data == expected(3, 4));
}

#[test]
fn unreadable_block_ends_the_data_phase_early() {
    // With a 4-block buffer, blocks 32..36 are sent before the failure in 37.
    let mut rig = Rig::new(4);
    rig.insert(SimCard::flash(4096).with(|c| c.bad_sectors = vec![37]));
    rig.run_until_ready();
    rig.test_unit_ready();

    let (data, csw) = rig.read10(32, 16);
    assert!(data == expected(32, 4));
    assert_eq!((csw.status, csw.residue), (FAILED, 12 * 512));
    let sense = rig.request_sense_data();
    assert_eq!(sense[0], 0xF0, "current error with valid information");
    assert_eq!((sense[2], sense[12], sense[13]), (0x3, 0x11, 0x00));
    assert_eq!(sense[3..7], 37u32.to_be_bytes());
    assert_eq!(sense[7], 10);

    // Failing in the very first buffer leaves no data at all.
    let (data, csw) = rig.read10(36, 4);
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 2048));
    assert_eq!(rig.request_sense(), (0x3, 0x11, 0x00));

    // The rest of the card still reads.
    let (data, csw) = rig.read10(38, 16);
    assert_eq!(csw.status, PASSED);
    assert!(data == expected(38, 16));
}

#[test]
fn unwritable_block_fails_the_command_and_drops_the_rest() {
    let mut rig = Rig::new(4);
    rig.insert(SimCard::flash(4096).with(|c| c.bad_sectors = vec![37]));
    rig.run_until_ready();
    rig.test_unit_ready();

    let data = fresh_data(16, 5);
    let csw = rig.write10(32, &data);
    assert_eq!((csw.status, csw.residue), (FAILED, 12 * 512));
    let sense = rig.request_sense_data();
    assert_eq!(sense[0], 0xF0);
    assert_eq!((sense[2], sense[12], sense[13]), (0x3, 0x0C, 0x00));
    assert_eq!(sense[3..7], 37u32.to_be_bytes());

    assert!(rig.card().disk[32 * SECTOR..36 * SECTOR] == data[..4 * SECTOR]);
    // The block before the bad one went through, and nothing after the
    // failure was written anywhere.
    assert!(rig.card().sector(36)[..] == data[4 * SECTOR..5 * SECTOR]);
    for lba in 38..48 {
        assert_eq!(rig.card().sector(lba), pattern(lba), "block {lba}");
    }
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn verify_and_synchronize_cache() {
    let mut rig = Rig::with_card(SimCard::flash(4096).with(|c| c.bad_sectors = vec![700]));
    assert_eq!(
        rig.command(&rw10(0x2F, 0, 600), Data::None).1.status,
        PASSED
    );
    assert_eq!(
        rig.command(&rw10(0x2F, 600, 200), Data::None).1.status,
        FAILED
    );
    assert_eq!(rig.request_sense(), (0x3, 0x11, 0x00));
    assert_eq!(
        rig.command(&rw10(0x2F, 4000, 200), Data::None).1.status,
        FAILED
    );
    assert_eq!(rig.request_sense(), (0x5, 0x21, 0x00));
    // Verification against data from the host is not offered.
    let mut bytchk = rw10(0x2F, 0, 1);
    bytchk[1] = 0x02;
    assert_eq!(rig.command(&bytchk, Data::Out(&[0; 512])).1.status, FAILED);
    assert_eq!(rig.request_sense(), (0x5, 0x24, 0x00));

    let flushes = |rig: &mut Rig| rig.card().commands.iter().filter(|&&c| c == 0xE7).count();
    let before = flushes(&mut rig);
    assert_eq!(
        rig.command(&[0x35, 0, 0, 0, 0, 0, 0, 0, 0, 0], Data::None)
            .1
            .status,
        PASSED
    );
    assert_eq!(flushes(&mut rig), before + 1);
}

#[test]
fn eject_load_and_removal_prevention() {
    let start_stop = |bits| [0x1B, 0, 0, 0, bits, 0];
    let prevent = |on: bool| [0x1E, 0, 0, 0, on as u8, 0];
    let mut rig = ready_rig();

    // Spin down: the medium stays.
    assert_eq!(rig.command(&start_stop(0b00), Data::None).1.status, PASSED);
    assert_eq!(rig.card().commands.last(), Some(&0xE0));
    assert_eq!(rig.command(&start_stop(0b01), Data::None).1.status, PASSED);
    assert_eq!(rig.test_unit_ready(), PASSED);

    // Eject is refused while the host has locked the medium.
    assert_eq!(rig.command(&prevent(true), Data::None).1.status, PASSED);
    assert_eq!(rig.command(&start_stop(0b10), Data::None).1.status, FAILED);
    assert_eq!(rig.request_sense(), (0x5, 0x53, 0x02));
    assert_eq!(rig.test_unit_ready(), PASSED);

    assert_eq!(rig.command(&prevent(false), Data::None).1.status, PASSED);
    assert_eq!(rig.command(&start_stop(0b10), Data::None).1.status, PASSED);
    assert!(!rig.slot.socket().powered);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    // Starting an ejected medium does not bring it back.
    assert_eq!(rig.command(&start_stop(0b01), Data::None).1.status, FAILED);
    rig.run_ms(2_000);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);

    // Load does.
    assert_eq!(rig.command(&start_stop(0b11), Data::None).1.status, PASSED);
    rig.run_until_ready();
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), UNIT_ATTENTION_MEDIUM_CHANGED);
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn swapping_cards_is_noticed_even_between_two_commands() {
    let mut rig = ready_rig();
    rig.remove();
    rig.pump();
    rig.insert(SimCard::flash(128));
    rig.run_until_ready();

    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), UNIT_ATTENTION_MEDIUM_CHANGED);
    let (data, _) = rig.command(&READ_CAPACITY, Data::In(8));
    assert_eq!(data[..4], 127u32.to_be_bytes());

    // A lock placed on the old card is gone with it.
    assert_eq!(
        rig.command(&[0x1E, 0, 0, 0, 1, 0], Data::None).1.status,
        PASSED
    );
    rig.remove();
    rig.pump();
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    rig.insert(SimCard::flash(64));
    rig.run_until_ready();
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(
        rig.command(&[0x1B, 0, 0, 0, 0b10, 0], Data::None).1.status,
        PASSED
    );
}

#[test]
fn card_pulled_during_a_write_fails_the_command_cleanly() {
    let mut rig = ready_rig();
    let data = fresh_data(64, 1);
    rig.send_cbw(&rw10(0x2A, 0, 64), Data::Out(&data), 0);
    rig.bulk_out(&data[..20 * SECTOR]).unwrap();
    rig.remove();
    // The host keeps sending; the device takes it all and reports failure.
    rig.bulk_out(&data[20 * SECTOR..]).unwrap();
    let csw = rig.read_csw();
    assert_eq!((csw.status, csw.residue), (FAILED, 48 * 512));
    assert_eq!(rig.request_sense(), NOT_READY_NO_MEDIUM);
    assert!(!rig.slot.socket().powered);
}

#[test]
fn stuck_drive_fails_the_command_and_comes_back_after_a_power_cycle() {
    let mut rig = ready_rig();
    rig.card().hang = true;
    let (data, csw) = rig.read10(0, 8);
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 4096));
    assert_eq!(rig.request_sense(), (0x4, 0x44, 0x00));

    rig.card().hang = false;
    rig.run_ms(250);
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), NOT_READY_BECOMING_READY);
    rig.run_until_ready();
    assert_eq!(rig.test_unit_ready(), FAILED);
    assert_eq!(rig.request_sense(), UNIT_ATTENTION_MEDIUM_CHANGED);
    let (data, csw) = rig.read10(0, 8);
    assert_eq!(csw.status, PASSED);
    assert!(data == expected(0, 8));
}

#[test]
fn unknown_commands_fail_and_their_data_is_drained() {
    let mut rig = ready_rig();
    // MODE SELECT(6) with a parameter list.
    let (_, csw) = rig.command(&[0x15, 0x10, 0, 0, 12, 0], Data::Out(&[0; 12]));
    assert_eq!((csw.status, csw.residue), (FAILED, 12));
    assert_eq!(rig.request_sense(), (0x5, 0x20, 0x00));
    // READ CAPACITY(16), which a host may probe with.
    let mut read_capacity_16 = [0; 16];
    read_capacity_16[..2].copy_from_slice(&[0x9E, 0x10]);
    read_capacity_16[13] = 32;
    let (data, csw) = rig.command(&read_capacity_16, Data::In(32));
    assert_eq!((data.len(), csw.status, csw.residue), (0, FAILED, 32));
    assert_eq!(rig.request_sense(), (0x5, 0x20, 0x00));
    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn other_logical_units_do_not_exist() {
    let mut rig = ready_rig();
    let (data, csw) = rig.command_lun(1, &inquiry(36), Data::In(36));
    assert_eq!(csw.status, PASSED);
    assert_eq!(data[0], 0x7F);

    assert_eq!(
        rig.command_lun(1, &TEST_UNIT_READY, Data::None).1.status,
        FAILED
    );
    let (sense, _) = rig.command_lun(1, &[0x03, 0, 0, 0, 18, 0], Data::In(18));
    assert_eq!((sense[2], sense[12], sense[13]), (0x5, 0x25, 0x00));
    let (data, csw) = rig.command_lun(1, &rw10(0x28, 0, 1), Data::In(512));
    assert_eq!((data.len(), csw.status), (0, FAILED));

    assert_eq!(rig.test_unit_ready(), PASSED);
}

#[test]
fn request_sense_honours_the_allocation_length() {
    let mut rig = Rig::new(16);
    assert_eq!(rig.test_unit_ready(), FAILED);
    let (data, csw) = rig.command(&[0x03, 0, 0, 0, 4, 0], Data::In(4));
    assert_eq!(
        (data, csw.status, csw.residue),
        (vec![0x70, 0, 0x02, 0], PASSED, 0)
    );
    // A longer allocation than there is sense data.
    assert_eq!(rig.test_unit_ready(), FAILED);
    let (data, csw) = rig.command(&[0x03, 0, 0, 0, 252, 0], Data::In(252));
    assert_eq!((data.len(), csw.status, csw.residue), (18, PASSED, 234));
}
