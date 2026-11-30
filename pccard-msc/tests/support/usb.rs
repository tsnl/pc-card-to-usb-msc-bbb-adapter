//! A packet-level USB bus for `usb-device`, a host to drive it, and a test rig
//! that puts the mass storage class between that host and a simulated card.

use std::cell::RefCell;
use std::rc::Rc;

use pccard_msc::block::BlockDevice;
use pccard_msc::msc::MassStorage;
use pccard_msc::scsi::Identity;
use pccard_msc::slot::Slot;
use usb_device::bus::{PollResult, UsbBus, UsbBusAllocator};
use usb_device::endpoint::{EndpointAddress, EndpointType};
use usb_device::prelude::*;
use usb_device::{UsbDirection, UsbError};

use super::card::{SimCard, SimSocket};

const ENDPOINTS: usize = 4;
pub const EP0_SIZE: usize = 64;
pub const BULK_SIZE: usize = 64;
/// The class allocates the first free endpoint number in each direction.
pub const BULK: usize = 1;

#[derive(Default)]
struct Wire {
    /// One packet waiting for the host, per IN endpoint.
    to_host: [Option<Vec<u8>>; ENDPOINTS],
    /// One packet waiting for the device, per OUT endpoint.
    to_device: [Option<Vec<u8>>; ENDPOINTS],
    stalled_in: [bool; ENDPOINTS],
    stalled_out: [bool; ENDPOINTS],
    /// IN endpoints whose packet the host has collected since the last poll.
    in_complete: u16,
    setup_pending: bool,
    reset_pending: bool,
    allocated_in: usize,
    allocated_out: usize,
    address: u8,
}

/// The device's view of the bus. Like a real controller it holds one packet
/// per endpoint and direction: writes block until the host has taken the
/// previous packet, and the host is NAKed until the device has read its last.
pub struct MockBus(Rc<RefCell<Wire>>);

// SAFETY: `usb-device` requires `Sync` because real drivers are shared with
// interrupt handlers. These tests are single-threaded.
unsafe impl Sync for MockBus {}

impl UsbBus for MockBus {
    fn alloc_ep(
        &mut self,
        direction: UsbDirection,
        address: Option<EndpointAddress>,
        _ep_type: EndpointType,
        _max_packet_size: u16,
        _interval: u8,
    ) -> usb_device::Result<EndpointAddress> {
        let mut wire = self.0.borrow_mut();
        let next = match direction {
            UsbDirection::In => &mut wire.allocated_in,
            UsbDirection::Out => &mut wire.allocated_out,
        };
        let index = match address {
            Some(address) => address.index(),
            None => (*next).max(1),
        };
        if index >= ENDPOINTS {
            return Err(UsbError::EndpointOverflow);
        }
        *next = (*next).max(index + 1);
        Ok(EndpointAddress::from_parts(index, direction))
    }

    fn enable(&mut self) {}

    fn reset(&self) {
        let mut wire = self.0.borrow_mut();
        wire.to_host = Default::default();
        wire.to_device = Default::default();
        wire.stalled_in = Default::default();
        wire.stalled_out = Default::default();
        wire.in_complete = 0;
        wire.setup_pending = false;
        wire.address = 0;
    }

    fn set_device_address(&self, address: u8) {
        self.0.borrow_mut().address = address;
    }

    fn write(&self, address: EndpointAddress, data: &[u8]) -> usb_device::Result<usize> {
        let mut wire = self.0.borrow_mut();
        let slot = &mut wire.to_host[address.index()];
        if slot.is_some() {
            return Err(UsbError::WouldBlock);
        }
        *slot = Some(data.to_vec());
        Ok(data.len())
    }

    fn read(&self, address: EndpointAddress, buf: &mut [u8]) -> usb_device::Result<usize> {
        let mut wire = self.0.borrow_mut();
        let index = address.index();
        let Some(packet) = &wire.to_device[index] else {
            return Err(UsbError::WouldBlock);
        };
        if packet.len() > buf.len() {
            return Err(UsbError::BufferOverflow);
        }
        let len = packet.len();
        buf[..len].copy_from_slice(packet);
        wire.to_device[index] = None;
        if index == 0 {
            wire.setup_pending = false;
        }
        Ok(len)
    }

    fn set_stalled(&self, address: EndpointAddress, stalled: bool) {
        let mut wire = self.0.borrow_mut();
        match address.direction() {
            UsbDirection::In => wire.stalled_in[address.index()] = stalled,
            UsbDirection::Out => wire.stalled_out[address.index()] = stalled,
        }
    }

    fn is_stalled(&self, address: EndpointAddress) -> bool {
        let wire = self.0.borrow();
        match address.direction() {
            UsbDirection::In => wire.stalled_in[address.index()],
            UsbDirection::Out => wire.stalled_out[address.index()],
        }
    }

    fn suspend(&self) {}

    fn resume(&self) {}

    fn poll(&self) -> PollResult {
        let mut wire = self.0.borrow_mut();
        if std::mem::take(&mut wire.reset_pending) {
            return PollResult::Reset;
        }
        let mut ep_out = 0;
        for (index, packet) in wire.to_device.iter().enumerate() {
            if packet.is_some() {
                ep_out |= 1 << index;
            }
        }
        let ep_setup = wire.setup_pending as u16;
        let ep_in_complete = std::mem::take(&mut wire.in_complete);
        if ep_out | ep_setup | ep_in_complete == 0 {
            return PollResult::None;
        }
        PollResult::Data {
            ep_out: ep_out & !ep_setup,
            ep_in_complete,
            ep_setup,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    Nak,
    Stall,
}

/// What a bulk transfer can end in, apart from success.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransferError {
    Stall,
    /// The device kept answering NAK.
    Timeout,
}

/// The host's end of the wire: single packets, with the handshake a real
/// device would return.
#[derive(Clone)]
pub struct HostPort(Rc<RefCell<Wire>>);

impl HostPort {
    pub fn setup(&self, packet: [u8; 8]) {
        let mut wire = self.0.borrow_mut();
        // A SETUP is always accepted, and ends whatever was going on at EP0.
        wire.to_device[0] = Some(packet.to_vec());
        wire.to_host[0] = None;
        wire.setup_pending = true;
        wire.stalled_in[0] = false;
        wire.stalled_out[0] = false;
    }

    pub fn send(&self, endpoint: usize, packet: &[u8]) -> Result<(), Refusal> {
        assert!(
            packet.len() <= BULK_SIZE,
            "no host sends more than a full packet"
        );
        let mut wire = self.0.borrow_mut();
        if wire.stalled_out[endpoint] {
            return Err(Refusal::Stall);
        }
        if wire.to_device[endpoint].is_some() {
            return Err(Refusal::Nak);
        }
        wire.to_device[endpoint] = Some(packet.to_vec());
        Ok(())
    }

    pub fn receive(&self, endpoint: usize) -> Result<Vec<u8>, Refusal> {
        let mut wire = self.0.borrow_mut();
        if wire.stalled_in[endpoint] {
            return Err(Refusal::Stall);
        }
        let packet = wire.to_host[endpoint].take().ok_or(Refusal::Nak)?;
        wire.in_complete |= 1 << endpoint;
        Ok(packet)
    }

    pub fn bus_reset(&self) {
        self.0.borrow_mut().reset_pending = true;
    }

    pub fn is_stalled(&self, endpoint: usize, direction: UsbDirection) -> bool {
        let wire = self.0.borrow();
        match direction {
            UsbDirection::In => wire.stalled_in[endpoint],
            UsbDirection::Out => wire.stalled_out[endpoint],
        }
    }

    pub fn address(&self) -> u8 {
        self.0.borrow().address
    }
}

/// Command status wrapper, as the host receives it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Csw {
    pub tag: u32,
    pub residue: u32,
    pub status: u8,
}

pub const PASSED: u8 = 0;
pub const FAILED: u8 = 1;
pub const PHASE_ERROR: u8 = 2;

/// The data phase the host announces in a CBW.
#[derive(Clone, Copy)]
pub enum Data<'a> {
    None,
    In(u32),
    Out(&'a [u8]),
}

pub fn cbw(tag: u32, data_len: u32, data_in: bool, lun: u8, cdb: &[u8]) -> [u8; 31] {
    let mut packet = [0; 31];
    packet[..4].copy_from_slice(b"USBC");
    packet[4..8].copy_from_slice(&tag.to_le_bytes());
    packet[8..12].copy_from_slice(&data_len.to_le_bytes());
    packet[12] = if data_in { 0x80 } else { 0x00 };
    packet[13] = lun;
    packet[14] = cdb.len() as u8;
    packet[15..15 + cdb.len()].copy_from_slice(cdb);
    packet
}

/// How many consecutive NAKs a transfer tolerates. The device answers within
/// a poll or two; anything longer means it will never answer.
const NAK_LIMIT: usize = 50;

/// A host, the device stack under test and a simulated card socket.
pub struct Rig {
    pub host: HostPort,
    pub device: UsbDevice<'static, MockBus>,
    pub msc: MassStorage<'static, MockBus>,
    pub slot: Slot<SimSocket>,
    tag: u32,
}

impl Rig {
    /// A rig with an empty socket and a transfer buffer of `buffer_blocks` blocks.
    pub fn new(buffer_blocks: usize) -> Rig {
        let wire = Rc::new(RefCell::new(Wire::default()));
        let alloc: &'static _ = Box::leak(Box::new(UsbBusAllocator::new(MockBus(wire.clone()))));
        let buffer = Box::leak(vec![0; buffer_blocks * 512].into_boxed_slice());
        let identity = Identity {
            vendor: *b"TESTVEND",
            product: *b"Test Card Reader",
            revision: *b"1.23",
        };
        let msc = MassStorage::new(alloc, buffer, identity);
        let device = UsbDeviceBuilder::new(alloc, UsbVidPid(0x1209, 0x0001))
            .max_packet_size_0(EP0_SIZE as u8)
            .unwrap()
            .build();
        Rig {
            host: HostPort(wire),
            device,
            msc,
            slot: Slot::new(SimSocket::new()),
            tag: 0,
        }
    }

    /// A rig whose socket holds `card`, started up and with the host having
    /// taken note of the new medium.
    pub fn with_card(card: SimCard) -> Rig {
        let mut rig = Rig::new(16);
        rig.insert(card);
        rig.run_until_ready();
        assert_eq!(rig.test_unit_ready(), FAILED);
        assert_eq!(rig.request_sense(), (0x6, 0x28, 0x00));
        rig
    }

    /// One turn of the firmware's main loop.
    pub fn pump(&mut self) {
        self.device.poll(&mut [&mut self.msc]);
        self.slot.poll();
        self.msc.service(&mut self.slot);
    }

    pub fn insert(&mut self, card: SimCard) {
        self.slot.socket().card = Some(card);
    }

    pub fn remove(&mut self) -> SimCard {
        self.slot.socket().card.take().expect("no card to remove")
    }

    pub fn card(&mut self) -> &mut SimCard {
        self.slot.socket().card()
    }

    /// Runs the main loop for `ms` of simulated time.
    pub fn run_ms(&mut self, ms: u32) {
        let end = self.slot.socket().time_ms() + ms;
        while self.slot.socket().time_ms() < end {
            self.pump();
        }
    }

    pub fn run_until_ready(&mut self) {
        let deadline = self.slot.socket().time_ms() + 30_000;
        while !self.slot.is_ready() {
            assert!(
                self.slot.socket().time_ms() < deadline,
                "card never became ready"
            );
            self.pump();
        }
    }

    // --- control transfers ---

    fn setup(&mut self, request_type: u8, request: u8, value: u16, index: u16, length: u16) {
        let mut packet = [0; 8];
        packet[0] = request_type;
        packet[1] = request;
        packet[2..4].copy_from_slice(&value.to_le_bytes());
        packet[4..6].copy_from_slice(&index.to_le_bytes());
        packet[6..8].copy_from_slice(&length.to_le_bytes());
        self.host.setup(packet);
        self.pump();
    }

    /// A control transfer with a device-to-host data stage. `Err` means the
    /// device answered with a stall.
    pub fn control_in(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        length: u16,
    ) -> Result<Vec<u8>, TransferError> {
        self.setup(request_type, request, value, index, length);
        let mut data = Vec::new();
        loop {
            let packet = self.transfer_in(0)?;
            let short = packet.len() < EP0_SIZE;
            data.extend(packet);
            if short || data.len() >= length as usize {
                break;
            }
        }
        self.transfer_out(0, &[])?;
        self.pump();
        Ok(data)
    }

    /// A control transfer without a data stage.
    pub fn control_out(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
    ) -> Result<(), TransferError> {
        self.setup(request_type, request, value, index, 0);
        let status = self.transfer_in(0)?;
        assert!(status.is_empty(), "status stage carried data");
        self.pump();
        Ok(())
    }

    pub fn get_max_lun(&mut self) -> Result<Vec<u8>, TransferError> {
        self.control_in(0xA1, 0xFE, 0, 0, 1)
    }

    pub fn mass_storage_reset(&mut self) -> Result<(), TransferError> {
        self.control_out(0x21, 0xFF, 0, 0)
    }

    pub fn clear_halt(&mut self, endpoint_address: u8) -> Result<(), TransferError> {
        self.control_out(0x02, 1, 0, endpoint_address as u16)
    }

    /// The reset recovery sequence of the Bulk-Only specification.
    pub fn reset_recovery(&mut self) {
        self.mass_storage_reset().unwrap();
        self.clear_halt(0x80 | BULK as u8).unwrap();
        self.clear_halt(BULK as u8).unwrap();
    }

    // --- packets, with the device running in between ---

    fn transfer_in(&mut self, endpoint: usize) -> Result<Vec<u8>, TransferError> {
        for _ in 0..NAK_LIMIT {
            self.pump();
            match self.host.receive(endpoint) {
                Ok(packet) => return Ok(packet),
                Err(Refusal::Stall) => return Err(TransferError::Stall),
                Err(Refusal::Nak) => {}
            }
        }
        Err(TransferError::Timeout)
    }

    fn transfer_out(&mut self, endpoint: usize, packet: &[u8]) -> Result<(), TransferError> {
        for _ in 0..NAK_LIMIT {
            match self.host.send(endpoint, packet) {
                Ok(()) => {
                    self.pump();
                    return Ok(());
                }
                Err(Refusal::Stall) => return Err(TransferError::Stall),
                Err(Refusal::Nak) => self.pump(),
            }
        }
        Err(TransferError::Timeout)
    }

    // --- bulk transfers ---

    /// Sends `data` on the bulk OUT pipe, split into packets.
    pub fn bulk_out(&mut self, data: &[u8]) -> Result<(), TransferError> {
        for packet in data.chunks(BULK_SIZE) {
            self.transfer_out(BULK, packet)?;
        }
        Ok(())
    }

    /// Reads from the bulk IN pipe until `len` bytes have arrived or a short
    /// packet ends the transfer, as a host controller does.
    pub fn bulk_in(&mut self, len: usize) -> Result<Vec<u8>, TransferError> {
        let mut data = Vec::new();
        while data.len() < len {
            let packet = self.transfer_in(BULK)?;
            let short = packet.len() < BULK_SIZE;
            data.extend(packet);
            assert!(
                data.len() <= len,
                "device sent more than the host asked for"
            );
            if short {
                break;
            }
        }
        Ok(data)
    }

    // --- Bulk-Only Transport ---

    pub fn send_cbw(&mut self, cdb: &[u8], data: Data, lun: u8) -> u32 {
        self.tag += 1;
        let (len, data_in) = match data {
            Data::None => (0, false),
            Data::In(len) => (len, true),
            Data::Out(bytes) => (bytes.len() as u32, false),
        };
        self.bulk_out(&cbw(self.tag, len, data_in, lun, cdb))
            .unwrap();
        self.tag
    }

    pub fn read_csw(&mut self) -> Csw {
        let raw = self.bulk_in(13).unwrap();
        assert_eq!(raw.len(), 13, "CSW has the wrong length: {raw:02x?}");
        assert_eq!(&raw[..4], b"USBS");
        let csw = Csw {
            tag: u32::from_le_bytes(raw[4..8].try_into().unwrap()),
            residue: u32::from_le_bytes(raw[8..12].try_into().unwrap()),
            status: raw[12],
        };
        assert_eq!(csw.tag, self.tag, "CSW answers a different command");
        csw
    }

    /// A whole command the way a host runs it: CBW, data phase, CSW.
    pub fn command_lun(&mut self, lun: u8, cdb: &[u8], data: Data) -> (Vec<u8>, Csw) {
        self.send_cbw(cdb, data, lun);
        let received = match data {
            Data::None => Vec::new(),
            Data::In(len) => self.bulk_in(len as usize).unwrap(),
            Data::Out(bytes) => {
                self.bulk_out(bytes).unwrap();
                Vec::new()
            }
        };
        (received, self.read_csw())
    }

    pub fn command(&mut self, cdb: &[u8], data: Data) -> (Vec<u8>, Csw) {
        self.command_lun(0, cdb, data)
    }

    // --- SCSI commands ---

    pub fn test_unit_ready(&mut self) -> u8 {
        self.command(&[0x00, 0, 0, 0, 0, 0], Data::None).1.status
    }

    /// (sense key, ASC, ASCQ) of the last failed command.
    pub fn request_sense(&mut self) -> (u8, u8, u8) {
        let sense = self.request_sense_data();
        (sense[2] & 0x0F, sense[12], sense[13])
    }

    pub fn request_sense_data(&mut self) -> Vec<u8> {
        let (sense, csw) = self.command(&[0x03, 0, 0, 0, 18, 0], Data::In(18));
        assert_eq!(csw.status, PASSED);
        assert_eq!(sense.len(), 18);
        sense
    }

    pub fn read10(&mut self, lba: u32, blocks: u16) -> (Vec<u8>, Csw) {
        self.command(&rw10(0x28, lba, blocks), Data::In(blocks as u32 * 512))
    }

    pub fn write10(&mut self, lba: u32, data: &[u8]) -> Csw {
        let blocks = (data.len() / 512) as u16;
        self.command(&rw10(0x2A, lba, blocks), Data::Out(data)).1
    }

    pub fn medium(&mut self) -> pccard_msc::block::Medium {
        self.slot.medium()
    }
}

pub fn rw10(opcode: u8, lba: u32, blocks: u16) -> [u8; 10] {
    let mut cdb = [0; 10];
    cdb[0] = opcode;
    cdb[2..6].copy_from_slice(&lba.to_be_bytes());
    cdb[7..9].copy_from_slice(&blocks.to_be_bytes());
    cdb
}
