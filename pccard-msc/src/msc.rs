//! USB Mass Storage class, Bulk-Only Transport ("BBB": bulk CBW, bulk data,
//! bulk CSW), carrying the SCSI transparent command set.
//!
//! The class is polled: call [`MassStorage::service`] from the main loop after
//! every `UsbDevice::poll`.
//!
//! The class stalls as little as it can. Data-out it has no use for is read
//! and dropped, which the Bulk-Only specification permits. A data-in phase
//! that comes up short is ended with a short or zero-length packet only,
//! where the specification wants the pipe stalled as well; hosts accept that,
//! and it spares them a Clear Feature round trip that not every controller
//! driver handles correctly. Both pipes are stalled in the one case that
//! leaves no choice — an invalid CBW — and then stay stalled until the host
//! performs reset recovery.

use usb_device::class_prelude::*;
use usb_device::control::{Recipient, Request, RequestType};

use crate::block::{BlockDevice, BLOCK_SIZE};
use crate::scsi::{self, Action, Identity, Scsi};

const CLASS_MASS_STORAGE: u8 = 0x08;
const SUBCLASS_SCSI: u8 = 0x06;
const PROTOCOL_BULK_ONLY: u8 = 0x50;

const REQUEST_GET_MAX_LUN: u8 = 0xFE;
const REQUEST_MASS_STORAGE_RESET: u8 = 0xFF;

/// Bulk packet size at full speed.
pub const MAX_PACKET: usize = 64;

const CBW_LEN: usize = 31;
const CBW_SIGNATURE: [u8; 4] = *b"USBC";
const CSW_LEN: usize = 13;
const CSW_SIGNATURE: [u8; 4] = *b"USBS";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Status {
    Passed = 0,
    Failed = 1,
    PhaseError = 2,
}

enum Phase {
    /// Waiting for a command block wrapper.
    Command,
    DataIn(DataIn),
    DataOut(DataOut),
    /// The command status wrapper is due.
    Status,
    /// An invalid CBW arrived; only reset recovery leads out of here.
    Wedged,
}

struct DataIn {
    /// Bytes still owed to the host.
    left: u32,
    /// Blocks not yet read from the device.
    lba: u32,
    blocks: u32,
    /// The part of the buffer not yet sent.
    pos: usize,
    end: usize,
}

struct DataOut {
    /// Bytes the host will still send.
    left: u32,
    /// Blocks not yet written to the device; whatever the host sends beyond
    /// them is dropped.
    lba: u32,
    blocks: u32,
    /// Bytes collected in the buffer for the next write.
    fill: usize,
}

struct Cbw {
    tag: u32,
    data_len: u32,
    data_in: bool,
    lun: u8,
    cdb: [u8; 16],
}

impl Cbw {
    /// `None` unless `packet` is a valid and meaningful CBW.
    fn parse(packet: &[u8]) -> Option<Cbw> {
        if packet.len() != CBW_LEN || packet[..4] != CBW_SIGNATURE {
            return None;
        }
        let flags = packet[12];
        let cdb_len = packet[14];
        if flags & 0x7F != 0 || !(1..=16).contains(&cdb_len) {
            return None;
        }
        // The CDB travels in a fixed 16-byte field, zero-padded, so commands
        // can be decoded without regard to the length the host declared.
        let mut cdb = [0; 16];
        cdb.copy_from_slice(&packet[15..31]);
        Some(Cbw {
            tag: u32::from_le_bytes([packet[4], packet[5], packet[6], packet[7]]),
            data_len: u32::from_le_bytes([packet[8], packet[9], packet[10], packet[11]]),
            data_in: flags & 0x80 != 0,
            lun: packet[13] & 0x0F,
            cdb,
        })
    }
}

/// The mass storage interface with its two bulk endpoints.
pub struct MassStorage<'a, B: UsbBus> {
    interface: InterfaceNumber,
    ep_out: EndpointOut<'a, B>,
    ep_in: EndpointIn<'a, B>,
    scsi: Scsi,
    buf: &'a mut [u8],
    phase: Phase,
    tag: u32,
    /// dCBWDataTransferLength of the command in progress.
    host_len: u32,
    /// Bytes of it sent to the host or committed to the device so far.
    done: u32,
    status: Status,
    activity: bool,
}

impl<'a, B: UsbBus> MassStorage<'a, B> {
    /// `buffer` is where blocks rest between the card and the bus; it must
    /// hold a whole number of blocks, and at least one.
    pub fn new(alloc: &'a UsbBusAllocator<B>, buffer: &'a mut [u8], identity: Identity) -> Self {
        assert!(buffer.len() >= BLOCK_SIZE && buffer.len().is_multiple_of(BLOCK_SIZE));
        const { assert!(BLOCK_SIZE >= scsi::MIN_BUFFER && BLOCK_SIZE.is_multiple_of(MAX_PACKET)) };
        MassStorage {
            interface: alloc.interface(),
            ep_out: alloc.bulk(MAX_PACKET as u16),
            ep_in: alloc.bulk(MAX_PACKET as u16),
            scsi: Scsi::new(identity),
            buf: buffer,
            phase: Phase::Command,
            tag: 0,
            host_len: 0,
            done: 0,
            status: Status::Passed,
            activity: false,
        }
    }

    /// `true` if blocks were transferred since the last call.
    pub fn take_activity(&mut self) -> bool {
        core::mem::take(&mut self.activity)
    }

    /// Moves the transport along as far as the bus allows right now.
    pub fn service<D: BlockDevice>(&mut self, dev: &mut D) {
        loop {
            let progressed = match self.phase {
                Phase::Command => self.receive_command(dev),
                Phase::DataIn(_) => self.send_data(dev),
                Phase::DataOut(_) => self.receive_data(dev),
                Phase::Status => self.send_status(),
                Phase::Wedged => false,
            };
            if !progressed {
                break;
            }
        }
    }

    fn receive_command<D: BlockDevice>(&mut self, dev: &mut D) -> bool {
        let mut packet = [0; MAX_PACKET];
        let Ok(len) = self.ep_out.read(&mut packet) else {
            return false;
        };
        let Some(cbw) = Cbw::parse(&packet[..len]) else {
            self.ep_in.stall();
            self.ep_out.stall();
            self.phase = Phase::Wedged;
            return true;
        };

        self.tag = cbw.tag;
        self.host_len = cbw.data_len;
        self.done = 0;
        self.status = Status::Passed;

        // What the device means to transfer, set against what the host
        // announced (the "thirteen cases" of the Bulk-Only specification).
        let (device_len, device_in, lba, blocks) = match self
            .scsi
            .execute(cbw.lun, &cbw.cdb, dev, self.buf)
        {
            Ok(Action::Done) => (0, false, 0, 0),
            Ok(Action::Respond(len)) => (len as u32, true, 0, 0),
            Ok(Action::Read { lba, blocks }) => (blocks * BLOCK_SIZE as u32, true, lba, blocks),
            Ok(Action::Write { lba, blocks }) => (blocks * BLOCK_SIZE as u32, false, lba, blocks),
            Err(scsi::CheckCondition) => {
                self.status = Status::Failed;
                (0, false, 0, 0)
            }
        };
        let fits = device_len <= cbw.data_len && (device_len == 0 || device_in == cbw.data_in);
        if !fits {
            // The host and the device disagree about the data phase. Transfer
            // nothing, and tell the host to resynchronise.
            self.status = Status::PhaseError;
        }

        self.phase = if cbw.data_len == 0 {
            Phase::Status
        } else if cbw.data_in {
            Phase::DataIn(DataIn {
                left: if fits { device_len } else { 0 },
                lba,
                blocks,
                pos: 0,
                // Only a buffered response is in the buffer already.
                end: if fits && blocks == 0 {
                    device_len as usize
                } else {
                    0
                },
            })
        } else {
            Phase::DataOut(DataOut {
                left: cbw.data_len,
                lba,
                blocks: if fits { blocks } else { 0 },
                fill: 0,
            })
        };
        true
    }

    fn send_data<D: BlockDevice>(&mut self, dev: &mut D) -> bool {
        let Phase::DataIn(data) = &mut self.phase else {
            return false;
        };

        if data.left > 0 && data.pos == data.end && data.blocks > 0 {
            // The buffer is drained: refill it with as many of the remaining
            // blocks as fit.
            let blocks = data.blocks.min((self.buf.len() / BLOCK_SIZE) as u32);
            let len = blocks as usize * BLOCK_SIZE;
            self.activity = true;
            match dev.read(data.lba, &mut self.buf[..len]) {
                Ok(()) => {
                    data.lba += blocks;
                    data.blocks -= blocks;
                    data.pos = 0;
                    data.end = len;
                }
                Err(error) => {
                    let _ = self.scsi.io_error::<()>(error, false);
                    self.status = Status::Failed;
                    data.left = 0;
                }
            }
        }

        let len = MAX_PACKET.min(data.end - data.pos).min(data.left as usize);
        if len > 0 {
            if self
                .ep_in
                .write(&self.buf[data.pos..data.pos + len])
                .is_err()
            {
                return false;
            }
            data.pos += len;
            data.left -= len as u32;
            self.done += len as u32;
            return true;
        }

        // Everything the device has is sent. If the host expects more and
        // the last packet was a full one, only a zero-length packet tells it
        // that the data phase is over.
        if self.done < self.host_len
            && (self.done as usize).is_multiple_of(MAX_PACKET)
            && self.ep_in.write(&[]).is_err()
        {
            return false;
        }
        self.phase = Phase::Status;
        true
    }

    fn receive_data<D: BlockDevice>(&mut self, dev: &mut D) -> bool {
        let Phase::DataOut(data) = &mut self.phase else {
            return false;
        };

        let mut packet = [0; MAX_PACKET];
        let Ok(len) = self.ep_out.read(&mut packet) else {
            return false;
        };
        let len = len.min(data.left as usize);
        data.left -= len as u32;

        let mut received = &packet[..len];
        while data.blocks > 0 && !received.is_empty() {
            let chunk = (data.blocks as usize * BLOCK_SIZE).min(self.buf.len());
            let take = received.len().min(chunk - data.fill);
            self.buf[data.fill..data.fill + take].copy_from_slice(&received[..take]);
            data.fill += take;
            received = &received[take..];

            if data.fill == chunk {
                let blocks = (chunk / BLOCK_SIZE) as u32;
                data.fill = 0;
                self.activity = true;
                match dev.write(data.lba, &self.buf[..chunk]) {
                    Ok(()) => {
                        data.lba += blocks;
                        data.blocks -= blocks;
                        self.done += chunk as u32;
                    }
                    Err(error) => {
                        let _ = self.scsi.io_error::<()>(error, true);
                        self.status = Status::Failed;
                        data.blocks = 0;
                    }
                }
            }
        }

        if data.left == 0 {
            self.phase = Phase::Status;
        }
        true
    }

    fn send_status(&mut self) -> bool {
        let mut csw = [0; CSW_LEN];
        csw[..4].copy_from_slice(&CSW_SIGNATURE);
        csw[4..8].copy_from_slice(&self.tag.to_le_bytes());
        csw[8..12].copy_from_slice(&(self.host_len - self.done).to_le_bytes());
        csw[12] = self.status as u8;
        if self.ep_in.write(&csw).is_err() {
            return false;
        }
        self.phase = Phase::Command;
        true
    }

    fn is_own_endpoint(&self, index: u16) -> bool {
        let address = EndpointAddress::from(index as u8);
        address == self.ep_in.address() || address == self.ep_out.address()
    }
}

impl<B: UsbBus> UsbClass<B> for MassStorage<'_, B> {
    fn get_configuration_descriptors(
        &self,
        writer: &mut DescriptorWriter,
    ) -> usb_device::Result<()> {
        writer.interface(
            self.interface,
            CLASS_MASS_STORAGE,
            SUBCLASS_SCSI,
            PROTOCOL_BULK_ONLY,
        )?;
        writer.endpoint(&self.ep_in)?;
        writer.endpoint(&self.ep_out)?;
        Ok(())
    }

    fn reset(&mut self) {
        self.phase = Phase::Command;
        self.scsi.bus_reset();
    }

    fn control_in(&mut self, xfer: ControlIn<B>) {
        let request = *xfer.request();
        if request.request_type != RequestType::Class
            || request.recipient != Recipient::Interface
            || request.index != u8::from(self.interface) as u16
        {
            return;
        }
        let _ = match request.request {
            // One logical unit, so the highest LUN is 0.
            REQUEST_GET_MAX_LUN if request.value == 0 && request.length == 1 => {
                xfer.accept_with(&[0])
            }
            _ => xfer.reject(),
        };
    }

    fn control_out(&mut self, xfer: ControlOut<B>) {
        let request = *xfer.request();
        match (request.request_type, request.recipient) {
            (RequestType::Class, Recipient::Interface)
                if request.index == u8::from(self.interface) as u16 =>
            {
                let _ = match request.request {
                    // Bulk-Only Mass Storage Reset: be ready for the next CBW.
                    // The pipes keep their halt state; the host clears it next.
                    REQUEST_MASS_STORAGE_RESET if request.value == 0 && request.length == 0 => {
                        self.phase = Phase::Command;
                        xfer.accept()
                    }
                    _ => xfer.reject(),
                };
            }
            // Selecting a configuration returns every endpoint to its initial
            // state: not halted and, which is the controller's part, at
            // DATA0. The transport starts over with them.
            (RequestType::Standard, Recipient::Device)
                if request.request == Request::SET_CONFIGURATION =>
            {
                self.ep_in.unstall();
                self.ep_out.unstall();
                self.phase = Phase::Command;
            }
            // While wedged, the halt on both pipes has to outlive Clear
            // Feature. Answering the request here keeps the device stack
            // from acting on it.
            (RequestType::Standard, Recipient::Endpoint)
                if matches!(self.phase, Phase::Wedged)
                    && request.request == Request::CLEAR_FEATURE
                    && request.value == Request::FEATURE_ENDPOINT_HALT
                    && self.is_own_endpoint(request.index) =>
            {
                let _ = xfer.accept();
            }
            _ => {}
        }
    }
}
