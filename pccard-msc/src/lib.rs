//! Bridges a PC Card ATA device (ATA flash card, CompactFlash in an adapter,
//! Type II/III hard disk) to a USB Mass Storage Bulk-Only Transport device.
//!
//! Nothing here touches hardware. The MCU side is reached through two seams:
//!
//! * [`socket::Socket`] — bus cycles and control signals of the PC Card socket;
//! * [`usb_device::bus::UsbBus`] — the USB device controller.
//!
//! The layers, bottom to top:
//!
//! | module     | role                                                            |
//! |------------|-----------------------------------------------------------------|
//! | [`cis`]    | find the ATA function and its I/O configuration in the CIS      |
//! | [`ata`]    | ATA PIO commands over the card's task file                      |
//! | [`slot`]   | insertion, power-up, reset, configuration; a [`block::BlockDevice`] |
//! | [`scsi`]   | the SCSI commands USB hosts send to a removable disk            |
//! | [`msc`]    | the Bulk-Only Transport class (CBW / data / CSW)                |
#![no_std]
#![forbid(unsafe_code)]

pub mod ata;
pub mod block;
pub mod cis;
pub mod msc;
pub mod scsi;
pub mod slot;
pub mod socket;
