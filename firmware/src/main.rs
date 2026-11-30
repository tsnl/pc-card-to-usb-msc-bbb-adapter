//! PC Card ATA to USB mass storage adapter for the STM32F205/207.
//!
//! The card sits on the FSMC in PC Card mode; the host sees a removable disk
//! on OTG_FS (class 08h, subclass 06h, protocol 50h: Bulk-Only Transport).
//! Everything is polled from one loop; the only interrupt is the 1 ms tick.

#![no_std]
#![no_main]

mod board;
mod otg;

use core::panic::PanicInfo;

use cortex_m::peripheral::SCB;
use cortex_m_rt::{entry, exception, ExceptionFrame};
use pccard_msc::msc::MassStorage;
use pccard_msc::scsi::Identity;
use pccard_msc::slot::Slot;
use stm32f2::stm32f217 as pac;
use synopsys_usb_otg::UsbBus;
use usb_device::device::UsbRev;
use usb_device::prelude::*;

/// The pid.codes test ID. Fine on a bench; anything that leaves it needs an
/// ID of its own.
const USB_ID: UsbVidPid = UsbVidPid(0x1209, 0x0001);

const IDENTITY: Identity = Identity {
    vendor: *b"PC Card ",
    product: *b"ATA Card Reader ",
    revision: *b"0.1 ",
};

/// Blocks moved between card and bus in one go.
const BUFFER_BLOCKS: usize = 16;

/// How long the LED flickers after a transfer.
const ACTIVITY_MS: u32 = 60;

#[entry]
fn main() -> ! {
    static mut EP_MEMORY: [u32; 1024] = [0; 1024];
    static mut BUFFER: [u8; BUFFER_BLOCKS * 512] = [0; BUFFER_BLOCKS * 512];
    static mut SERIAL: [u8; 24] = [0; 24];

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();
    let (socket, otg) = board::init(dp, cp);

    let bus = UsbBus::new(otg, EP_MEMORY);
    let mut storage = MassStorage::new(&bus, BUFFER, IDENTITY);
    let mut quirks = otg::Quirks::default();
    let strings = StringDescriptors::default()
        .manufacturer("pc-card-to-usb-msc-bbb-adapter")
        .product("PC Card ATA Reader")
        .serial_number(serial_number(SERIAL));
    let mut device = UsbDeviceBuilder::new(&bus, USB_ID)
        .usb_rev(UsbRev::Usb200)
        .strings(&[strings])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        // Bus-powered, and the card runs from the same 5 V.
        .max_power(500)
        .unwrap()
        .build();

    let mut slot = Slot::new(socket);
    // Until the host has configured the device it may draw 100 mA, less than
    // some cards need, so the socket stays off until then. From then on the
    // card stays powered, also across later bus resets: cycling it would turn
    // every USB error recovery into a change of medium.
    let mut configured = false;
    let mut last_transfer = None;
    loop {
        device.poll(&mut [&mut quirks, &mut storage]);
        configured |= device.state() == UsbDeviceState::Configured;
        if configured {
            slot.poll();
        }
        storage.service(&mut slot);

        // Steady while a card is ready, flickering while it is in use.
        let now = board::millis();
        if storage.take_activity() {
            last_transfer = Some(now);
        }
        if last_transfer.is_some_and(|at| now.wrapping_sub(at) >= ACTIVITY_MS) {
            last_transfer = None;
        }
        board::set_led(slot.is_ready() && !(last_transfer.is_some() && now & 0x20 != 0));
    }
}

/// The chip's unique ID in hexadecimal. Bulk-Only Transport devices must
/// carry a serial number of at least twelve characters from 0-9 and A-F.
fn serial_number(text: &'static mut [u8; 24]) -> &'static str {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    for (pair, byte) in text.chunks_exact_mut(2).zip(board::unique_id()) {
        pair[0] = HEX[(byte >> 4) as usize];
        pair[1] = HEX[(byte & 0x0F) as usize];
    }
    // Hexadecimal digits are ASCII.
    core::str::from_utf8(text).unwrap()
}

// A fault leaves the firmware in no state to carry on. Make the socket safe,
// then start over: the host sees the device drop off the bus and return.

#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    board::socket_off();
    SCB::sys_reset()
}

#[exception]
unsafe fn HardFault(_: &ExceptionFrame) -> ! {
    board::socket_off();
    SCB::sys_reset()
}
