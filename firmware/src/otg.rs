//! The OTG_FS core as a USB device controller.
//!
//! The controller itself is driven by `synopsys-usb-otg`. [`Quirks`] adds two
//! things that driver (0.5) leaves undone and Bulk-Only Transport depends on.

use stm32f2::stm32f217 as pac;
use synopsys_usb_otg::UsbPeripheral;
use usb_device::class_prelude::*;
use usb_device::control::{Recipient, Request, RequestType};

use crate::board::HCLK_HZ;

/// The OTG_FS peripheral, with its pins and 48 MHz clock already set up.
pub struct Otg(());

impl Otg {
    /// Takes the peripheral's register blocks so nothing else can claim them.
    pub fn new(_: pac::OTG_FS_GLOBAL, _: pac::OTG_FS_DEVICE, _: pac::OTG_FS_PWRCLK) -> Otg {
        Otg(())
    }
}

// SAFETY: `REGISTERS` is the OTG_FS register block, which `Otg` owns, and
// the constants describe the full-speed core of the STM32F2.
unsafe impl UsbPeripheral for Otg {
    const REGISTERS: *const () = pac::OTG_FS_GLOBAL::PTR as *const ();
    const HIGH_SPEED: bool = false;
    const FIFO_DEPTH_WORDS: usize = 320;
    const ENDPOINT_COUNT: usize = 4;

    fn enable() {
        // SAFETY: touches only the OTG_FS bits of the RCC, and nothing else
        // uses the RCC once `board::init` has returned.
        let rcc = unsafe { &*pac::RCC::PTR };
        rcc.ahb2enr().modify(|_, w| w.otgfsen().set_bit());
        rcc.ahb2rstr().modify(|_, w| w.otgfsrst().set_bit());
        rcc.ahb2rstr().modify(|_, w| w.otgfsrst().clear_bit());
    }

    fn ahb_frequency_hz(&self) -> u32 {
        HCLK_HZ
    }
}

// Registers of the core that `Quirks` writes directly (RM0033, OTG_FS).
const OTG_FS: usize = 0x5000_0000;
const GRSTCTL: *mut u32 = (OTG_FS + 0x010) as *mut u32;
const GRSTCTL_AHBIDL: u32 = 1 << 31;
const GRSTCTL_TXFFLSH: u32 = 1 << 5;
const GRSTCTL_TXFNUM_SHIFT: u32 = 6;

const fn diepctl(endpoint: usize) -> *mut u32 {
    (OTG_FS + 0x900 + 0x20 * endpoint) as *mut u32
}
const fn diepint(endpoint: usize) -> *mut u32 {
    (OTG_FS + 0x908 + 0x20 * endpoint) as *mut u32
}
const fn doepctl(endpoint: usize) -> *mut u32 {
    (OTG_FS + 0xB00 + 0x20 * endpoint) as *mut u32
}

// Bits shared by DIEPCTLx and DOEPCTLx.
const EPCTL_EPENA: u32 = 1 << 31;
const EPCTL_EPDIS: u32 = 1 << 30;
const EPCTL_SD0PID: u32 = 1 << 28;
const EPCTL_SNAK: u32 = 1 << 27;

const DIEPINT_EPDISD: u32 = 1 << 1;
const DIEPINT_INEPNE: u32 = 1 << 6;

/// Upper bound for the register polls below; each settles within a few
/// bus clock cycles when the core is healthy.
const SPIN_LIMIT: u32 = 100_000;

const REQUEST_MASS_STORAGE_RESET: u8 = 0xFF;

/// Every endpoint but the control endpoint, as a bit mask by number.
const BULK_ENDPOINTS: u8 = (1 << Otg::ENDPOINT_COUNT) - 2;

/// A pseudo-class that watches control requests and bus resets and patches up
/// the endpoint state afterwards. List it *before* the mass storage class in
/// `UsbDevice::poll`, so that it sees every request.
///
/// 1. **Data toggles.** After Clear Feature(ENDPOINT_HALT) on a pipe, and
///    after Set Configuration or Set Interface on all of them, the host
///    starts over at DATA0. So must the device, or the next packet in either
///    direction is taken for a retransmission and dropped. The driver resets
///    the toggles on a bus reset only.
///
/// 2. **Stale IN packets.** A packet queued for a command the host has
///    abandoned — with a Bulk-Only Mass Storage Reset, or by resetting the
///    bus and selecting the configuration again — would be delivered as the
///    first data of the next command, or keep the endpoint busy for good.
///    The driver has no call to take a packet back.
#[derive(Default)]
pub struct Quirks {
    /// Endpoints whose toggle is to be reset at the next `poll`, as bit
    /// masks by endpoint number.
    restart_in: u8,
    restart_out: u8,
    flush_in: bool,
}

impl<B: UsbBus> UsbClass<B> for Quirks {
    // The requests are only noted here: the device stack and the mass storage
    // class act on them first, and `poll` runs right after they have.
    fn control_out(&mut self, xfer: ControlOut<B>) {
        let request = xfer.request();
        match (request.request_type, request.recipient, request.request) {
            (RequestType::Standard, Recipient::Endpoint, Request::CLEAR_FEATURE)
                if request.value == Request::FEATURE_ENDPOINT_HALT =>
            {
                let endpoint = 1 << (request.index & 0x0F);
                if request.index & 0x80 != 0 {
                    self.restart_in |= endpoint as u8 & BULK_ENDPOINTS;
                } else {
                    self.restart_out |= endpoint as u8 & BULK_ENDPOINTS;
                }
            }
            (RequestType::Standard, Recipient::Device, Request::SET_CONFIGURATION)
            | (RequestType::Standard, Recipient::Interface, Request::SET_INTERFACE) => {
                self.restart_in = BULK_ENDPOINTS;
                self.restart_out = BULK_ENDPOINTS;
                self.flush_in = true;
            }
            (RequestType::Class, Recipient::Interface, REQUEST_MASS_STORAGE_RESET) => {
                self.flush_in = true
            }
            _ => {}
        }
    }

    fn poll(&mut self) {
        let restart_in = core::mem::take(&mut self.restart_in);
        let restart_out = core::mem::take(&mut self.restart_out);
        let flush_in = core::mem::take(&mut self.flush_in);
        for endpoint in 1..Otg::ENDPOINT_COUNT {
            // SAFETY: plain register writes to the OTG_FS core from the one
            // context that drives it. Reading an endpoint control register
            // back and writing it again is harmless: its command bits read
            // as zero, and EPENA reads as one only where it is already set.
            unsafe {
                if flush_in {
                    abort_in(endpoint);
                }
                if restart_in & 1 << endpoint != 0 {
                    set_bits(diepctl(endpoint), EPCTL_SD0PID);
                }
                if restart_out & 1 << endpoint != 0 {
                    set_bits(doepctl(endpoint), EPCTL_SD0PID);
                }
            }
        }
    }

    fn reset(&mut self) {
        // After a bus reset the driver sets every endpoint up again, toggles
        // included. A packet the mass storage class queued while the reset
        // was still in progress is withdrawn when the host selects the
        // configuration, which it has to do before it can use the endpoints.
        *self = Quirks::default();
    }
}

unsafe fn set_bits(register: *mut u32, bits: u32) {
    register.write_volatile(register.read_volatile() | bits);
}

/// Spins until `condition` holds, giving up after [`SPIN_LIMIT`] tries.
fn wait_for(mut condition: impl FnMut() -> bool) {
    for _ in 0..SPIN_LIMIT {
        if condition() {
            return;
        }
    }
}

/// Withdraws a packet that is waiting in an IN endpoint's FIFO: NAK the
/// endpoint, disable it, wait for the core to confirm, flush the FIFO. This
/// is the sequence ST's own driver uses to stop an IN transfer.
unsafe fn abort_in(endpoint: usize) {
    let control = diepctl(endpoint);
    if control.read_volatile() & EPCTL_EPENA == 0 {
        return; // nothing queued
    }
    set_bits(control, EPCTL_SNAK);
    set_bits(control, EPCTL_EPDIS);
    wait_for(|| control.read_volatile() & EPCTL_EPENA == 0);
    diepint(endpoint).write_volatile(DIEPINT_EPDISD | DIEPINT_INEPNE);

    wait_for(|| GRSTCTL.read_volatile() & GRSTCTL_AHBIDL != 0);
    GRSTCTL.write_volatile(GRSTCTL_TXFFLSH | (endpoint as u32) << GRSTCTL_TXFNUM_SHIFT);
    wait_for(|| GRSTCTL.read_volatile() & GRSTCTL_TXFFLSH == 0);
}
