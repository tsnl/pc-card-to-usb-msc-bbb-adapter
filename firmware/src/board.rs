//! Everything specific to the board: clocks, pins, the FSMC in PC Card mode
//! and the socket's control signals.
//!
//! The pin assignment of the FSMC signals is fixed by the chip. The handful
//! of GPIO signals and the clock source are choices; they are the constants
//! at the top of this file.

use core::sync::atomic::{AtomicU32, Ordering};

use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::exception;
use pccard_msc::socket::Socket;
use stm32f2::stm32f217 as pac;

use crate::otg::Otg;

// ---------------------------------------------------------------------------
// Board configuration

/// Frequency at OSC_IN, a whole number of MHz.
const HSE_HZ: u32 = 8_000_000;
/// `true` if OSC_IN is driven by an external clock rather than a crystal.
const HSE_BYPASS: bool = false;

/// CD1# and CD2#, on port G: inputs with pull-up, both low when a card is in.
const PG_CARD_DETECT: u16 = 1 << 2 | 1 << 3;
/// RESET, on port G: floats while the socket is off, push-pull otherwise.
const PG_RESET: u16 = 1 << 4;
/// Enable of the card Vcc switch, on port G.
const PG_POWER: u16 = 1 << 5;
/// Level of [`PG_POWER`] that turns card Vcc on.
const POWER_ON_LEVEL: bool = true;
/// READY / IREQ#, on port F (the pin that would be FSMC_INTR).
const PF_READY: u16 = 1 << 10;
/// Status LED, on port B, lit when high.
const PB_LED: u16 = 1 << 0;

// ---------------------------------------------------------------------------
// Fixed by the chip

/// System and AHB clock: the most an STM32F2 runs at.
pub const HCLK_HZ: u32 = 120_000_000;

// The PLL: 1 MHz reference, 240 MHz VCO, /2 for the system and /5 for the
// 48 MHz USB needs. (On the F2 the multiplier may not be below 192, which
// rules out the 2 MHz reference otherwise preferred.)
const PLL_M: u8 = (HSE_HZ / 1_000_000) as u8;
const PLL_N: u16 = 240;
const PLL_Q: u8 = 5;
const _: () =
    assert!(HSE_HZ.is_multiple_of(1_000_000) && HSE_HZ >= 4_000_000 && HSE_HZ <= 26_000_000);

/// USB: PA11 = DM, PA12 = DP.
const PA_USB: u16 = 1 << 11 | 1 << 12;
const AF_OTG_FS: u8 = 10;

// FSMC signals the adapter drives into the card. They are switched to
// floating inputs whenever the card is unpowered.
/// D2 D3 NOE NWE D13 D14 D15 D0 D1
const PD_BUS: u16 =
    1 << 0 | 1 << 1 | 1 << 4 | 1 << 5 | 1 << 8 | 1 << 9 | 1 << 10 | 1 << 14 | 1 << 15;
/// D4 … D12
const PE_BUS: u16 = 0xFF80;
/// A0 … A5, NIORD, NREG, NIOWR, A6 … A9
const PF_BUS: u16 = 0x003F | 1 << 6 | 1 << 7 | 1 << 8 | 0xF000;
/// A10, NCE4_1, NCE4_2
const PG_BUS: u16 = 1 << 0 | 1 << 10 | 1 << 11;
/// NWAIT, an input.
const PD_NWAIT: u16 = 1 << 6;
/// The FSMC's own card-detect input. An access while it reads low raises a
/// bus error, so it is held high with the internal pull-up and left
/// unconnected; the real card-detect pins are sampled as GPIO.
const PF_FSMC_CD: u16 = 1 << 9;
const AF_FSMC: u8 = 12;

/// Base addresses of the PC Card spaces in FSMC bank 4.
const ATTRIBUTE_SPACE: usize = 0x9800_0000;
const IO_SPACE: usize = 0x9C00_0000;

/// FSMC_PCR4: 16-bit PC Card (PTYP = 0), wait feature on, bank enabled.
const PCR_PWAITEN: u32 = 1 << 1;
const PCR_PBKEN: u32 = 1 << 2;
const PCR_PWID_16: u32 = 1 << 4;

// Bus cycle timing, used for all three spaces. It is slow on purpose: these
// figures meet 5 V PC Card I/O and attribute-memory timing as well as ATA
// PIO mode 0 (600 ns cycle, 290 ns strobe on 8-bit registers), and full-speed
// USB is the bottleneck by a wide margin anyway.
const SETUP_NS: u32 = 150;
const STROBE_NS: u32 = 300;
const HOLD_NS: u32 = 150;

const fn hclk_cycles(ns: u32) -> u32 {
    (ns as u64 * HCLK_HZ as u64).div_ceil(1_000_000_000) as u32
}

/// Value for FSMC_PMEM4, FSMC_PATT4 and FSMC_PIO4.
const BUS_TIMING: u32 = {
    let setup = hclk_cycles(SETUP_NS);
    let strobe = hclk_cycles(STROBE_NS);
    let hold = hclk_cycles(HOLD_NS);
    // On writes the data bus is released for the setup time, giving a card
    // that was just read time to let go of it.
    let hiz = setup;
    // The setup and strobe fields are "cycles - 1", hold and Hi-Z are plain
    // cycle counts; 0xFF, and 0 for strobe and hold, are reserved.
    assert!(setup >= 1 && setup <= 255 && strobe >= 2 && strobe <= 255 && hold >= 1 && hold <= 254);
    hiz << 24 | hold << 16 | (strobe - 1) << 8 | (setup - 1)
};

/// Unique device ID register.
const UID: *const [u8; 12] = 0x1FFF_7A10 as *const _;

// ---------------------------------------------------------------------------
// GPIO

/// A GPIO port. All ports share one register layout.
#[derive(Clone, Copy)]
struct Port(*const pac::gpioi::RegisterBlock);

const PA: Port = Port(pac::GPIOA::PTR.cast());
const PB: Port = Port(pac::GPIOB::PTR.cast());
const PD: Port = Port(pac::GPIOD::PTR);
const PE: Port = Port(pac::GPIOE::PTR);
const PF: Port = Port(pac::GPIOF::PTR);
const PG: Port = Port(pac::GPIOG::PTR);

#[derive(Clone, Copy)]
enum Mode {
    Input = 0b00,
    Output = 0b01,
    Alternate = 0b10,
}

const PULL_UP: u32 = 0b01;
const SPEED_MEDIUM: u32 = 0b01;
const SPEED_HIGH: u32 = 0b11;

/// Moves bit n of `pins` to bit 2n: the low bit of each pin's two-bit field.
const fn spread(pins: u16) -> u32 {
    let mut out = 0;
    let mut pin = 0;
    while pin < 16 {
        if pins & 1 << pin != 0 {
            out |= 1 << (2 * pin);
        }
        pin += 1;
    }
    out
}

impl Port {
    fn regs(self) -> &'static pac::gpioi::RegisterBlock {
        // SAFETY: points at a GPIO register block, which is always mapped.
        // Read-modify-write sequences on it are not atomic, which is sound
        // here because GPIO is only touched from the main loop and from the
        // fault handlers, which never return to it.
        unsafe { &*self.0 }
    }

    fn set_mode(self, pins: u16, mode: Mode) {
        let field = spread(pins);
        self.regs()
            .moder()
            .modify(|r, w| unsafe { w.bits(r.bits() & !(field * 0b11) | (field * mode as u32)) });
    }

    fn set_pull(self, pins: u16, pull: u32) {
        let field = spread(pins);
        self.regs()
            .pupdr()
            .modify(|r, w| unsafe { w.bits(r.bits() & !(field * 0b11) | (field * pull)) });
    }

    fn set_speed(self, pins: u16, speed: u32) {
        let field = spread(pins);
        self.regs()
            .ospeedr()
            .modify(|r, w| unsafe { w.bits(r.bits() & !(field * 0b11) | (field * speed)) });
    }

    /// Selects alternate function `af` for `pins`, without changing their mode.
    fn set_alternate(self, pins: u16, af: u8) {
        let mut low = (0, 0);
        let mut high = (0, 0);
        for pin in (0..16).filter(|pin| pins & 1 << pin != 0) {
            let (mask, value) = if pin < 8 { &mut low } else { &mut high };
            let shift = 4 * (pin % 8);
            *mask |= 0xF << shift;
            *value |= (af as u32) << shift;
        }
        let regs = self.regs();
        regs.afrl()
            .modify(|r, w| unsafe { w.bits(r.bits() & !low.0 | low.1) });
        regs.afrh()
            .modify(|r, w| unsafe { w.bits(r.bits() & !high.0 | high.1) });
    }

    fn write(self, pins: u16, high: bool) {
        let bits = if high {
            pins as u32
        } else {
            (pins as u32) << 16
        };
        self.regs().bsrr().write(|w| unsafe { w.bits(bits) });
    }

    fn read(self) -> u16 {
        self.regs().idr().read().bits() as u16
    }
}

// ---------------------------------------------------------------------------
// Start-up

/// Brings up clocks, the millisecond tick, pins and the FSMC.
pub fn init(dp: pac::Peripherals, mut cp: cortex_m::Peripherals) -> (CardSocket, Otg) {
    clocks(&dp.RCC, &dp.FLASH);

    dp.RCC.ahb1enr().modify(|_, w| {
        w.gpioaen().set_bit();
        w.gpioben().set_bit();
        w.gpioden().set_bit();
        w.gpioeen().set_bit();
        w.gpiofen().set_bit();
        w.gpiogen().set_bit()
    });
    dp.RCC.ahb3enr().modify(|_, w| w.fsmcen().set_bit());

    cp.SYST.set_clock_source(SystClkSource::Core);
    cp.SYST.set_reload(HCLK_HZ / 1000 - 1);
    cp.SYST.clear_current();
    cp.SYST.enable_interrupt();
    cp.SYST.enable_counter();

    pins();

    // SAFETY: the values are the register encodings worked out above.
    unsafe {
        dp.FSMC.pmem4().write(|w| w.bits(BUS_TIMING));
        dp.FSMC.patt4().write(|w| w.bits(BUS_TIMING));
        dp.FSMC.pio4().write(|w| w.bits(BUS_TIMING));
        dp.FSMC
            .pcr4()
            .write(|w| w.bits(PCR_PWAITEN | PCR_PBKEN | PCR_PWID_16));
    }

    let otg = Otg::new(dp.OTG_FS_GLOBAL, dp.OTG_FS_DEVICE, dp.OTG_FS_PWRCLK);
    (CardSocket(()), otg)
}

/// HSE → PLL → 120 MHz system clock, 30 MHz APB1, 60 MHz APB2, 48 MHz USB.
fn clocks(rcc: &pac::RCC, flash: &pac::FLASH) {
    rcc.cr().modify(|_, w| w.hsebyp().bit(HSE_BYPASS));
    rcc.cr().modify(|_, w| w.hseon().set_bit());
    while rcc.cr().read().hserdy().bit_is_clear() {}

    // Three wait states are what 120 MHz needs at 2.7 V and above.
    flash.acr().modify(|_, w| {
        w.latency().ws3();
        w.prften().enabled();
        w.icen().enabled();
        w.dcen().enabled()
    });
    while !flash.acr().read().latency().is_ws3() {}

    // Bus prescalers first, so no bus is ever clocked above its limit.
    rcc.cfgr().modify(|_, w| {
        w.hpre().div1();
        w.ppre1().div4();
        w.ppre2().div2()
    });

    rcc.pllcfgr().modify(|_, w| {
        // SAFETY: the dividers are within the ranges the PLL accepts.
        unsafe {
            w.pllm().bits(PLL_M);
            w.plln().bits(PLL_N);
            w.pllq().bits(PLL_Q);
        }
        w.pllp().div2();
        w.pllsrc().hse()
    });
    rcc.cr().modify(|_, w| w.pllon().set_bit());
    while rcc.cr().read().pllrdy().bit_is_clear() {}

    rcc.cfgr().modify(|_, w| w.sw().pll());
    while !rcc.cfgr().read().sws().is_pll() {}
}

fn pins() {
    PA.set_alternate(PA_USB, AF_OTG_FS);
    PA.set_speed(PA_USB, SPEED_HIGH);
    PA.set_mode(PA_USB, Mode::Alternate);

    PB.write(PB_LED, false);
    PB.set_mode(PB_LED, Mode::Output);

    // The socket starts unpowered: power switch off, RESET and the bus
    // floating (the reset state of the pins).
    PG.write(PG_POWER, !POWER_ON_LEVEL);
    PG.set_mode(PG_POWER, Mode::Output);
    PG.set_pull(PG_CARD_DETECT, PULL_UP);

    // Route the FSMC to its pins now; `bus_drive` later only flips them
    // between floating input and alternate function.
    for (port, bus) in [(PD, PD_BUS), (PE, PE_BUS), (PF, PF_BUS), (PG, PG_BUS)] {
        port.set_alternate(bus, AF_FSMC);
        port.set_speed(bus, SPEED_MEDIUM);
    }
    PD.set_alternate(PD_NWAIT, AF_FSMC);
    PD.set_mode(PD_NWAIT, Mode::Alternate);
    PF.set_alternate(PF_FSMC_CD, AF_FSMC);
    PF.set_pull(PF_FSMC_CD, PULL_UP);
    PF.set_mode(PF_FSMC_CD, Mode::Alternate);
}

/// Connects the FSMC outputs to the card, or floats them.
fn bus_drive(on: bool) {
    let mode = if on { Mode::Alternate } else { Mode::Input };
    for (port, bus) in [(PD, PD_BUS), (PE, PE_BUS), (PF, PF_BUS), (PG, PG_BUS)] {
        port.set_mode(bus, mode);
    }
}

/// Floats every signal to the card and cuts its power.
pub fn socket_off() {
    PG.set_mode(PG_RESET, Mode::Input);
    bus_drive(false);
    PG.write(PG_POWER, !POWER_ON_LEVEL);
}

pub fn set_led(on: bool) {
    PB.write(PB_LED, on);
}

/// The 96-bit unique ID programmed into every chip.
pub fn unique_id() -> [u8; 12] {
    // SAFETY: a readable, constant region of system memory.
    unsafe { UID.read_volatile() }
}

// ---------------------------------------------------------------------------
// Time

static MILLIS: AtomicU32 = AtomicU32::new(0);

#[exception]
fn SysTick() {
    MILLIS.fetch_add(1, Ordering::Relaxed);
}

pub fn millis() -> u32 {
    MILLIS.load(Ordering::Relaxed)
}

// ---------------------------------------------------------------------------
// The socket

/// The PC Card socket on FSMC bank 4. There is one; [`init`] hands it out.
pub struct CardSocket(());

impl Socket for CardSocket {
    fn now_ms(&mut self) -> u32 {
        millis()
    }

    fn card_detected(&mut self) -> bool {
        PG.read() & PG_CARD_DETECT == 0
    }

    fn set_power(&mut self, on: bool) {
        if on {
            // Only Vcc: the card's pull-ups keep it in reset and its inputs
            // inactive until `set_reset` connects the bus.
            PG.write(PG_POWER, POWER_ON_LEVEL);
        } else {
            // Signals first, so nothing feeds the card through its inputs
            // once Vcc is gone.
            socket_off();
        }
    }

    fn set_reset(&mut self, asserted: bool) {
        bus_drive(true);
        PG.write(PG_RESET, asserted);
        PG.set_mode(PG_RESET, Mode::Output);
    }

    fn ready(&mut self) -> bool {
        PF.read() & PF_READY != 0
    }

    // SAFETY, for all bus cycles below: the addresses lie in FSMC bank 4,
    // which `init` enabled; `addr` is below 0x800 by the trait's contract.
    // A byte access makes the FSMC run an 8-bit cycle (CE1# only), a
    // half-word access at an even address a 16-bit one (CE1# and CE2#).

    fn attr_read(&mut self, addr: u16) -> u8 {
        unsafe { ((ATTRIBUTE_SPACE + addr as usize) as *const u8).read_volatile() }
    }

    fn attr_write(&mut self, addr: u16, value: u8) {
        unsafe { ((ATTRIBUTE_SPACE + addr as usize) as *mut u8).write_volatile(value) }
    }

    fn io_read(&mut self, addr: u16) -> u8 {
        unsafe { ((IO_SPACE + addr as usize) as *const u8).read_volatile() }
    }

    fn io_write(&mut self, addr: u16, value: u8) {
        unsafe { ((IO_SPACE + addr as usize) as *mut u8).write_volatile(value) }
    }

    fn io_read_data(&mut self, addr: u16, buf: &mut [u8]) {
        debug_assert!(addr.is_multiple_of(2));
        let register = (IO_SPACE + addr as usize) as *const u16;
        for bytes in buf.chunks_exact_mut(2) {
            bytes.copy_from_slice(&unsafe { register.read_volatile() }.to_le_bytes());
        }
    }

    fn io_write_data(&mut self, addr: u16, buf: &[u8]) {
        debug_assert!(addr.is_multiple_of(2));
        let register = (IO_SPACE + addr as usize) as *mut u16;
        for bytes in buf.chunks_exact(2) {
            unsafe { register.write_volatile(u16::from_le_bytes([bytes[0], bytes[1]])) };
        }
    }
}
