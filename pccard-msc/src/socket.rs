//! The hardware boundary: one 16-bit PC Card socket.

/// Size of each address space the adapter can reach: it drives A0–A10 only.
///
/// That is what the STM32 FSMC offers in PC Card mode, and it is all a PC Card
/// ATA device needs (CIS and configuration registers in attribute memory, the
/// task file in I/O space). A11–A25 of the socket must be tied low.
pub const ADDRESS_SPACE: u16 = 0x800;

/// Bus cycles and control signals of one PC Card socket.
///
/// Addresses are below [`ADDRESS_SPACE`]. Bus cycles may only be issued while
/// the socket is powered and out of reset.
pub trait Socket {
    /// Free-running millisecond counter; wraps around.
    fn now_ms(&mut self) -> u32;

    /// `true` while both card-detect pins (CD1#, CD2#) are pulled low by a card.
    fn card_detected(&mut self) -> bool;

    /// Switches card Vcc.
    ///
    /// While power is off, no signal may be driven high into the card (drive
    /// low or float). Turning power on leaves the signals floating — the card's
    /// own pull-ups hold it in reset — until [`set_reset`](Self::set_reset) is
    /// first called.
    fn set_power(&mut self, on: bool);

    /// Drives RESET (active high) and, from the first call after power-on,
    /// the rest of the bus.
    fn set_reset(&mut self, asserted: bool);

    /// Level of READY (pin 16). Only meaningful before the card is switched
    /// to an I/O configuration, where the pin becomes IREQ#.
    fn ready(&mut self) -> bool;

    /// Reads a byte from attribute memory (REG# low, OE#).
    fn attr_read(&mut self, addr: u16) -> u8;

    /// Writes a byte to attribute memory (REG# low, WE#).
    fn attr_write(&mut self, addr: u16, value: u8);

    /// Reads a byte from I/O space (8-bit cycle: CE1# only).
    fn io_read(&mut self, addr: u16) -> u8;

    /// Writes a byte to I/O space (8-bit cycle: CE1# only).
    fn io_write(&mut self, addr: u16, value: u8);

    /// Fills `buf` with 16-bit reads of the one I/O address `addr`
    /// (CE1# and CE2#), low byte first. `buf.len()` is even.
    fn io_read_data(&mut self, addr: u16, buf: &mut [u8]);

    /// Sends `buf` as 16-bit writes to the one I/O address `addr`
    /// (CE1# and CE2#), low byte first. `buf.len()` is even.
    fn io_write_data(&mut self, addr: u16, buf: &[u8]);
}
