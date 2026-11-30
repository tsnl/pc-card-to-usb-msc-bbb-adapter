//! What the USB side needs from the storage side.

/// The only block size PC Card ATA devices use.
pub const BLOCK_SIZE: usize = 512;

/// State of the removable medium, i.e. of the card in the socket.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Medium {
    /// No card (or it was ejected and not yet pulled out).
    Absent,
    /// A card is being powered up and identified.
    Loading,
    /// A card is present but cannot be used as a disk.
    Incompatible,
    Ready {
        blocks: u32,
        write_protected: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    /// The medium went away.
    NoMedium,
    WriteProtected,
    /// The medium could not be read or written at `lba`.
    Medium,
    /// The device failed or stopped answering.
    Device,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlockError {
    pub kind: ErrorKind,
    /// First block that was not transferred.
    pub lba: u32,
}

/// A removable disk of [`BLOCK_SIZE`]-byte blocks.
///
/// Buffers passed to `read` and `write` are whole blocks, and the caller keeps
/// transfers inside the capacity last reported by [`medium`](Self::medium).
pub trait BlockDevice {
    fn medium(&mut self) -> Medium;

    /// `true` once after each time a medium became ready.
    fn take_medium_changed(&mut self) -> bool;

    fn read(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), BlockError>;

    fn write(&mut self, lba: u32, buf: &[u8]) -> Result<(), BlockError>;

    /// Checks that `blocks` blocks from `lba` can be read, without transferring them.
    fn verify(&mut self, lba: u32, blocks: u32) -> Result<(), BlockError>;

    /// Commits anything the device still holds in a volatile cache.
    fn flush(&mut self) -> Result<(), BlockError>;

    /// Flushes and puts the device into its low-power state; it wakes up on
    /// the next access.
    fn stop(&mut self);

    /// Flushes and releases the medium so it can be pulled out safely. It then
    /// reads as [`Medium::Absent`] until [`load`](Self::load) or re-insertion.
    fn eject(&mut self);

    /// Takes an ejected medium that is still in place back into use.
    fn load(&mut self);
}
