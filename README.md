# pc-card-to-usb-msc-bbb-adapter

Firmware, in Rust, for an STM32F205/207 that puts a 16-bit PC Card socket on
USB. A PC Card ATA device in the socket — an ATA flash card, a CompactFlash
card in a PC Card adapter, a Type II/III hard disk — shows up on the host as a
removable disk: USB Mass Storage class, SCSI transparent command set,
Bulk-Only Transport ("BBB").

## Status

**This firmware has never run on real hardware.** There was none to run it on.
What has been done instead:

| Check | What it covers |
|---|---|
| `cargo test` — 60 tests on the build machine | All protocol logic, driven end to end: a packet-level USB host talks through `usb-device` and the mass storage class to a register-level model of an ATA PC Card. |
| `tools/emulate/run.py` — the firmware image on an emulated Cortex-M3 | Start-up and the STM32 specifics: clock tree and flash wait states against the chip's limits, pin configuration against the wiring table below, FSMC mode and bus timing, the socket's power-up sequence, USB enumeration through the real controller driver, reads and writes, reset recovery with data toggles modelled, bus resets at every point of the main loop, card removal. |

Both were checked for sensitivity by deliberately breaking the code (70
mutations in total, all caught), and the code was reviewed once independently
of its author.

The emulated chip is a model written from the reference manual, not silicon.
It catches logic and configuration mistakes; it says nothing about signal
integrity, real bus timing, errata, or cards that deviate from the standard.
Expect a bring-up session with a logic analyser before this reads its first
real card.

## What it does

- Detects insertion (CD1#/CD2#, debounced), switches card power, runs the
  reset sequence, and powers the socket down again on removal.
- Reads the card's CIS, accepts fixed-disk functions only, and configures the
  card for I/O-mapped ATA (the mode PC hosts have always used): the contiguous
  16-register configuration if the card has one, else the 1F0h/3F6h one.
- Drives the ATA task file in PIO mode: LBA28, with CHS addressing for drives
  that predate LBA. A drive left with data on offer by a failed command is
  given a soft reset.
- Presents one logical unit with 512-byte blocks. Commands: TEST UNIT READY,
  REQUEST SENSE, INQUIRY, MODE SENSE (6) and (10), READ CAPACITY (10), READ
  FORMAT CAPACITIES, READ (10), WRITE (10), VERIFY (10), SYNCHRONIZE CACHE
  (10), START STOP UNIT (stop, eject, load), PREVENT ALLOW MEDIUM REMOVAL.
- Reports a write-protect switch (from the card's Pin Replacement Register),
  medium changes (unit attention), and the failing block of medium errors.
- Turns the drive's write cache off, so a finished write is on the medium.
  Where the drive will not turn it off, every write is followed by a flush.
- Ejecting from the host flushes the card's cache, spins a disk down and
  powers the socket off, so the card can be pulled safely.
- A card that stops answering is power-cycled and started afresh.
- The LED is on while a card is ready and flickers during transfers.

### Bulk-Only Transport behaviour

All thirteen host/device data-length cases of the specification are handled,
with as few stalls as possible:

- Data-out the device has no use for is read and dropped, which the
  specification allows as an alternative to stalling the pipe.
- A data-in phase that comes up short is ended with a short or zero-length
  packet. **This deviates from the letter of the specification**, which wants
  the bulk-in pipe stalled as well (or the data padded to full length). Hosts
  accept it — Linux's own mass storage gadget does the same when told not to
  stall — but a compliance tester may object.
- Both bulk pipes are stalled on an invalid CBW, and stay stalled — across
  Clear Feature — until the host performs reset recovery, as required.

The reason for avoiding stalls is the controller driver, which does not
restart an endpoint's data toggle when a halt is cleared. `firmware/src/otg.rs`
adds that, but it is code that has only met a model of the controller.

### Not supported

- Cards that are not ATA disks: SRAM and linear flash memory cards, network
  and modem cards, CardBus cards.
- Memory-mapped ATA, 8-bit-only cards, LBA48 (cards are used up to the LBA28
  limit of 128 GiB).
- USB high speed. The on-chip full-speed PHY limits throughput to about
  1 MB/s; high speed would need an external ULPI PHY.
- USB suspend: the firmware keeps running and the card stays powered.

## Hardware

The firmware targets an STM32F205 or STM32F207 in a 144-pin (or larger)
package; smaller packages lack the FSMC's PC Card signals. There is no
reference board. The wiring below is what `firmware/src/board.rs` assumes.

### PC Card socket

The FSMC signals are fixed by the chip (alternate function 12); the GPIO
signals are constants in `board.rs` and can be moved.

| Socket signal (pin) | MCU pin | |
|---|---|---|
| D0 – D3 (30, 31, 32, 2) | PD14, PD15, PD0, PD1 | FSMC_D0 – D3 |
| D4 – D12 (3 – 6, 64 – 66, 37, 38) | PE7 – PE15 | FSMC_D4 – D12 |
| D13 – D15 (39, 40, 41) | PD8, PD9, PD10 | FSMC_D13 – D15 |
| A0 – A5 (29 – 24) | PF0 – PF5 | FSMC_A0 – A5 |
| A6 – A9 (23, 22, 12, 11) | PF12 – PF15 | FSMC_A6 – A9 |
| A10 (8) | PG0 | FSMC_A10 |
| A11 – A25 | — | tie to ground at the socket |
| CE1# (7), CE2# (42) | PG10, PG11 | FSMC_NCE4_1, FSMC_NCE4_2 |
| OE# (9), WE# (15) | PD4, PD5 | FSMC_NOE, FSMC_NWE |
| IORD# (44), IOWR# (45) | PF6, PF8 | FSMC_NIORD, FSMC_NIOWR |
| REG# (61) | PF7 | FSMC_NREG |
| WAIT# (59) | PD6 | FSMC_NWAIT; 10 kΩ pull-up to card Vcc |
| READY / IREQ# (16) | PF10 | GPIO input; 10 kΩ pull-up to card Vcc |
| RESET (58) | PG4 | GPIO; floats while the card is unpowered |
| CD1# (36), CD2# (67) | PG2, PG3 | GPIO inputs with the MCU's pull-ups; connect directly |
| Vcc (17, 51), Vpp1/2 (18, 52) | — | 5 V through a load switch, enabled by PG5 (high = on; pull it down so the switch is off while the MCU is in reset) |
| GND (1, 34, 35, 68) | GND | |
| WP/IOIS16# (33), INPACK# (60), BVD1/2 (63, 62), VS1#/VS2# (43, 57) | — | not used; leave open |

Other pins:

| Function | MCU pin | |
|---|---|---|
| FSMC_CD | PF9 | **leave unconnected** — see below |
| USB D−, D+ | PA11, PA12 | OTG_FS, device only; VBUS sensing is off |
| Status LED | PB0 | lit when high |
| Clock | OSC_IN/OSC_OUT | 8 MHz crystal (`HSE_HZ`, `HSE_BYPASS` in `board.rs`) |

Socket pin numbers are from memory of the PC Card standard; check them against
your socket's datasheet before laying out a board.

### Things the wiring depends on

- **5 V socket.** Card Vcc is a single switched 5 V rail, so use a 5 V-keyed
  socket: a 3.3 V-only card must not fit. The voltage-sense pins are not read.
- **5 V signals into the MCU.** The card drives its outputs at card Vcc. The
  design relies on the MCU pins in the table being 5 V-tolerant; confirm that
  for your exact part in its datasheet. For the same reason no internal
  pull-ups are used on lines the card drives, hence the external ones on WAIT#
  and READY. Pull the card-detect lines up to 3.3 V only (the internal
  pull-ups do that).
- **No bus buffers.** The MCU is wired straight to the socket. While the card
  is unpowered the firmware floats every bus pin and RESET, so nothing
  back-feeds the card through its inputs. A design for anything but the bench
  should put bus switches or level translators in between.
- **WAIT# and READY must be connected.** The FSMC honours WAIT# (the standard
  lets a card stretch a cycle for up to 12 µs), so a WAIT# input that floats
  low would hang the bus. Start-up waits for READY.
- **FSMC_CD stays unconnected.** The FSMC raises a bus error on any PC Card
  access while its own card-detect input reads low. The firmware holds that
  input high with the internal pull-up and watches the real card-detect pins
  as GPIO instead.
- **Power.** The descriptor asks the host for 500 mA, and the socket is not
  powered until the host has configured the device. Once it has been, the card
  stays powered across later bus resets.
- **Development boards** usually have other things on some of these pins (on
  Nucleo-144 boards, for instance, the debugger's serial port and the Ethernet
  PHY). Check the board's manual and free the pins first.

### Bus timing

Every bus cycle uses 150 ns address setup, a 300 ns strobe and 150 ns hold
(`SETUP_NS`, `STROBE_NS`, `HOLD_NS` in `board.rs`). That is deliberately slow
— within 5 V PC Card I/O and attribute-memory timing and ATA PIO mode 0 — and
still several times faster than full-speed USB can carry the data away.

## Building

Requires `rustup`; `rust-toolchain.toml` selects the toolchain and the
`thumbv7m-none-eabi` target.

```sh
cargo test                # core logic, on the build machine
cargo firmware            # firmware ELF: target/thumbv7m-none-eabi/release/pccard-usb-firmware
cargo flash               # build, flash and run through probe-rs (STM32F207ZG)
```

To check the firmware image without hardware:

```sh
python3 -m venv .venv && .venv/bin/pip install -r tools/emulate/requirements.txt
.venv/bin/python tools/emulate/run.py target/thumbv7m-none-eabi/release/pccard-usb-firmware
```

For a part with less flash or RAM, adjust `firmware/memory.x`. For a
different chip name, change `--chip` in `.cargo/config.toml`.

## Layout

```
pccard-msc/        no_std library, no hardware access, no unsafe code
  src/socket.rs    the Socket trait: bus cycles and control signals of the socket
  src/cis.rs       Card Information Structure: is it an ATA card, how to configure it
  src/ata.rs       ATA PIO commands
  src/slot.rs      card life cycle; implements BlockDevice
  src/scsi.rs      SCSI command set
  src/msc.rs       Bulk-Only Transport class for usb-device
  tests/           simulated card, simulated USB host, and the tests using them
firmware/          the STM32F2 binary
  src/board.rs     clocks, pins, FSMC, the Socket implementation
  src/otg.rs       OTG_FS glue for synopsys-usb-otg, and two workarounds for it
  src/main.rs      the main loop
tools/emulate/     runs the firmware image against models of the chip, a card and a host
```

`otg.rs` works around two things `synopsys-usb-otg` 0.5 does not do and
Bulk-Only Transport needs: it restarts data toggles at DATA0 after Clear
Feature(ENDPOINT_HALT), Set Configuration and Set Interface, and it withdraws
a packet still queued for the host when the host abandons a command (Bulk-Only
Mass Storage Reset, or a bus reset followed by Set Configuration).

## Bringing it up

In the order things can go wrong on a first board:

1. With no card, PG5 low and nothing driven into the socket; the device
   enumerates and reports "medium not present".
2. On insertion: Vcc after about 0.1 s. Another 0.3 s later the bus pins come
   alive and RESET is driven high for 10 ms, then low. 40 ms after that,
   attribute-memory reads at even addresses from 0 (the CIS).
3. Bus cycles to odd I/O addresses (the status register is at offset 7) must
   be 8-bit cycles: CE1# low, CE2# high, data on D0 – D7. If the FSMC does not
   behave that way on your part, nothing after the CIS will work.
4. A write of 41h to attribute address 200h (the configuration register, on
   most cards), then status polling until BSY clears, then IDENTIFY DEVICE.
5. The LED comes on. From here the host's own tools take over.

## Before shipping anything

- The USB IDs are the [pid.codes](https://pid.codes/1209/0001/) test pair
  `1209:0001`. They are for the bench; a distributed device needs its own.
- There is no licence file yet.
