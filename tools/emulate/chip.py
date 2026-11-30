"""An emulated STM32F2 for the firmware image: a Cortex-M3 core (Unicorn) with
models of the RCC, flash interface, GPIO, SysTick and FSMC, and a PC Card ATA
card in the socket. The OTG_FS core and a USB host are in `usb.py`.

The models are deliberately strict: anything the firmware does that the real
hardware would not tolerate (a bus cycle to an unpowered card, an access of
the wrong width, a reserved register value) raises `Violation`.

The wiring assumed here is the one in the README. It is written down a second
time on purpose, so that it is checked against `firmware/src/board.rs` rather
than derived from it.
"""

import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UcError
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_CPU_ARM_CORTEX_M3

SECTOR = 512

# Frequency at OSC_IN; must match HSE_HZ in firmware/src/board.rs.
HSE_HZ = 8_000_000

# One simulated millisecond is this many instructions. The real chip runs
# some 50 times more per millisecond; the firmware only ever looks at its
# millisecond counter, so a slower "CPU" changes nothing but emulation time.
INSTRUCTIONS_PER_MS = 2000


class Violation(Exception):
    """The firmware did something the hardware does not allow."""


# ---------------------------------------------------------------------------
# PC Card ATA card

CIS = bytes([
    0x01, 0x04, 0xDF, 0x4A, 0x01, 0xFF,
    0x1C, 0x04, 0x02, 0xD9, 0x01, 0xFF,
    0x18, 0x02, 0xDF, 0x01,
    0x20, 0x04, 0x45, 0x00, 0x01, 0x04,
    0x15, 0x0E, 0x04, 0x01, 0x41, 0x43, 0x4D, 0x45, 0x00, 0x46, 0x4C, 0x41, 0x53, 0x48, 0x00, 0xFF,
    0x21, 0x02, 0x04, 0x01,
    0x22, 0x02, 0x01, 0x01,
    0x22, 0x03, 0x02, 0x0C, 0x0F,
    0x1A, 0x05, 0x01, 0x03, 0x00, 0x02, 0x0F,
    0x1B, 0x08, 0xC0, 0xC0, 0xA1, 0x01, 0x55, 0x08, 0x00, 0x20,
    0x1B, 0x06, 0x00, 0x01, 0x21, 0xB5, 0x1E, 0x4D,
    0x1B, 0x0A, 0xC1, 0x41, 0x99, 0x01, 0x55, 0x64, 0xF0, 0xFF, 0xFF, 0x20,
    0x1B, 0x06, 0x01, 0x01, 0x21, 0xB5, 0x1E, 0x4D,
    0x1B, 0x0F, 0xC2, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0xF0, 0x01, 0x07, 0xF6, 0x03, 0x01, 0xEE, 0x20,
    0x1B, 0x06, 0x02, 0x01, 0x21, 0xB5, 0x1E, 0x4D,
    0x1B, 0x0F, 0xC3, 0x41, 0x99, 0x01, 0x55, 0xEA, 0x61, 0x70, 0x01, 0x07, 0x76, 0x03, 0x01, 0xEE, 0x20,
    0x1B, 0x06, 0x03, 0x01, 0x21, 0xB5, 0x1E, 0x4D,
    0x14, 0x00,
    0xFF,
])

BSY, DRDY, DSC, DRQ, ERR = 0x80, 0x40, 0x10, 0x08, 0x01


def pattern(lba):
    data = bytearray((lba * 7 + i * 13 + (i >> 8)) & 0xFF for i in range(SECTOR))
    data[:4] = struct.pack("<I", lba)
    return bytes(data)


class Card:
    """An LBA flash card, register-compatible with PC Card ATA in I/O mode."""

    def __init__(self, sectors):
        self.sectors = sectors
        self.disk = bytearray(b"".join(pattern(lba) for lba in range(sectors)))
        self.commands = []
        self.reset()

    def reset(self):
        self.cor = 0
        self.control = 0
        self.regs = [0] * 8          # task file as written
        self.error = 0
        self.status = DRDY | DSC
        self.busy = 0
        self.buffer = None           # sector in flight
        self.position = 0
        self.transfer = None         # ("identify",) | ("read", lba, left) | ("write", lba, left)
        # For one bus cycle after a command or a block of data the status
        # registers still show the old state: the device has 400 ns to raise BSY.
        self.stale_status = None

    # -- attribute memory
    def attr_read(self, addr):
        if addr & 1:
            return 0xFF
        if addr == 0x200:
            return self.cor
        if addr in (0x202, 0x204, 0x206):
            return 0x00
        index = addr // 2
        return CIS[index] if index < len(CIS) else 0xFF

    def attr_write(self, addr, value):
        if addr == 0x200:
            self.cor = value & 0x7F

    # -- I/O space
    def decode(self, addr):
        """0-7: command block register, 8: control block, None: not decoded."""
        index = self.cor & 0x3F
        if index == 1:
            low = addr & 0x0F
            return low if low < 8 else 8 if low == 0x0E else None
        for config, command, control in ((2, 0x1F0, 0x3F6), (3, 0x170, 0x376)):
            if index == config:
                if command <= addr < command + 8:
                    return addr - command
                return 8 if addr == control else None
        return None

    def io_read8(self, addr):
        reg = self.decode(addr)
        if reg is None:
            return 0xFF
        if reg == 0:
            raise Violation("8-bit read of the ATA data register")
        stale, self.stale_status = self.stale_status, None
        if reg in (7, 8):
            if stale is not None:
                return stale
            if self.busy:
                self.busy -= reg == 7
                return BSY
            return self.status
        if reg == 1:
            return self.error
        return self.regs[reg]

    def io_write8(self, addr, value):
        reg = self.decode(addr)
        if reg is None:
            return
        self.stale_status = None
        if reg == 8:
            self.control = value
            return
        if reg == 0:
            raise Violation("8-bit write of the ATA data register")
        if self.busy or self.status & DRQ:
            raise Violation("task file written while the drive is busy or mid-transfer")
        if reg == 7:
            self.execute(value)
        else:
            self.regs[reg] = value

    def execute(self, command):
        self.commands.append(command)
        self.stale_status = self.status
        self.error = 0
        self.busy = 2
        count = self.regs[2] or 256
        device = self.regs[6]
        lba = (device & 0x0F) << 24 | self.regs[5] << 16 | self.regs[4] << 8 | self.regs[3]
        if command == 0xEC:
            words = [0] * 256
            words[0] = 0x848A
            words[1], words[3], words[6] = max(self.sectors // 32, 1), 2, 16
            words[49] = 1 << 9
            words[60], words[61] = self.sectors & 0xFFFF, self.sectors >> 16
            self.start_in(struct.pack("<256H", *words), ("identify",))
        elif command in (0x20, 0x30, 0x40):
            if not device & 0x40:
                raise Violation("the firmware used CHS addressing on an LBA card")
            if lba + count > self.sectors:
                self.fail(0x10)
            elif command == 0x20:
                self.start_in(self.disk[lba * SECTOR:(lba + 1) * SECTOR], ("read", lba, count))
            elif command == 0x30:
                self.buffer, self.position = bytearray(SECTOR), 0
                self.transfer = ("write", lba, count)
                self.status = DRDY | DSC | DRQ
            else:
                self.status = DRDY | DSC
        elif command in (0xE0, 0xE7, 0xEF):
            self.status = DRDY | DSC
        else:
            self.fail(0x04)

    def fail(self, error):
        self.error = error
        self.status = DRDY | DSC | ERR
        self.transfer = None

    def start_in(self, data, transfer):
        self.buffer, self.position = bytes(data), 0
        self.transfer = transfer
        self.status = DRDY | DSC | DRQ

    def check_data(self, addr):
        if self.decode(addr) != 0:
            raise Violation(f"16-bit access to I/O address {addr:#x}, which is not the data register")
        if self.busy or not self.status & DRQ:
            raise Violation("data register accessed without DRQ")

    def data_read16(self, addr):
        self.check_data(addr)
        if self.transfer[0] == "write":
            raise Violation("data read during a write command")
        word = self.buffer[self.position] | self.buffer[self.position + 1] << 8
        self.position += 2
        if self.position == SECTOR:
            self.stale_status = self.status
            self.busy = 2
            if self.transfer[0] == "read" and self.transfer[2] > 1:
                _, lba, left = self.transfer
                self.start_in(self.disk[(lba + 1) * SECTOR:(lba + 2) * SECTOR], ("read", lba + 1, left - 1))
            else:
                self.transfer = None
                self.status = DRDY | DSC
        return word

    def data_write16(self, addr, value):
        self.check_data(addr)
        if self.transfer[0] != "write":
            raise Violation("data written during a read command")
        self.buffer[self.position] = value & 0xFF
        self.buffer[self.position + 1] = value >> 8
        self.position += 2
        if self.position == SECTOR:
            _, lba, left = self.transfer
            self.disk[lba * SECTOR:(lba + 1) * SECTOR] = self.buffer
            self.stale_status = self.status
            self.busy = 2
            if left > 1:
                self.buffer, self.position = bytearray(SECTOR), 0
                self.transfer = ("write", lba + 1, left - 1)
            else:
                self.transfer = None
                self.status = DRDY | DSC


# ---------------------------------------------------------------------------
# The chip

GPIO_BASE = 0x4002_0000
RCC_BASE = 0x4002_3800
FLASH_BASE = 0x4002_3C00

PORTS = "ABCDEFGHI"
MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFRL, AFRH = range(0, 0x28, 4)

# Pins, as (port, mask).
BUS_PINS = {
    "D": 0b1100_0111_0011_0011,   # D0-D3, D13-D15, NOE, NWE
    "E": 0xFF80,                  # D4-D12
    "F": 0xF1FF,                  # A0-A9, NIORD, NREG, NIOWR
    "G": 0x0C01,                  # A10, NCE4_1, NCE4_2
}
PIN_NWAIT = ("D", 1 << 6)
PIN_FSMC_CD = ("F", 1 << 9)
PIN_READY = ("F", 1 << 10)
PIN_CD = ("G", 1 << 2 | 1 << 3)
PIN_RESET = ("G", 1 << 4)
PIN_POWER = ("G", 1 << 5)
PIN_LED = ("B", 1 << 0)
PIN_USB = ("A", 1 << 11 | 1 << 12)


def field2(value, pin):
    return value >> (2 * pin) & 3


class Chip:
    def __init__(self, elf_path):
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
        uc = self.uc

        uc.mem_map(0x0800_0000, 0x10_0000)
        uc.mem_map(0x2000_0000, 0x2_0000)
        uc.mem_map(0x1FFF_7000, 0x1000)
        uc.mem_write(0x1FFF_7A10, bytes.fromhex("0123456789abcdef0f1e2d3c"))

        with open(elf_path, "rb") as f:
            elf = ELFFile(f)
            for segment in elf.iter_segments():
                if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                    uc.mem_write(segment["p_paddr"], segment.data())
            symbols = elf.get_section_by_name(".symtab")
            self.millis_addr = next(s["st_value"] for s in symbols.iter_symbols() if "MILLIS" in s.name)

        uc.mmio_map(0x4000_0000, 0x3_0000, self._periph_read, None, self._periph_write, None)
        uc.mmio_map(0xA000_0000, 0x1000, self._fsmc_read, None, self._fsmc_write, None)
        uc.mmio_map(0x9000_0000, 0x1000_0000, self._card_read, None, self._card_write, None)
        uc.mmio_map(0xE000_0000, 0x10_0000, self._scs_read, None, self._scs_write, None)

        self.time_ms = 0
        self.failure = None
        self.reset_requested = False

        self.rcc = {0x00: 0x0000_0083, 0x04: 0x2400_3010}
        self.flash_acr = 0
        self.gpio = {p: [0] * 10 for p in PORTS}
        self.gpio["A"][0] = 0xA800_0000
        self.gpio["B"][0] = 0x0000_0280
        self.fsmc = {0xA0: 0x18, 0xA8: 0xFCFC_FCFC, 0xAC: 0xFCFC_FCFC, 0xB0: 0xFCFC_FCFC}
        self.systick = {}

        self.card = None             # the card in the socket, if any
        self.card_reset = True       # RESET as the card sees it
        self.signals = []            # (ms, (powered, reset, bus driven)) at every change
        self._socket_state = (False, True, False)

        sp, pc = struct.unpack("<II", uc.mem_read(0x0800_0000, 8))
        uc.reg_write(UC_ARM_REG_SP, sp)
        self.pc = pc

    # -- running
    def run_ms(self, ms):
        for _ in range(ms):
            try:
                self.uc.emu_start(self.pc | 1, 0xFFFF_FFFE, count=INSTRUCTIONS_PER_MS)
            except UcError as error:
                pc = self.uc.reg_read(UC_ARM_REG_PC)
                raise Violation(f"CPU fault at pc={pc:#010x}: {error}") from self.failure
            if self.failure:
                raise self.failure
            if self.reset_requested:
                raise Violation("the firmware requested a system reset (panic or hard fault)")
            self.pc = self.uc.reg_read(UC_ARM_REG_PC)
            self.time_ms += 1
            self.uc.mem_write(self.millis_addr, struct.pack("<I", self.time_ms & 0xFFFF_FFFF))

    def step(self, instructions):
        """Advances the firmware by a number of instructions, within the current millisecond."""
        if instructions:
            self.uc.emu_start(self.pc | 1, 0xFFFF_FFFE, count=instructions)
            if self.failure:
                raise self.failure
            self.pc = self.uc.reg_read(UC_ARM_REG_PC)

    def run_until(self, condition, limit_ms, what):
        for _ in range(limit_ms):
            if condition():
                return
            self.run_ms(1)
        if not condition():
            raise Violation(f"timed out after {limit_ms} ms waiting for {what}")

    def _guard(self, function, *args):
        """Runs a peripheral model; a violation stops emulation and is re-raised by `run_ms`."""
        try:
            return function(*args)
        except Exception as error:  # noqa: BLE001 - must not propagate through the emulator
            if self.failure is None:
                self.failure = error
            self.uc.emu_stop()
            return 0

    # -- pins
    def pin_mode(self, pin):
        port, mask = pin
        modes = {field2(self.gpio[port][MODER // 4], n) for n in range(16) if mask >> n & 1}
        return modes.pop() if len(modes) == 1 else None

    def pin_out(self, pin):
        port, mask = pin
        return self.gpio[port][ODR // 4] & mask == mask

    @property
    def card_powered(self):
        return self.pin_mode(PIN_POWER) == 1 and self.pin_out(PIN_POWER)

    @property
    def bus_driven(self):
        return all(self.pin_mode((port, mask)) == 2 for port, mask in BUS_PINS.items())

    @property
    def bus_floating(self):
        return all(self.pin_mode((port, mask)) == 0 for port, mask in BUS_PINS.items())

    @property
    def led(self):
        return self.pin_mode(PIN_LED) == 1 and self.pin_out(PIN_LED)

    def _socket_changed(self):
        """Derives what the card sees from the GPIO state after any GPIO write."""
        powered = self.card_powered
        reset_mode = self.pin_mode(PIN_RESET)
        # RESET floats high through the card's pull-up unless driven low.
        reset = not (reset_mode == 1 and not self.pin_out(PIN_RESET))
        if not powered:
            if reset_mode == 1 and self.pin_out(PIN_RESET):
                raise Violation("RESET driven high into an unpowered card")
            if not self.bus_floating:
                raise Violation("bus driven into an unpowered card")
        state = (powered, reset, self.bus_driven)
        if self._socket_state != state:
            self._socket_state = state
            self.signals.append((self.time_ms, state))
            if self.card and (not powered or reset):
                self.card.reset()
        self.card_reset = reset

    def _gpio_read(self, port, reg):
        if reg == IDR:
            value = self.gpio[port][ODR // 4] & self._output_mask(port)
            if port == "G":
                # CD1#/CD2#: pulled up, grounded by a card.
                value |= 0 if self.card else PIN_CD[1]
            if port == "F":
                value |= PIN_FSMC_CD[1]  # pulled up
                if self.card and self.card_powered and not self.card_reset:
                    value |= PIN_READY[1]
            if port == "D" and self.card_powered:
                value |= PIN_NWAIT[1]
            return value
        return self.gpio[port][reg // 4]

    def _output_mask(self, port):
        moder = self.gpio[port][MODER // 4]
        return sum(1 << n for n in range(16) if field2(moder, n) == 1)

    def _gpio_write(self, port, reg, value):
        regs = self.gpio[port]
        if reg == BSRR:
            regs[ODR // 4] = (regs[ODR // 4] | value & 0xFFFF) & ~(value >> 16) & 0xFFFF
        elif reg == IDR:
            raise Violation("write to GPIO IDR")
        else:
            regs[reg // 4] = value
        self._socket_changed()

    # -- 0x4000_0000: RCC, FLASH, GPIO
    def _periph_read(self, uc, offset, size, _):
        return self._guard(self._periph_read_checked, offset, size)

    def _periph_read_checked(self, offset, size):
        addr = 0x4000_0000 + offset
        if size != 4:
            raise Violation(f"{size}-byte read of peripheral register {addr:#x}")
        if GPIO_BASE <= addr < GPIO_BASE + 0x400 * len(PORTS):
            port = PORTS[(addr - GPIO_BASE) // 0x400]
            return self._gpio_read(port, (addr - GPIO_BASE) % 0x400)
        if RCC_BASE <= addr < RCC_BASE + 0x400:
            reg = addr - RCC_BASE
            value = self.rcc.get(reg, 0)
            if reg == 0x00:   # CR: ready flags follow the enables
                value |= 0x2
                value |= (value >> 16 & 1) << 17 | (value >> 24 & 1) << 25
            if reg == 0x08:   # CFGR: SWS follows SW
                value = value & ~0xC | (value & 3) << 2
            return value
        if addr == FLASH_BASE:
            return self.flash_acr
        raise Violation(f"read of unmodelled peripheral register {addr:#x}")

    def _periph_write(self, uc, offset, size, value, _):
        self._guard(self._periph_write_checked, offset, size, value)

    def _periph_write_checked(self, offset, size, value):
        addr = 0x4000_0000 + offset
        if size != 4:
            raise Violation(f"{size}-byte write of peripheral register {addr:#x}")
        if GPIO_BASE <= addr < GPIO_BASE + 0x400 * len(PORTS):
            port = PORTS[(addr - GPIO_BASE) // 0x400]
            if not self.rcc.get(0x30, 0) >> PORTS.index(port) & 1:
                raise Violation(f"GPIO{port} written before its clock was enabled")
            self._gpio_write(port, (addr - GPIO_BASE) % 0x400, value)
        elif RCC_BASE <= addr < RCC_BASE + 0x400:
            reg = addr - RCC_BASE
            if reg == 0x08 and value & 3 == 2:
                self._check_clock_switch(value)
            self.rcc[reg] = value
        elif addr == FLASH_BASE:
            self.flash_acr = value
        else:
            raise Violation(f"write of unmodelled peripheral register {addr:#x}")

    def _check_clock_switch(self, cfgr):
        """The moment the system clock moves to the PLL, everything must be in place."""
        cr, pll = self.rcc[0x00], self.rcc[0x04]
        m, n, p, q = pll & 0x3F, pll >> 6 & 0x1FF, (pll >> 16 & 3) * 2 + 2, pll >> 24 & 0xF
        if not (cr >> 16 & 1 and cr >> 24 & 1 and pll >> 22 & 1):
            raise Violation("switched to the PLL without HSE and PLL running from HSE")
        vco_in = HSE_HZ / m
        vco = vco_in * n
        self.sysclk = vco / p
        self.usb_clk = vco / q
        hpre, ppre1, ppre2 = cfgr >> 4 & 0xF, cfgr >> 10 & 7, cfgr >> 13 & 7

        def apb(prescaler):
            return self.sysclk / (1 if prescaler < 4 else 2 << (prescaler - 4))

        # Limits from the STM32F2 reference manual and datasheet (2.7-3.6 V).
        limits = [
            (1e6 <= vco_in <= 2e6, f"VCO input {vco_in:.0f} Hz"),
            (192 <= n <= 432, f"PLLN {n}"),
            (192e6 <= vco <= 432e6, f"VCO {vco:.0f} Hz"),
            (self.sysclk <= 120e6, f"SYSCLK {self.sysclk:.0f} Hz"),
            (self.usb_clk == 48e6, f"USB clock {self.usb_clk:.0f} Hz"),
            (hpre < 8, "AHB prescaler in use"),
            (apb(ppre1) <= 30e6, f"APB1 {apb(ppre1):.0f} Hz"),
            (apb(ppre2) <= 60e6, f"APB2 {apb(ppre2):.0f} Hz"),
            # One flash wait state per started 30 MHz.
            ((self.flash_acr & 7) >= -(-self.sysclk // 30e6) - 1, f"flash latency {self.flash_acr & 7}"),
        ]
        problems = [text for ok, text in limits if not ok]
        if problems:
            raise Violation("clock tree out of limits: " + ", ".join(problems))

    # -- 0xA000_0000: FSMC registers
    def _fsmc_read(self, uc, offset, size, _):
        return self.fsmc.get(offset, 0)

    def _fsmc_write(self, uc, offset, size, value, _):
        def checked():
            if not self.rcc.get(0x38, 0) & 1:
                raise Violation("FSMC written before its clock was enabled")
            self.fsmc[offset] = value
        self._guard(checked)

    def bus_timing_ns(self, register):
        """(setup, strobe, hold, hi-z) of a PMEM/PATT/PIO value, in nanoseconds."""
        value = self.fsmc[register]
        setup, wait, hold, hiz = value & 0xFF, value >> 8 & 0xFF, value >> 16 & 0xFF, value >> 24
        if setup == 0xFF or wait in (0, 0xFF) or hold in (0, 0xFF) or hiz == 0xFF:
            raise Violation(f"reserved value in FSMC timing register {register:#x}: {value:#010x}")
        period = 1e9 / self.sysclk
        return ((setup + 1) * period, (wait + 1) * period, hold * period, hiz * period)

    # -- 0x9000_0000: the PC Card spaces of FSMC bank 4
    def _card_access(self, offset, size):
        if self.fsmc[0xA0] != 0x16:
            raise Violation(f"PC Card access with FSMC_PCR4 = {self.fsmc[0xA0]:#x}")
        if self.pin_mode(PIN_FSMC_CD) != 2 or field2(self.gpio["F"][PUPDR // 4], 9) != 1:
            raise Violation("PC Card access without FSMC_CD held high (bus error on real hardware)")
        if not (self.card_powered and self.bus_driven and not self.card_reset):
            raise Violation("bus cycle while the card is off, in reset, or the bus is floating")
        if self.pin_mode(PIN_NWAIT) != 2:
            raise Violation("NWAIT is not routed to the FSMC")
        space = {0x0: "common", 0x8: "attribute", 0xC: "io"}.get(offset >> 24)
        addr = offset & 0x00FF_FFFF
        if space is None or addr >= 0x800:
            raise Violation(f"access outside the PC Card spaces: {0x9000_0000 + offset:#x}")
        if space == "common":
            raise Violation("access to common memory (the firmware uses I/O mode only)")
        if size == 2 and addr & 1:
            raise Violation("16-bit access at an odd address")
        if size not in (1, 2):
            raise Violation(f"{size}-byte access to the card")
        return space, addr

    def _card_read(self, uc, offset, size, _):
        def checked():
            space, addr = self._card_access(offset, size)
            if self.card is None:
                return 0xFFFF if size == 2 else 0xFF
            if space == "attribute":
                if size != 1:
                    raise Violation("16-bit access to attribute memory")
                return self.card.attr_read(addr)
            return self.card.io_read8(addr) if size == 1 else self.card.data_read16(addr)
        return self._guard(checked)

    def _card_write(self, uc, offset, size, value, _):
        def checked():
            space, addr = self._card_access(offset, size)
            if self.card is None:
                return
            if space == "attribute":
                if size != 1:
                    raise Violation("16-bit access to attribute memory")
                self.card.attr_write(addr, value)
            elif size == 1:
                self.card.io_write8(addr, value)
            else:
                self.card.data_write16(addr, value)
        self._guard(checked)

    # -- 0xE000_0000: system control space
    def _scs_read(self, uc, offset, size, _):
        addr = 0xE000_0000 + offset
        if 0xE000_E010 <= addr < 0xE000_E020:
            return self.systick.get(addr, 0)
        if addr == 0xE000_ED00:
            return 0x412F_C230  # CPUID: Cortex-M3
        return 0

    def _scs_write(self, uc, offset, size, value, _):
        addr = 0xE000_0000 + offset
        if 0xE000_E010 <= addr < 0xE000_E020:
            self.systick[addr] = value
        elif addr == 0xE000_ED0C and value >> 16 == 0x05FA and value & 4:
            self.reset_requested = True
            self.uc.emu_stop()
