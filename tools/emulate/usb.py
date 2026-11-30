"""A device-mode model of the OTG_FS core (Synopsys DWC2 as found in the
STM32F2/F4), and a USB host that talks to it packet by packet.

Modelled: the receive status queue and FIFO, per-endpoint transmit FIFOs,
endpoint enable/disable/NAK/STALL, FIFO flushes, data toggles on bulk
endpoints, reset and enumeration interrupts. Not modelled: timing, suspend,
host mode, isochronous and interrupt transfers.
"""

import struct

from chip import Violation

BASE = 0x5000_0000

GINT_RXFLVL = 1 << 4
GINT_USBSUSP = 1 << 11
GINT_USBRST = 1 << 12
GINT_ENUMDNE = 1 << 13
GINT_IEPINT = 1 << 18
GINT_WKUPINT = 1 << 31
STICKY = GINT_USBSUSP | GINT_USBRST | GINT_ENUMDNE | GINT_WKUPINT

EPENA = 1 << 31
EPDIS = 1 << 30
SD0PID = 1 << 28
SNAK = 1 << 27
CNAK = 1 << 26
STALL = 1 << 21
NAKSTS = 1 << 17
DPID = 1 << 16
CONFIG_BITS = 0x03CC_87FF | 1 << 15    # TXFNUM, EPTYP, USBAEP, MPSIZ

XFRC = 1 << 0
EPDISD = 1 << 1

PKT_OUT_DATA = 0x2
PKT_OUT_DONE = 0x3
PKT_SETUP_DONE = 0x4
PKT_SETUP_DATA = 0x6

ACK, NAK, STALLED = "ACK", "NAK", "STALL"


class Endpoint:
    def __init__(self):
        self.config = 0
        self.enabled = False
        self.nak = True
        self.stall = False
        self.toggle = 0
        self.interrupts = 0
        self.size = 0
        self.fifo = bytearray()

    def control(self):
        return (self.config | self.enabled * EPENA | self.stall * STALL | self.nak * NAKSTS
                | self.toggle * DPID)

    def write_control(self, value, is_in, control_endpoint):
        self.config = value & CONFIG_BITS
        if value & SD0PID:
            self.toggle = 0
        if value & SNAK:
            self.nak = True
        if value & CNAK:
            self.nak = False
        if not control_endpoint:
            self.stall = bool(value & STALL)
        elif value & STALL:
            self.stall = True      # only a SETUP clears it
        if value & EPDIS and self.enabled:
            self.enabled = False
            self.interrupts |= EPDISD
        elif value & EPENA:
            self.enabled = True


class Otg:
    def __init__(self, chip):
        self.chip = chip
        chip.uc.mmio_map(BASE, 0x4_0000, self._read, None, self._write, None)
        self.regs = {}
        self.sticky = 0
        self.rx_queue = []                 # (endpoint, status, data)
        self.rx_fifo = bytearray()         # data of the entry popped last
        self.ep_in = [Endpoint() for _ in range(4)]
        self.ep_out = [Endpoint() for _ in range(4)]

    # -- what the bus does to the core

    @property
    def connected(self):
        """Pull-up on D+: soft-disconnect released, transceiver powered."""
        return (self.clocked and not self.regs.get(0x804, 2) & 2
                and self.regs.get(0x038, 0) & 1 << 16 != 0)

    @property
    def clocked(self):
        return self.chip.rcc.get(0x34, 0) >> 7 & 1 == 1

    @property
    def address(self):
        return self.regs.get(0x800, 0) >> 4 & 0x7F

    def bus_reset_begin(self):
        """The host starts driving reset on the bus."""
        for ep in self.ep_in + self.ep_out:
            ep.nak = True
            ep.stall = False
        self.sticky |= GINT_USBRST

    def bus_reset_end(self):
        """Reset is over and the speed is settled."""
        self.sticky |= GINT_ENUMDNE

    def setup(self, packet):
        assert len(packet) == 8
        for ep in (self.ep_in[0], self.ep_out[0]):
            ep.stall = False
            ep.nak = True
        self.rx_queue.append((0, PKT_SETUP_DATA, bytes(packet)))
        self.rx_queue.append((0, PKT_SETUP_DONE, b""))

    def out(self, number, data, toggle):
        """An OUT transaction. Returns the handshake."""
        ep = self.ep_out[number]
        if ep.stall:
            return STALLED
        if not ep.enabled or ep.nak:
            return NAK
        if number and toggle != ep.toggle:
            return ACK                     # taken for a retransmission: acknowledged, dropped
        ep.toggle ^= 1
        ep.enabled = False
        ep.nak = True
        self.rx_queue.append((number, PKT_OUT_DATA, bytes(data)))
        self.rx_queue.append((number, PKT_OUT_DONE, b""))
        return ACK

    def in_(self, number):
        """An IN transaction. Returns (handshake, data, toggle)."""
        ep = self.ep_in[number]
        if ep.stall:
            return STALLED, None, None
        size = ep.size & 0x7FFFF
        if not ep.enabled or ep.nak or len(ep.fifo) < size:
            return NAK, None, None
        data = bytes(ep.fifo[:size])
        del ep.fifo[:(size + 3) & ~3]
        toggle = ep.toggle
        ep.toggle ^= 1
        ep.enabled = False
        ep.interrupts |= XFRC
        return ACK, data, toggle

    # -- register access by the firmware

    def _read(self, uc, offset, size, _):
        return self.chip._guard(self._read_checked, offset, size)

    def _write(self, uc, offset, size, value, _):
        self.chip._guard(self._write_checked, offset, size, value)

    def _check(self, offset, size):
        if not self.clocked:
            raise Violation(f"OTG_FS register {offset:#x} accessed before its clock was enabled")
        if size != 4:
            raise Violation(f"{size}-byte access to OTG_FS register {offset:#x}")

    def _endpoint(self, offset):
        """(endpoint object, number, register within the endpoint, is IN), or None."""
        for base, endpoints, is_in in ((0x900, self.ep_in, True), (0xB00, self.ep_out, False)):
            if base <= offset < base + 0x20 * 4:
                number = (offset - base) // 0x20
                return endpoints[number], number, (offset - base) % 0x20, is_in
        return None

    def _read_checked(self, offset, size):
        self._check(offset, size)
        if offset >= 0x1000:
            if len(self.rx_fifo) < 4:
                raise Violation("read from an empty receive FIFO")
            word = struct.unpack("<I", self.rx_fifo[:4])[0]
            del self.rx_fifo[:4]
            return word
        if offset == 0x010:
            return 1 << 31                 # AHB idle; resets and flushes complete at once
        if offset == 0x014:
            value = self.sticky
            if self.rx_queue:
                value |= GINT_RXFLVL
            if any(ep.interrupts & XFRC for ep in self.ep_in):
                value |= GINT_IEPINT
            return value
        if offset in (0x01C, 0x020):
            if not self.rx_queue:
                raise Violation("receive status read with nothing received")
            number, status, data = self.rx_queue[0]
            if offset == 0x020:
                self.rx_queue.pop(0)
                self.rx_fifo = bytearray(data + bytes(-len(data) % 4))
            return number | len(data) << 4 | status << 17
        if offset == 0x03C:
            return 0x0000_1100             # core ID of the F2
        if offset == 0x808:
            return 0b11 << 1               # enumerated at full speed
        endpoint = self._endpoint(offset)
        if endpoint:
            ep, number, reg, is_in = endpoint
            if reg == 0x00:
                return ep.control()
            if reg == 0x08:
                return ep.interrupts
            if reg == 0x10:
                return ep.size
            if reg == 0x18 and is_in:
                depth = self.regs.get(0x028 if number == 0 else 0x100 + 4 * number, 0) >> 16
                return max(depth - len(ep.fifo) // 4, 0)
            raise Violation(f"read of unmodelled endpoint register {offset:#x}")
        return self.regs.get(offset, 0)

    def _write_checked(self, offset, size, value):
        self._check(offset, size)
        if offset >= 0x1000:
            number = (offset - 0x1000) // 0x1000
            ep = self.ep_in[number]
            if not ep.enabled:
                raise Violation(f"data written to the FIFO of IN endpoint {number}, which is not enabled")
            ep.fifo += struct.pack("<I", value)
            return
        if offset == 0x010:
            if value & 1 << 4:
                self.rx_queue.clear()
                self.rx_fifo.clear()
            if value & 1 << 5:
                number = value >> 6 & 0x1F
                for index, ep in enumerate(self.ep_in):
                    if number in (index, 0x10):
                        # Flushing all FIFOs is how the driver starts over after a bus reset.
                        if ep.enabled and index and number != 0x10:
                            raise Violation(f"FIFO of IN endpoint {index} flushed while it is enabled")
                        ep.fifo.clear()
            return
        if offset == 0x014:
            self.sticky &= ~value
            return
        endpoint = self._endpoint(offset)
        if endpoint:
            ep, number, reg, is_in = endpoint
            if reg == 0x00:
                ep.write_control(value, is_in, number == 0)
            elif reg == 0x08:
                ep.interrupts &= ~value
            elif reg == 0x10:
                ep.size = value
            else:
                raise Violation(f"write of unmodelled endpoint register {offset:#x}")
            return
        self.regs[offset] = value


class TransferError(Exception):
    pass


class Stalled(TransferError):
    pass


class TimedOut(TransferError):
    pass


class Host:
    """A USB host: control transfers, bulk pipes with data toggles, and the
    Bulk-Only Transport protocol on top."""

    EP0_SIZE = 64
    BULK_SIZE = 64
    # Milliseconds of NAKs a transfer tolerates. The firmware answers in one
    # or two; card commands block the firmware but not simulated time.
    PATIENCE_MS = 200

    def __init__(self, chip, otg):
        self.chip = chip
        self.otg = otg
        self.tag = 0x1000
        self.toggle_in = {}
        self.toggle_out = {}
        self.bulk_in = None
        self.bulk_out = None
        self.dropped_in = 0
        self.configured_at = None           # simulated time of SET_CONFIGURATION

    # -- packets

    def _in(self, endpoint):
        for _ in range(self.PATIENCE_MS):
            handshake, data, toggle = self.otg.in_(endpoint)
            if handshake == STALLED:
                raise Stalled(f"IN endpoint {endpoint}")
            if handshake == ACK:
                if endpoint == 0:
                    return data
                if toggle == self.toggle_in.get(endpoint, 0):
                    self.toggle_in[endpoint] = toggle ^ 1
                    return data
                self.dropped_in += 1        # unexpected PID: a retransmission, as far as the host knows
            self.chip.run_ms(1)
        raise TimedOut(f"IN endpoint {endpoint}")

    def _out(self, endpoint, data):
        for _ in range(self.PATIENCE_MS):
            handshake = self.otg.out(endpoint, data, self.toggle_out.get(endpoint, 0))
            if handshake == STALLED:
                raise Stalled(f"OUT endpoint {endpoint}")
            if handshake == ACK:
                if endpoint:
                    self.toggle_out[endpoint] = self.toggle_out.get(endpoint, 0) ^ 1
                self.chip.run_ms(1)
                return
            self.chip.run_ms(1)
        raise TimedOut(f"OUT endpoint {endpoint}")

    # -- control transfers

    def _setup(self, request_type, request, value, index, length):
        self.otg.setup(struct.pack("<BBHHH", request_type, request, value, index, length))
        self.chip.run_ms(1)

    def control_in(self, request_type, request, value, index, length):
        self._setup(request_type, request, value, index, length)
        data = b""
        while True:
            packet = self._in(0)
            data += packet
            if len(packet) < self.EP0_SIZE or len(data) >= length:
                break
        self._out(0, b"")
        return data

    def control_out(self, request_type, request, value, index):
        self._setup(request_type, request, value, index, 0)
        status = self._in(0)
        assert status == b"", "status stage carried data"
        self.chip.run_ms(1)

    def reset(self):
        """A bus reset as on the wire: it lasts a while, and the firmware
        keeps running meanwhile."""
        self.otg.bus_reset_begin()
        self.chip.run_ms(10)
        self.otg.bus_reset_end()
        self.toggle_in.clear()
        self.toggle_out.clear()
        self.chip.run_ms(2)

    def enumerate(self):
        """What a host does to a newly attached device. Returns its descriptors."""
        self.chip.run_until(lambda: self.otg.connected, 100, "the device to attach")
        self.reset()
        device = self.control_in(0x80, 6, 0x0100, 0, 18)
        self.control_out(0x00, 5, 9, 0)
        self.chip.run_ms(2)
        if self.otg.address != 9:
            raise Violation(f"device address is {self.otg.address} after SET_ADDRESS(9)")
        config = self.control_in(0x80, 6, 0x0200, 0, 255)
        strings = {}
        for name, index in (("manufacturer", device[14]), ("product", device[15]), ("serial", device[16])):
            raw = self.control_in(0x80, 6, 0x0300 | index, 0x0409, 255)
            strings[name] = raw[2:raw[0]].decode("utf-16-le")
        self.configured_at = self.chip.time_ms
        self.set_configuration(config[5])
        # Find the bulk endpoints of the mass storage interface.
        position = 0
        while position < len(config):
            length, kind = config[position], config[position + 1]
            if kind == 5 and config[position + 3] & 3 == 2:
                address = config[position + 2]
                if address & 0x80:
                    self.bulk_in = address & 0x0F
                else:
                    self.bulk_out = address
            position += length
        return device, config, strings

    def set_configuration(self, value):
        self.control_out(0x00, 9, value, 0)
        self.toggle_in.clear()
        self.toggle_out.clear()

    def clear_halt(self, endpoint_address):
        self.control_out(0x02, 1, 0, endpoint_address)
        number = endpoint_address & 0x0F
        if endpoint_address & 0x80:
            self.toggle_in[number] = 0
        else:
            self.toggle_out[number] = 0

    def reset_recovery(self):
        self.control_out(0x21, 0xFF, 0, 0)
        self.clear_halt(0x80 | self.bulk_in)
        self.clear_halt(self.bulk_out)

    # -- bulk transfers

    def send(self, data):
        for start in range(0, len(data), self.BULK_SIZE):
            self._out(self.bulk_out, data[start:start + self.BULK_SIZE])

    def receive(self, length):
        data = b""
        while len(data) < length:
            packet = self._in(self.bulk_in)
            data += packet
            if len(packet) < self.BULK_SIZE:
                break
        if len(data) > length:
            raise Violation("device sent more than the host asked for")
        return data

    # -- Bulk-Only Transport

    def send_cbw(self, cdb, length=0, data_in=True, lun=0):
        self.tag += 1
        cbw = struct.pack("<4sIIBBB", b"USBC", self.tag, length, 0x80 if data_in else 0, lun, len(cdb))
        self.send(cbw + bytes(cdb).ljust(16, b"\0"))

    def read_csw(self):
        raw = self.receive(13)
        if len(raw) != 13 or raw[:4] != b"USBS":
            raise Violation(f"malformed CSW: {raw.hex()}")
        _, tag, residue, status = struct.unpack("<4sIIB", raw)
        if tag != self.tag:
            raise Violation(f"CSW tag {tag:#x} does not answer CBW tag {self.tag:#x}")
        return status, residue

    def command(self, cdb, data_in=0, data_out=None):
        """Runs one command. Returns (data received, CSW status, CSW residue)."""
        if data_out is not None:
            self.send_cbw(cdb, len(data_out), data_in=False)
            self.send(data_out)
            received = b""
        else:
            self.send_cbw(cdb, data_in, data_in=True)
            received = self.receive(data_in) if data_in else b""
        status, residue = self.read_csw()
        return received, status, residue

    def request_sense(self):
        data, status, _ = self.command([0x03, 0, 0, 0, 18, 0], data_in=18)
        assert status == 0 and len(data) == 18
        return data[2] & 0x0F, data[12], data[13]

    def test_unit_ready(self):
        return self.command([0x00, 0, 0, 0, 0, 0])[1]

    @staticmethod
    def rw10(opcode, lba, blocks):
        return struct.pack(">BBIBHB", opcode, 0, lba, 0, blocks, 0)

    def read10(self, lba, blocks):
        return self.command(self.rw10(0x28, lba, blocks), data_in=blocks * 512)

    def write10(self, lba, data):
        return self.command(self.rw10(0x2A, lba, len(data) // 512), data_out=data)[1:]
