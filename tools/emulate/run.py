"""End-to-end check of a firmware image on the emulated chip: boot, USB
enumeration, card start-up, SCSI over Bulk-Only Transport, error recovery,
removal.

    python tools/emulate/run.py target/thumbv7m-none-eabi/release/pccard-usb-firmware
"""

import os
import struct
import sys

from chip import (Chip, Card, Violation, pattern, field2, PIN_USB, PIN_CD, PIN_READY, PIN_RESET, PIN_POWER,
                  PIN_LED, PIN_NWAIT, PIN_FSMC_CD, AFRH, PUPDR, SECTOR)
from usb import Otg, Host, TransferError, STALLED

PASSED, FAILED, PHASE_ERROR = 0, 1, 2


def check(condition, message):
    if not condition:
        raise Violation(message)


def step(title):
    print(f"  {title}")


def expected(lba, blocks):
    return b"".join(pattern(n) for n in range(lba, lba + blocks))


def boot(elf):
    chip = Chip(elf)
    otg = Otg(chip)
    host = Host(chip, otg)
    chip.run_ms(50)
    return chip, otg, host


def test_boot(chip, otg, host):
    step("clock tree: 120 MHz system clock, 48 MHz for USB, buses and flash within limits")
    check(chip.sysclk == 120e6 and chip.usb_clk == 48e6, "clocks")
    check(chip.systick[0xE000_E010] == 7 and chip.systick[0xE000_E014] == 120_000 - 1, "SysTick is not 1 kHz")

    step("FSMC bank 4: 16-bit PC Card mode, bus cycles slow enough for PC Card I/O and ATA PIO 0")
    check(chip.fsmc[0xA0] == 0x16, "FSMC_PCR4")
    for register, space in ((0xA8, "common"), (0xAC, "attribute"), (0xB0, "I/O")):
        setup, strobe, hold, hiz = chip.bus_timing_ns(register)
        check(setup >= 70, f"{space}: address setup {setup:.0f} ns")
        check(strobe >= 290, f"{space}: strobe {strobe:.0f} ns")
        check(hold >= 30, f"{space}: hold {hold:.0f} ns")
        check(setup + strobe + hold >= 600, f"{space}: cycle {setup + strobe + hold:.0f} ns")
        check(setup + strobe - hiz >= 80, f"{space}: write data setup {setup + strobe - hiz:.0f} ns")

    step("empty socket: unpowered, bus and RESET floating, LED off")
    check(not chip.card_powered and chip.bus_floating and not chip.led, "socket state at boot")

    step("socket control pins: modes and pulls as wired")
    pull = lambda pin: {field2(chip.gpio[pin[0]][PUPDR // 4], n) for n in range(16) if pin[1] >> n & 1}
    #         pin          mode  pull   (mode: 0 input, 1 output, 2 alternate; pull: 0 none, 1 up)
    for name, pin, mode, pulls in (("CD1#/CD2#", PIN_CD, 0, {1}),
                                   ("READY", PIN_READY, 0, {0}),
                                   ("RESET", PIN_RESET, 0, {0}),
                                   ("power enable", PIN_POWER, 1, {0}),
                                   ("LED", PIN_LED, 1, {0}),
                                   ("NWAIT", PIN_NWAIT, 2, {0}),
                                   ("FSMC_CD", PIN_FSMC_CD, 2, {1})):
        check(chip.pin_mode(pin) == mode and pull(pin) == pulls, f"{name}: mode {chip.pin_mode(pin)}, pull {pull(pin)}")

    step("USB: D+/D- on alternate function 10, transceiver on, attached")
    check(chip.pin_mode(PIN_USB) == 2 and chip.gpio["A"][AFRH // 4] >> 12 & 0xFF == 0xAA, "USB pins")
    check(otg.connected, "device not attached")


def test_insertion(chip, host, card):
    step("card inserted early: the socket stays off until the host has configured the device")
    first_access = []
    original = card.attr_read
    card.attr_read = lambda addr: (first_access.append(chip.time_ms), original(addr))[1]
    chip.signals.clear()
    chip.card = card
    chip.run_ms(1000)
    check(not chip.signals and not chip.card_powered, "card powered before SET_CONFIGURATION")

    device, config, strings = host.enumerate()
    chip.run_until(lambda: chip.led, 3000, "the card to become ready")

    step("power-up sequence: debounce, Vcc, settle, reset pulse, recovery, then the first bus cycle")
    states = [state for _, state in chip.signals]
    times = [ms for ms, _ in chip.signals]
    #                 powered reset  bus
    check(states == [(True, True, False), (True, True, True), (True, False, True)],
          f"socket signal sequence: {chip.signals}")
    power_on, reset_driven, reset_released = times
    check(power_on - host.configured_at >= 100, f"power applied {power_on - host.configured_at} ms after detection")
    check(reset_driven - power_on >= 300, f"bus driven {reset_driven - power_on} ms after power")
    check(reset_released - reset_driven >= 10, f"reset pulse of {reset_released - reset_driven} ms")
    check(first_access[0] - reset_released >= 20, f"card accessed {first_access[0] - reset_released} ms after reset")

    step("card configured for contiguous I/O with its interrupt masked, then identified")
    check(card.cor == 0x41, f"COR = {card.cor:#x}")
    check(card.control & 0x02, "nIEN not set")
    check(card.commands == [0xEC], f"commands: {card.commands}")
    return device, config, strings


def test_descriptors(host, device, config, strings):
    step(f"enumerated: {strings['manufacturer']!r} / {strings['product']!r} / serial {strings['serial']}")
    vid, pid = struct.unpack_from("<HH", device, 8)
    check(len(device) == 18 and device[4] == 0 and (vid, pid) == (0x1209, 0x0001), "device descriptor")
    check(struct.unpack_from("<H", device, 2)[0] == 0x0200, "bcdUSB")
    check(config[7] & 0x40 == 0 and config[8] == 250, "bus-powered, 500 mA")
    check(bytes(config[9 + 5:9 + 8]) == b"\x08\x06\x50", "interface is not mass storage / SCSI / bulk-only")
    check(host.bulk_in and host.bulk_out, "bulk endpoints missing")
    check(strings["serial"] == "0123456789ABCDEF0F1E2D3C", "serial number is not the unique ID")
    check(host.control_in(0xA1, 0xFE, 0, 0, 1) == b"\x00", "Get Max LUN")


def test_commands(host, card):
    step("TEST UNIT READY: unit attention for the new medium, then ready")
    check(host.test_unit_ready() == FAILED and host.request_sense() == (6, 0x28, 0), "unit attention")
    check(host.test_unit_ready() == PASSED, "not ready")

    step("INQUIRY, READ CAPACITY")
    data, status, residue = host.command([0x12, 0, 0, 0, 36, 0], data_in=36)
    check(status == PASSED and data[:5] == bytes([0, 0x80, 4, 2, 31]), "INQUIRY header")
    check(data[8:36] == b"PC Card ATA Card Reader 0.1 ", f"INQUIRY strings {data[8:36]!r}")
    data, status, residue = host.command([0x12, 0, 0, 0, 255, 0], data_in=255)
    check((len(data), status, residue) == (36, PASSED, 219), "short INQUIRY")
    data, status, _ = host.command([0x25] + [0] * 9, data_in=8)
    check(status == PASSED and struct.unpack(">II", data) == (card.sectors - 1, 512), "READ CAPACITY")

    step("READ(10): 1, 16, 33 and 256 blocks")
    for lba, blocks in ((0, 1), (5, 16), (7, 33), (1000, 256)):
        data, status, residue = host.read10(lba, blocks)
        check((status, residue) == (PASSED, 0) and data == expected(lba, blocks), f"read of {blocks} at {lba}")

    step("WRITE(10): 1, 16 and 40 blocks, read back")
    for lba, blocks in ((300, 1), (310, 16), (340, 40)):
        payload = os.urandom(blocks * SECTOR)
        check(host.write10(lba, payload) == (PASSED, 0), f"write of {blocks} at {lba}")
        check(bytes(card.disk[lba * SECTOR:(lba + blocks) * SECTOR]) == payload, "card contents after write")
        check(host.read10(lba, blocks)[0] == payload, "read back")
    check(bytes(card.disk[299 * SECTOR:300 * SECTOR]) == pattern(299), "neighbouring block changed")

    step("data phase mismatches: zero-length packet, drained data, phase error and recovery")
    data, status, residue = host.command([0x00] * 6, data_in=512)
    check((data, status, residue) == (b"", PASSED, 512), "Hi > Dn")
    data, status, residue = host.command(Host.rw10(0x28, 8, 1), data_in=2048)
    check((data, status, residue) == (expected(8, 1), PASSED, 1536), "Hi > Di")
    _, status, residue = host.command([0x15, 0x10, 0, 0, 12, 0], data_out=bytes(12))
    check((status, residue) == (FAILED, 12) and host.request_sense() == (5, 0x20, 0), "Ho > Dn")
    check(host.command(Host.rw10(0x28, 8, 1))[1] == PHASE_ERROR, "Hn < Di")
    host.reset_recovery()
    check(host.test_unit_ready() == PASSED, "after phase error recovery")
    check(host.dropped_in == 0, "packets were lost to a data toggle mismatch")


def test_reset_recovery(host, otg, card):
    step("invalid CBW: both pipes stall, and stay stalled across Clear Feature")
    step("reset recovery: Mass Storage Reset, Clear Feature on both pipes, toggles back at DATA0")
    # Twice, with one command in between: each command moves an odd number of
    # packets on both pipes, so the two rounds meet both data toggle states.
    toggles_seen = set()
    for _ in range(2):
        check(host.test_unit_ready() == PASSED, "before the invalid CBW")
        host.send(b"this is no command block wrapper")
        toggles_seen.add((otg.ep_in[host.bulk_in].toggle, otg.ep_out[host.bulk_out].toggle))
        for _ in range(3):
            host.chip.run_ms(1)
            check(otg.in_(host.bulk_in)[0] == STALLED and otg.out(host.bulk_out, b"", 0) == STALLED, "not stalled")
            host.clear_halt(0x80 | host.bulk_in)
            host.clear_halt(host.bulk_out)

        host.reset_recovery()
        for _ in range(3):
            check(host.test_unit_ready() == PASSED, "after reset recovery")
        data, status, _ = host.read10(77, 3)
        check(status == PASSED and data == expected(77, 3), "read after reset recovery")
        check(host.dropped_in == 0, "packets were lost to a data toggle mismatch")
    check(len({t[0] for t in toggles_seen}) == 2 and len({t[1] for t in toggles_seen}) == 2,
          f"the scenario did not exercise both toggle states: {toggles_seen}")

    step("Mass Storage Reset in mid-transfer: the packet already queued must not reach the host")
    host.send_cbw(Host.rw10(0x28, 100, 64), 64 * 512)
    host.receive(64 * 5)                    # stop after an odd number of packets
    host.chip.run_ms(2)
    check(otg.ep_in[host.bulk_in].enabled, "expected a packet to be waiting in the FIFO")
    host.reset_recovery()
    check(not otg.ep_in[host.bulk_in].fifo, "transmit FIFO still holds the abandoned packet")
    check(host.test_unit_ready() == PASSED, "after reset in mid-transfer")
    data, status, _ = host.read10(100, 4)
    check(status == PASSED and data == expected(100, 4), "read after reset in mid-transfer")

    payload = os.urandom(64 * SECTOR)
    host.send_cbw(Host.rw10(0x2A, 500, 64), len(payload), data_in=False)
    host.send(payload[:20 * SECTOR + 64])
    host.reset_recovery()
    check(host.test_unit_ready() == PASSED, "after reset in mid-write")
    check(host.dropped_in == 0, "packets were lost to a data toggle mismatch")

    step("configuration selected again in mid-transfer: transport restarts, toggles back at DATA0")
    toggles_seen = set()
    for round in range(2):
        # One command more in the second round, to meet the other toggle state.
        for _ in range(1 + round):
            check(host.test_unit_ready() == PASSED, "before re-selecting the configuration")
        host.send_cbw(Host.rw10(0x28, 100, 64), 64 * 512)
        host.receive(64 * 5)
        host.chip.run_ms(2)
        toggles_seen.add((otg.ep_in[host.bulk_in].toggle, otg.ep_out[host.bulk_out].toggle))
        host.set_configuration(1)
        check(not otg.ep_in[host.bulk_in].fifo, "transmit FIFO still holds the abandoned packet")
        for _ in range(2):
            check(host.test_unit_ready() == PASSED, "after re-selecting the configuration")
        data, status, _ = host.read10(200, 3)
        check(status == PASSED and data == expected(200, 3), "read after re-selecting the configuration")
        check(host.dropped_in == 0, "packets were lost to a data toggle mismatch")
    check(len({t[0] for t in toggles_seen}) == 2 and len({t[1] for t in toggles_seen}) == 2,
          f"the scenario did not exercise both toggle states: {toggles_seen}")

    step("bus reset in mid-transfer, at every point of the main loop: the device enumerates again and carries on")
    # What the firmware has to clean up depends on where it is when the reset
    # arrives: before it has seen that the host took the last packet, or after
    # it has queued the next. Sweep the reset across the loop to meet both.
    endpoint = otg.ep_in[host.bulk_in]
    queued_during_reset = 0
    for phase in range(0, 1500, 37):
        host.send_cbw(Host.rw10(0x28, 100, 64), 64 * 512)
        host.receive(64 * 3)
        host.chip.run_until(lambda: endpoint.enabled and len(endpoint.fifo) >= 64, 20, "the next packet")
        host.chip.step(phase)
        otg.in_(host.bulk_in)               # the host's last IN before it resets the port
        otg.bus_reset_begin()
        host.chip.run_ms(10)
        queued_during_reset += endpoint.enabled
        host.enumerate()
        check(not endpoint.enabled, "IN endpoint left enabled with nothing to send")
        check(host.test_unit_ready() == PASSED, f"after a bus reset at loop phase {phase}")
        data, status, _ = host.read10(2000, 2)
        check(status == PASSED and data == expected(2000, 2), "read after the bus reset")
        check(host.dropped_in == 0, "packets were lost to a data toggle mismatch")
    check(queued_during_reset, "the sweep never caught the firmware queueing a packet during a reset")


def test_removal(chip, host, card):
    step("card pulled: socket powered down and floated at once, host told there is no medium")
    chip.card = None
    chip.run_ms(2)
    check(not chip.card_powered and chip.bus_floating and not chip.led, "socket still live after removal")
    check(host.test_unit_ready() == FAILED and host.request_sense() == (2, 0x3A, 0), "medium not present")

    step("another card: started, announced, usable")
    other = Card(8192)
    chip.card = other
    chip.run_until(lambda: chip.led, 3000, "the second card to become ready")
    check(host.test_unit_ready() == FAILED and host.request_sense() == (6, 0x28, 0), "unit attention")
    data, status, _ = host.command([0x25] + [0] * 9, data_in=8)
    check(struct.unpack(">II", data) == (8191, 512), "capacity of the second card")

    step("eject: cache flushed, drive parked, socket powered down")
    check(host.command([0x1B, 0, 0, 0, 0x02, 0])[1] == PASSED, "START STOP UNIT (eject)")
    check(other.commands[-2:] == [0xE7, 0xE0], f"commands before power-down: {other.commands}")
    check(not chip.card_powered and chip.bus_floating, "socket still live after eject")
    check(host.test_unit_ready() == FAILED and host.request_sense() == (2, 0x3A, 0), "medium not present")


def main(elf):
    print(f"firmware image: {elf}")
    chip, otg, host = boot(elf)
    card = Card(4096)
    print("boot")
    test_boot(chip, otg, host)
    print("card insertion and USB enumeration")
    descriptors = test_insertion(chip, host, card)
    print("USB descriptors")
    test_descriptors(host, *descriptors)
    print("SCSI over Bulk-Only Transport")
    test_commands(host, card)
    print("error recovery")
    test_reset_recovery(host, otg, card)
    print("removal, swap, eject")
    test_removal(chip, host, card)
    print(f"all checks passed ({chip.time_ms} ms of simulated time)")


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except (Violation, TransferError) as failure:
        print(f"FAILED: {type(failure).__name__}: {failure}")
        raise SystemExit(1)
