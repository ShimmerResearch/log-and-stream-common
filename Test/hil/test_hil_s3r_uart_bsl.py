#!/usr/bin/env python3
"""Unit tests for rig.s3r_uart_bsl: flashing a Shimmer3R in a dock through ST's
UART bootloader. Run:
python Test/hil/test_hil_s3r_uart_bsl.py

No hardware: the serial port is a simulated STM32 ROM bootloader (AN3155) that
checks every checksum and complement the way the real one does, and answers
only after a reset with BOOT0 high.

No pyserial needed: where it is not installed (CI) a stand-in is put in its
place.
"""

import contextlib
import io
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    import serial  # noqa: F401
except ImportError:
    _serial = types.ModuleType("serial")
    _serial.SerialException = type("SerialException", (OSError,), {})
    _serial.Serial = object
    _serial.PARITY_EVEN = "E"
    _tools = types.ModuleType("serial.tools")
    _lp = types.ModuleType("serial.tools.list_ports")
    _lp.comports = lambda: []
    _tools.list_ports = _lp
    _serial.tools = _tools
    sys.modules.update({"serial": _serial, "serial.tools": _tools, "serial.tools.list_ports": _lp})

from rig import dock, s3r_uart_bsl as bsl  # noqa: E402

ACK, NACK = bytes([bsl.ACK]), bytes([bsl.NACK])


def xor(data):
    x = 0
    for b in data:
        x ^= b
    return x


class FakeBootloader:
    """A serial port with an STM32U5's ROM bootloader behind it.

    `flash` maps address -> byte (absent = erased, 0xFF). `pid` is the product
    ID GET_ID reports. `stuck` maps address -> a value that address reads back
    whatever was written (a flash fault). `in_app` is True until a reset with
    BOOT0 high, and an application ignores the sync byte.

    A page erase clears those 8 KB pages and is recorded in `page_erases`; as on
    the real one, a page number that does not exist is ignored and still ACKed.
    `refuse` page erases are answered NACK first, erasing nothing, as when a byte
    arrives damaged. `silent_erase` never answers one. `leak` is a set of
    addresses that any page erase clears too (a fault the tool must catch).

    `late` is how many reads time out before an erase's answer arrives; each one
    moves `clock` on by the port's timeout. Setting `timeout` while the port is
    open fails the test: pyserial would reconfigure the port, and on Windows that
    garbles what is still being sent."""

    instances = []

    def __init__(self, pid=bsl.STM32U5_PID, flash=None, stuck=None, answers=True, refuse=0,
                 silent_erase=False, leak=(), late=0):
        self.refuse, self.silent_erase, self.leak = refuse, silent_erase, set(leak)
        self.late, self.waits = late, 0     # waits: reads still to time out
        self.clock = 0.0
        self.is_open = False
        self.page_erases = []       # the page list of each page erase carried out
        self.refusals = 0
        self.pid, self.flash, self.stuck, self.answers = pid, dict(flash or {}), dict(stuck or {}), answers
        self.port = self.baudrate = self.bytesize = self.parity = self.stopbits = self.timeout = None
        self._rts, self._dtr = None, None
        self.pins = []              # (rts, dtr) after each change made while open
        self.opened_with = None
        self.in_bootloader = False
        self.synced = False
        self.out = bytearray()
        self.parser = None
        self.erases = 0
        self.writes = []
        FakeBootloader.instances.append(self)

    # --- serial.Serial surface ---

    @property
    def timeout(self):
        return self._timeout

    @timeout.setter
    def timeout(self, v):
        if self.is_open:
            raise AssertionError("ser.timeout set on an open port")
        self._timeout = v

    @property
    def rts(self):
        return self._rts

    @rts.setter
    def rts(self, v):
        self._rts = v
        if self.is_open:
            self.pins.append((self._rts, self._dtr))

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, v):
        released = self._dtr and not v
        self._dtr = v
        if self.is_open:
            self.pins.append((self._rts, self._dtr))
            if released:            # NRST released: the chip starts
                self.in_bootloader = self._rts is False and self.answers
                self.synced = False
                self.out.clear()
                self.parser = None

    def open(self):
        self.opened_with = (self.port, self.baudrate, self.parity, self._rts, self._dtr)
        self.is_open = True

    def close(self):
        self.is_open = False

    def reset_input_buffer(self):
        self.out.clear()

    def read(self, n=1):
        if self.waits or not self.out:
            self.waits = max(0, self.waits - 1)
            self.clock += self.timeout
            return b""
        r, self.out[:n] = bytes(self.out[:n]), b""
        return r

    def write(self, data):
        for b in data:
            self._byte(b)

    # --- the bootloader ---

    def _byte(self, b):
        if not self.in_bootloader:
            return
        if not self.synced:
            if b == bsl.SYNC:
                self.synced = True
                self.out += ACK
            return
        if self.parser is None:
            self.parser = self._command()
            next(self.parser)
        try:
            self.parser.send(b)
        except StopIteration:
            self.parser = None

    def _take(self, n):
        got = bytearray()
        while len(got) < n:
            got.append((yield))
        return bytes(got)

    def _address(self):
        a = yield from self._take(5)
        if xor(a[:4]) != a[4]:
            self.out += NACK
            return None
        self.out += ACK
        return int.from_bytes(a[:4], "big")

    def _command(self):
        c, comp = yield from self._take(2)
        if c == bsl.SYNC:               # a second sync is not a command
            self.out += NACK
            return
        if c ^ comp != 0xFF:
            self.out += NACK
            return
        if c == bsl.GET:
            cmds = bytes([0x00, 0x01, 0x02, 0x11, 0x21, 0x31, 0x44, 0x63, 0x73, 0x82, 0x92])
            self.out += ACK + bytes([len(cmds)]) + bytes([0x31]) + cmds + ACK
        elif c == bsl.GET_ID:
            self.out += ACK + bytes([1]) + self.pid.to_bytes(2, "big") + ACK
        elif c == bsl.EXTENDED_ERASE:
            self.out += ACK
            count = yield from self._take(2)
            if count == b"\xff\xff":     # mass erase
                if (yield from self._take(1)) != b"\x00":
                    self.out += NACK
                    return
                self.waits = self.late
                self.flash.clear()
                self.erases += 1
                self.out += ACK
                return
            n = int.from_bytes(count, "big") + 1
            body = yield from self._take(2 * n)
            chk = (yield from self._take(1))[0]
            if self.silent_erase:
                return
            self.waits = self.late
            if self.refuse or chk != xor(count + body):
                self.refuse = max(0, self.refuse - 1)
                self.refusals += 1
                self.out += NACK
                return
            pages = [int.from_bytes(body[i:i + 2], "big") for i in range(0, 2 * n, 2)]
            self.page_erases.append(pages)
            gone = {bsl.FLASH_START + p * bsl.PAGE for p in pages if p < 512}
            self.flash = {a: v for a, v in self.flash.items()
                          if a - a % bsl.PAGE not in gone and a not in self.leak}
            self.out += ACK
        elif c == bsl.WRITE_MEMORY:
            self.out += ACK
            addr = yield from self._address()
            if addr is None:
                return
            n = (yield from self._take(1))[0] + 1
            data = yield from self._take(n)
            chk = (yield from self._take(1))[0]
            if chk != xor(bytes([n - 1]) + data) or addr % bsl.QUAD_WORD or n % bsl.QUAD_WORD:
                self.out += NACK
                return
            for i, v in enumerate(data):
                self.flash[addr + i] = self.stuck.get(addr + i, v)
            self.writes.append((addr, n))
            self.out += ACK
        elif c == bsl.READ_MEMORY:
            self.out += ACK
            addr = yield from self._address()
            if addr is None:
                return
            n1, ncomp = yield from self._take(2)
            if n1 ^ ncomp != 0xFF:
                self.out += NACK
                return
            self.out += ACK + bytes(self.flash.get(addr + i, 0xFF) for i in range(n1 + 1))
        else:
            self.out += NACK


def hex_record(rtype, addr, payload):
    body = bytes([len(payload)]) + addr.to_bytes(2, "big") + bytes([rtype]) + payload
    return ":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper()


def hex_image(segs, upper=0x0800):
    """An Intel HEX text of [(address, data)], all within one 64 KB page of `upper`."""
    lines = [hex_record(4, 0, upper.to_bytes(2, "big"))]
    for addr, data in segs:
        for off in range(0, len(data), 16):
            lines.append(hex_record(0, (addr + off) & 0xFFFF, data[off:off + 16]))
    lines.append(hex_record(5, 0, (0x08000000 | 0x1C1).to_bytes(4, "big")))
    lines.append(hex_record(1, 0, b""))
    return "\n".join(lines) + "\n"


@contextlib.contextmanager
def fake_port(**kw):
    FakeBootloader.instances.clear()
    made = []

    def factory(*a, **k):
        f = FakeBootloader(**kw)
        made.append(f)
        return f
    with mock.patch.object(bsl.serial, "Serial", factory), mock.patch.object(bsl.time, "sleep", lambda s: None), \
            mock.patch.object(bsl.time, "monotonic", lambda: sum(f.clock for f in made)):
        yield made


class TmpImage:
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def image(self, segs, upper=0x0800):
        p = Path(self.tmp.name) / "fw.hex"
        p.write_text(hex_image(segs, upper), encoding="ascii")
        return p


class ReadIntelHex(TmpImage, unittest.TestCase):
    def test_runs_and_extended_address(self):
        p = self.image([(0x0000, bytes(range(40))), (0x0100, b"\xaa" * 5)])
        self.assertEqual(bsl.read_intel_hex(p),
                         [(0x08000000, bytes(range(40))), (0x08000100, b"\xaa" * 5)])

    def test_bad_checksum_refused(self):
        p = self.image([(0, b"\x01\x02\x03\x04")])
        lines = p.read_text(encoding="ascii").splitlines()
        lines[1] = lines[1][:-2] + "00"
        p.write_text("\n".join(lines), encoding="ascii")
        with self.assertRaises(bsl.BslError):
            bsl.read_intel_hex(p)

    def test_no_data_refused(self):
        p = Path(self.tmp.name) / "empty.hex"
        p.write_text(hex_record(1, 0, b"") + "\n", encoding="ascii")
        with self.assertRaises(bsl.BslError):
            bsl.read_intel_hex(p)


class Blocks(unittest.TestCase):
    def test_widened_to_quad_words_and_cut_on_block_boundaries(self):
        out = bsl.blocks([(0x08000004, b"\x11" * 3), (0x080000F8, b"\x22" * 0x20)])
        # 0x08000000-0x08000010 widened; 0x080000F0-0x08000120 widened, then cut at 0x08000100.
        self.assertEqual([(a, len(d)) for a, d in out],
                         [(0x08000000, 16), (0x080000F0, 16), (0x08000100, 0x20)])
        self.assertEqual(out[0][1], b"\xff" * 4 + b"\x11" * 3 + b"\xff" * 9)
        self.assertEqual(out[1][1], b"\xff" * 8 + b"\x22" * 8)

    def test_runs_in_one_quad_word_merged(self):
        out = bsl.blocks([(0x08000000, b"\x01\x02"), (0x08000008, b"\x03")])
        self.assertEqual(out, [(0x08000000, b"\x01\x02" + b"\xff" * 6 + b"\x03" + b"\xff" * 7)])

    def test_every_write_aligned_and_at_most_a_block(self):
        out = bsl.blocks([(0x08000000, bytes(1000)), (0x08010007, bytes(700))])
        for a, d in out:
            self.assertEqual(a % bsl.QUAD_WORD, 0)
            self.assertEqual(len(d) % bsl.QUAD_WORD, 0)
            self.assertLessEqual(len(d), bsl.BLOCK)
            self.assertEqual(a // bsl.BLOCK, (a + len(d) - 1) // bsl.BLOCK)


# What a unit in use holds: configuration, calibration, the last byte of the area.
SETTINGS = {bsl.SETTINGS_START: 0x80, bsl.SETTINGS_START + 0x200: 0x15, 0x083FFFFF: 0x5A}


class PagesToErase(unittest.TestCase):
    def test_every_page_below_the_settings_and_none_of_theirs(self):
        # hal_Infomem.h: 32 KB at 0x083F8000 of 4 MB, in 8 KB pages: 508-511.
        self.assertEqual(list(bsl.pages_to_erase()), list(range(508)))
        self.assertEqual(bsl.SETTINGS_START + bsl.SETTINGS_SIZE, bsl.FLASH_END)


class ErasePages(unittest.TestCase):
    @contextlib.contextmanager
    def bootloader(self, **kw):
        with fake_port(**kw) as made, bsl.Bsl("COM4") as b:
            b.invoke()
            yield b, made[0]

    def test_every_page_asked_for_once_in_small_groups(self):
        with self.bootloader() as (b, f):
            self.assertEqual(b.erase_pages(range(20), log=lambda s: None), 0)
        self.assertEqual([n for group in f.page_erases for n in group], list(range(20)))
        self.assertLessEqual(max(map(len, f.page_erases)), bsl.PAGES_PER_ERASE)

    def test_only_those_pages_erased(self):
        flash = {bsl.FLASH_START + n * bsl.PAGE + o: 0x11 for n in range(4) for o in (0, bsl.PAGE - 1)}
        with self.bootloader(flash=flash) as (b, f):
            b.erase_pages([1, 2], log=lambda s: None)
        self.assertEqual(sorted({(a - bsl.FLASH_START) // bsl.PAGE for a in f.flash}), [0, 3])

    def test_a_refused_erase_is_sent_again(self):
        said = []
        with self.bootloader(refuse=bsl.ERASE_TRIES - 1) as (b, f):
            self.assertEqual(b.erase_pages(range(10), said.append), bsl.ERASE_TRIES - 1)
        self.assertEqual([n for group in f.page_erases for n in group], list(range(10)))
        self.assertEqual(len(said), bsl.ERASE_TRIES - 1)
        self.assertIn("erase of pages 0-7: refused", said[0])

    def test_an_erase_that_stays_refused_fails_after_the_limit(self):
        with self.bootloader(refuse=1000) as (b, f):
            with self.assertRaisesRegex(bsl.BslError, f"pages 0-7 refused {bsl.ERASE_TRIES} times"):
                b.erase_pages(range(10), log=lambda s: None)
        self.assertEqual(f.refusals, bsl.ERASE_TRIES)
        self.assertEqual(f.page_erases, [])

    def test_no_answer_is_not_sent_again(self):
        # The bootloader may be waiting for the rest of the command.
        said = []
        with self.bootloader(silent_erase=True) as (b, f):
            with self.assertRaisesRegex(bsl.BslError, "erase of pages 0-7: no answer"):
                b.erase_pages(range(10), said.append)
        self.assertEqual(said, [])
        self.assertEqual(f.clock, 6.0)      # PAGE_ERASE_TIMEOUT_S, in the port's reads of 2 s

    def test_a_slow_answer_is_waited_for_without_touching_the_ports_timeout(self):
        with self.bootloader(late=2) as (b, f):
            self.assertEqual(b.erase_pages(range(8), log=lambda s: None), 0)
        self.assertEqual((f.page_erases, f.clock), ([list(range(8))], 4.0))
        with self.bootloader(late=20) as (b, f):
            b.mass_erase()
        self.assertEqual((f.erases, f.clock), (1, 40.0))

    def test_a_settings_page_is_refused_before_anything_is_erased(self):
        for page in (508, 511, 512, -1):
            with self.bootloader(flash=SETTINGS) as (b, f):
                with self.assertRaisesRegex(bsl.BslError, f"refusing to erase page {page}"):
                    b.erase_pages([0, page], log=lambda s: None)
            self.assertEqual(f.page_erases, [])
            self.assertEqual(f.flash, SETTINGS)


class Program(TmpImage, unittest.TestCase):
    SEGS = [(0x0000, bytes((i * 7) & 0xFF for i in range(1000))), (0x2000, b"\x5a" * 33)]

    def test_writes_and_verifies_the_image_and_keeps_the_settings(self):
        p = self.image(self.SEGS)
        # An older, longer image: code past the new one's end, and just below the settings.
        old = {0x08000010: 0x00, 0x08100000: 0x00, bsl.SETTINGS_START - 1: 0x00}
        with fake_port(flash={**SETTINGS, **old}) as made:
            r = bsl.program("COM4", p, log=lambda s: None)
        f = made[0]
        self.assertEqual(f.erases, 0)
        self.assertEqual({a: v for a, v in f.flash.items() if a >= bsl.SETTINGS_START}, SETTINGS)
        self.assertNotIn(0x08100000, f.flash)
        self.assertNotIn(bsl.SETTINGS_START - 1, f.flash)
        for addr, data in bsl.read_intel_hex(p):
            self.assertEqual(bytes(f.flash.get(addr + i, 0xFF) for i in range(len(data))), data)
        self.assertEqual(r["bytes"], 1033)
        self.assertEqual(r["pid"], "0x481")
        self.assertEqual(r["bsl_version"], "3.1")
        self.assertEqual((r["mass_erase"], r["erase_refused"]), (False, 0))

    def test_flashes_through_a_refused_erase(self):
        p = self.image(self.SEGS)
        with fake_port(flash=SETTINGS, refuse=2) as made:
            r = bsl.program("COM4", p, log=lambda s: None)
        self.assertEqual(r["erase_refused"], 2)
        self.assertEqual({a: v for a, v in made[0].flash.items() if a >= bsl.SETTINGS_START}, SETTINGS)

    def test_settings_changed_by_the_erase_stops_it_and_saves_them(self):
        with fake_port(flash=SETTINGS, leak={bsl.SETTINGS_START + 0x200}) as made:
            with self.assertRaisesRegex(bsl.BslError, "changed the settings area, first at 0x083f8200") as e:
                bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)
        self.assertEqual(made[0].writes, [])
        self.assertNotEqual(made[0].pins[-1][0], True)      # left in the bootloader
        saved = Path(str(e.exception).rsplit(" is in ", 1)[1])
        self.addCleanup(saved.unlink)
        held = saved.read_bytes()
        self.assertEqual(len(held), bsl.SETTINGS_SIZE)
        self.assertEqual((held[0], held[0x200], held[-1]), (0x80, 0x15, 0x5A))

    def test_mass_erase_only_when_asked_for(self):
        said = []
        with fake_port(flash=SETTINGS) as made:
            r = bsl.program("COM4", self.image(self.SEGS), log=said.append, mass_erase=True)
        f = made[0]
        self.assertEqual((f.erases, f.page_erases, r["mass_erase"]), (1, [], True))
        self.assertFalse(set(SETTINGS) & set(f.flash))
        self.assertTrue(any("loses its configuration and calibration" in s for s in said))

    def test_image_reaching_the_settings_refused_before_the_port_opens(self):
        p = self.image([(0x7FF0, b"\x00" * 32)], upper=0x083F)
        with fake_port() as made:
            with self.assertRaisesRegex(bsl.BslError, "reaches the settings area"):
                bsl.program("COM4", p, log=lambda s: None)
        self.assertEqual(made, [])

    def test_unknown_chip_gets_no_page_erase(self):
        with fake_port(pid=0x450, flash={0x08000000: 0x12}) as made:
            with self.assertRaisesRegex(bsl.BslError, "page layout is not known"):
                bsl.program("COM4", self.image(self.SEGS), expect_pid=None, log=lambda s: None)
        self.assertEqual((made[0].page_erases, made[0].flash), ([], {0x08000000: 0x12}))

    def test_port_opened_8e1_with_boot0_low_and_reset_released(self):
        with fake_port() as made:
            bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)
        self.assertEqual(made[0].opened_with, ("COM4", 115200, bsl.serial.PARITY_EVEN, True, False))

    def test_enters_with_boot0_high_and_leaves_with_it_low(self):
        with fake_port() as made:
            bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)
        pins = made[0].pins
        # Entry: BOOT0 high (RTS False), NRST pulsed (DTR True then False).
        self.assertEqual(pins[:3], [(False, False), (False, True), (False, False)])
        # Exit: BOOT0 low (RTS True), then NRST pulsed: the application starts.
        self.assertEqual(pins[-3:], [(True, False), (True, True), (True, False)])

    def test_other_chip_refused_before_erasing(self):
        with fake_port(pid=0x450, flash={0x08000000: 0x12}) as made:
            with self.assertRaisesRegex(bsl.BslError, "product ID 0x450"):
                bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)
        self.assertEqual((made[0].erases, made[0].page_erases), (0, []))
        self.assertEqual(made[0].flash, {0x08000000: 0x12})

    def test_no_bootloader_says_so(self):
        with fake_port(answers=False):
            with self.assertRaisesRegex(bsl.BslError, "not in ST's bootloader"):
                bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)

    def test_verify_catches_a_byte_that_did_not_take(self):
        with fake_port(stuck={0x08000105: 0x00}) as made:
            with self.assertRaisesRegex(bsl.BslError, "verify failed at 0x08000105"):
                bsl.program("COM4", self.image(self.SEGS), log=lambda s: None)
        # Left in the bootloader, not reset into a bad image.
        self.assertNotEqual(made[0].pins[-1][0], True)

    def test_image_outside_flash_refused_before_the_port_opens(self):
        with fake_port() as made:
            with self.assertRaisesRegex(bsl.BslError, "outside internal flash"):
                bsl.program("COM4", self.image([(0, b"\x00" * 16)], upper=0x0FF0), log=lambda s: None)
        self.assertEqual(made, [])


class FakeDock:
    def __init__(self, text):
        self.text = text

    def version(self):
        return types.SimpleNamespace(text=self.text)


def dock_reporting(text, seen):
    @contextlib.contextmanager
    def open_when_ready(port, attempts=10, delay_s=0.5):
        seen.append(port)
        yield FakeDock(text)
    return open_when_ready


class FlashDock(TmpImage, unittest.TestCase):
    def test_confirms_the_version_on_the_uart(self):
        seen = []
        with fake_port(), mock.patch.object(dock, "open_when_ready", dock_reporting("1.01.030", seen)):
            r = bsl.flash_dock("COM4", "COM5", self.image(Program.SEGS), "v1.01.030", log=lambda s: None)
        self.assertEqual(seen, ["COM5"])
        self.assertEqual(r["after"], "1.01.030")

    def test_wrong_version_afterwards_raises(self):
        with fake_port(), mock.patch.object(dock, "open_when_ready", dock_reporting("1.01.029", [])):
            with self.assertRaisesRegex(bsl.BslError, "reports v1.01.029, expected v1.01.030"):
                bsl.flash_dock("COM4", "COM5", self.image(Program.SEGS), "1.01.030", log=lambda s: None)


class FakeBase6:
    bsl_port, uart_port = "COM13", "COM14"

    def __init__(self):
        self.calls = []

    def select(self, slot):
        self.calls.append(("select", slot))

    def shimmer_bsl_lines(self, on):
        self.calls.append(("lines", on))


class FlashBase6Slot(TmpImage, unittest.TestCase):
    def test_selects_unmasks_and_masks_again(self):
        b6 = FakeBase6()
        with fake_port() as made, mock.patch.object(dock, "open_when_ready", dock_reporting("1.01.030", [])):
            bsl.flash_base6_slot(b6, 4, self.image(Program.SEGS), log=lambda s: None)
        self.assertEqual(b6.calls, [("select", 4), ("lines", True), ("lines", False)])
        self.assertEqual(made[0].opened_with[0], "COM13")

    def test_lines_masked_again_after_a_failure(self):
        b6 = FakeBase6()
        with fake_port(answers=False):
            with self.assertRaises(bsl.BslError):
                bsl.flash_base6_slot(b6, 2, self.image(Program.SEGS), log=lambda s: None)
        self.assertEqual(b6.calls[-1], ("lines", False))


class CommandLine(TmpImage, unittest.TestCase):
    def run_main(self, *extra):
        with fake_port(flash=SETTINGS) as made, \
                mock.patch.object(dock, "open_when_ready", dock_reporting("1.01.030", [])), \
                mock.patch.object(bsl, "single_dock_ports", lambda serial: ("COM4", "COM5")), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(bsl.main(["--dock", "FT1", *extra, str(self.image(Program.SEGS))]), 0)
        return made[0]

    def test_keeps_the_settings_unless_told_to_mass_erase(self):
        f = self.run_main()
        self.assertEqual((f.erases, set(SETTINGS) <= set(f.flash)), (0, True))
        f = self.run_main("--mass-erase")
        self.assertEqual((f.erases, set(SETTINGS) & set(f.flash)), (1, set()))


if __name__ == "__main__":
    unittest.main()
