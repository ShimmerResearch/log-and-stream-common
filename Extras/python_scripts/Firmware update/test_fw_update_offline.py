#!/usr/bin/env python3
"""Unit tests for Shimmer_common/shimmer_fw_update.py, the firmware update
client and test-image factory (DEV-699, docs/SHIMMER3R_FIRMWARE_UPDATE.md).
Run: python "Extras/python_scripts/Firmware update/test_fw_update_offline.py"
(no hardware). make -C Test/host test runs it too.

What is checked here, without a unit:
  - the image header and CRC rule (section 3), on a synthetic image built here;
  - reading the image a host sends out of a release hex, for both layouts:
    copy-install's app slot, and A/B's slot the unit is not running from;
  - the test images: each fails in the one way it is meant to and stays valid
    in every other, and the two code stubs are what an assembler produces;
  - the capability and status replies, and the command payloads;
  - sending an image against a simulated unit: Start while BUSY, resuming from
    the unit's offset, stopping part-way, and every refusal raising;
  - the dock protocol frames: building one, and reading replies back, good and bad.

No pyserial needed: the module imports it only when a port is opened, and
where it is not installed (CI) a stand-in is put in its place first.
"""

import struct
import sys
import tempfile
import types
import unittest
import zlib
from pathlib import Path
from unittest import mock

# Extras/python_scripts, so that "from Shimmer_common import ..." resolves
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import serial  # noqa: F401
    from serial.tools import list_ports  # noqa: F401
except ImportError:
    _serial = types.ModuleType("serial")
    _tools = types.ModuleType("serial.tools")
    _lp = types.ModuleType("serial.tools.list_ports")
    _lp.comports = lambda: []
    _tools.list_ports = _lp
    _serial.tools = _tools
    _serial.Serial = object
    _serial.SerialException = type("SerialException", (OSError,), {})
    sys.modules.update({"serial": _serial, "serial.tools": _tools, "serial.tools.list_ports": _lp})

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402

LINK = fwu.APP_ADDR
SP = 0x20010000


def make_image(link=LINK, length=0x600, version=(1, 1, 30), product=fwu.PRODUCT_SHIMMER3R, body=0x5A):
    """A small stamped image: vector table, header at 0x400, filler after."""
    buf = bytearray([body]) * length
    struct.pack_into("<II", buf, 0, SP, link + 0x201)
    struct.pack_into(fwu.HEADER_FMT, buf, fwu.HEADER_OFFSET, fwu.HEADER_MAGIC, 1, product,
                     version[0], version[1], version[2], length, 0, link, b"\xff" * 8)
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 16, fwu.image_crc(bytes(buf)))
    return fwu.Image(bytes(buf))


def write_release(path, blocks, boot=True):
    """A release hex: the boot stage's marker (if asked) and the given images."""
    out = []
    if boot:
        stage = bytearray(b"\x00" * 0x50)
        struct.pack_into("<II", stage, 0x40, fwu.BOOT_MARKER, 1)
        out.append((fwu.BOOT_ADDR, bytes(stage)))
    out += [(img.link, img.data) for img in blocks]
    return fwu.write_hex(path, out)


class HeaderAndCrc(unittest.TestCase):
    def test_crc_counts_its_own_field_as_ff(self):
        img = make_image()
        buf = bytearray(img.data)
        buf[fwu.HEADER_OFFSET + 16:fwu.HEADER_OFFSET + 20] = b"\xff" * 4
        self.assertEqual(img.crc, zlib.crc32(bytes(buf)) & 0xFFFFFFFF)
        self.assertTrue(img.crc_ok)

    def test_fields_read_back(self):
        img = make_image(version=(1, 2, 3))
        self.assertEqual((img.magic, img.product, img.version, img.length, img.link),
                         (fwu.HEADER_MAGIC, 1, (1, 2, 3), 0x600, LINK))


class HexRoundTrip(unittest.TestCase):
    def test_write_then_read_gives_the_same_bytes(self):
        img = make_image(link=fwu.SLOT_B_ADDR)
        with tempfile.TemporaryDirectory() as d:
            p = img.to_hex(Path(d) / "x.hex")
            mem = fwu.read_hex(p)
        self.assertEqual(bytes(mem[fwu.SLOT_B_ADDR + i] for i in range(len(img.data))), img.data)

    def test_bad_checksum_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "bad.hex"
            # one data byte 00 at 0000: the right checksum is FF, so FE is wrong
            p.write_text(":0100000000FE\n:00000001FF\n", encoding="ascii")
            with self.assertRaises(ValueError):
                fwu.read_hex(p)


class ReleaseImage(unittest.TestCase):
    """The image a host sends, out of each layout's release file."""

    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.dir = Path(self.d.name)

    def tearDown(self):
        self.d.cleanup()

    def cap(self, layout, slot=0):
        return fwu.Capability(1, layout, 1, 0, 112, slot)

    def test_copy_install_sends_the_app_slot(self):
        img = make_image()
        p = write_release(self.dir / "c.hex", [img])
        self.assertEqual(fwu.release_image(p, self.cap(fwu.LAYOUT_COPY_INSTALL)).data, img.data)

    def test_update_hex_without_boot_stage_works_too(self):
        img = make_image()
        p = write_release(self.dir / "u.hex", [img], boot=False)
        self.assertEqual(fwu.release_image(p, self.cap(fwu.LAYOUT_COPY_INSTALL)).data, img.data)

    def test_ab_sends_the_slot_not_running(self):
        a = make_image(link=fwu.SLOT_A_ADDR, body=0xA0)
        b = make_image(link=fwu.SLOT_B_ADDR, body=0xB0)
        p = write_release(self.dir / "ab.hex", [a, b])
        self.assertEqual(fwu.release_image(p, self.cap(fwu.LAYOUT_AB, 1)).link, fwu.SLOT_B_ADDR)
        self.assertEqual(fwu.release_image(p, self.cap(fwu.LAYOUT_AB, 2)).link, fwu.SLOT_A_ADDR)

    def test_ab_unknown_slot_is_an_error(self):
        with self.assertRaises(fwu.FwuError):
            _ = self.cap(fwu.LAYOUT_AB, 3).target_addr

    def test_release_without_header_is_named(self):
        p = fwu.write_hex(self.dir / "old.hex", [(LINK, b"\x00" * 0x500)])
        with self.assertRaisesRegex(fwu.FwuError, "before the boot stage"):
            fwu.release_image(p, self.cap(fwu.LAYOUT_COPY_INSTALL))

    def test_unstamped_crc_is_refused(self):
        img = fwu.with_bad_crc(make_image())
        p = write_release(self.dir / "x.hex", [img])
        with self.assertRaisesRegex(fwu.FwuError, "CRC"):
            fwu.release_image(p, self.cap(fwu.LAYOUT_COPY_INSTALL))

    def test_file_kind(self):
        img = make_image()
        combined = fwu.file_kind(write_release(self.dir / "c.hex", [img]))
        update = fwu.file_kind(write_release(self.dir / "u.hex", [img], boot=False))
        self.assertTrue(combined["boot_stage"] and combined["slot_a_image"])
        self.assertFalse(update["boot_stage"])
        self.assertFalse(combined["slot_b_image"])


class TestImages(unittest.TestCase):
    """Each test image fails in its one way and is valid in every other."""

    def setUp(self):
        self.img = make_image(version=(1, 1, 30))

    def test_version_changes_and_crc_restamped(self):
        v = fwu.with_version(self.img, (1, 2, 0))
        self.assertEqual(v.version, (1, 2, 0))
        self.assertTrue(v.crc_ok)
        self.assertNotEqual(v.crc, self.img.crc)

    def test_bumped_wraps_patch_into_minor(self):
        self.assertEqual(fwu.bumped(make_image(version=(1, 1, 255))).version, (1, 2, 0))
        self.assertEqual(fwu.bumped(self.img, 2).version, (1, 1, 32))

    def test_bad_crc_fails_only_its_crc(self):
        b = fwu.with_bad_crc(self.img)
        self.assertFalse(b.crc_ok)
        self.assertEqual((b.version, b.length, b.link, b.crc), (self.img.version, self.img.length,
                                                                  self.img.link, self.img.crc))

    def test_header_field_images_keep_a_good_crc(self):
        for img, check in ((fwu.with_product(self.img, 0x7777), lambda i: i.product == 0x7777),
                           (fwu.with_link(self.img, LINK + 0x1000), lambda i: i.link == LINK + 0x1000),
                           (fwu.with_magic(self.img, 0x12345678), lambda i: i.magic == 0x12345678)):
            self.assertTrue(img.crc_ok, img.note)
            self.assertTrue(check(img), img.note)

    def test_stub_images(self):
        for make, stub in ((fwu.hangs_at_start, fwu.STUB_HANG), (fwu.resets_at_start, fwu.STUB_RESET)):
            s = make(self.img)
            n = len(self.img.data)
            self.assertEqual(s.length, n + 16)
            self.assertEqual(len(s.data), n + 16)
            self.assertEqual(s.data[n:], stub)
            sp, pc = struct.unpack_from("<II", s.data, 0)
            self.assertEqual(sp, SP)
            self.assertEqual(pc, (LINK + n) | 1)
            # what the boot stage checks before it starts an image
            self.assertTrue(LINK <= pc < LINK + s.length)
            self.assertTrue(s.crc_ok)

    def test_stub_for_slot_b_points_into_slot_b(self):
        s = fwu.hangs_at_start(make_image(link=fwu.SLOT_B_ADDR))
        pc = struct.unpack_from("<I", s.data, 4)[0]
        self.assertEqual(pc & ~1, fwu.SLOT_B_ADDR + 0x600)

    def test_stub_bytes_match_the_assembler(self):
        # arm-none-eabi-as -mcpu=cortex-m33, checked 3 December 2026:
        #   ldr r0, aircr / ldr r1, key / str r1, [r0] / b . / .word 0xE000ED0C / .word 0x05FA0004
        self.assertEqual(fwu.STUB_RESET.hex(), "014802490160fee70ced00e00400fa05")
        self.assertEqual(fwu.STUB_HANG[:2].hex(), "fee7")

    def test_named_test_images_all_build(self):
        for name, make in fwu.TEST_IMAGES.items():
            self.assertIsInstance(make(self.img), fwu.Image, name)


class Replies(unittest.TestCase):
    def test_capability(self):
        raw = struct.pack("<BBHIHBB", 1, fwu.LAYOUT_AB, 1, 2000 * 1024, 112, 2, 0)
        c = fwu.Capability.parse(raw)
        self.assertEqual((c.protocol, c.layout, c.boot_version, c.max_image, c.max_block, c.running_slot),
                         (1, fwu.LAYOUT_AB, 1, 2000 * 1024, 112, 2))
        self.assertEqual(c.target_addr, fwu.SLOT_A_ADDR)
        self.assertIn("running slot B", c.text())

    def test_status(self):
        raw = struct.pack("<BBIBBHBB", fwu.SESSION_RECEIVING, fwu.OK, 4096, fwu.LAST_OK, fwu.RUNNING_TRIAL, 1, 1, 30)
        s = fwu.Status.parse(raw)
        self.assertEqual((s.session, s.result, s.next_offset, s.last_update, s.running, s.version),
                         (fwu.SESSION_RECEIVING, fwu.OK, 4096, fwu.LAST_OK, fwu.RUNNING_TRIAL, (1, 1, 30)))
        self.assertIn("on trial v1.01.030", s.text())

    def test_wrong_lengths_raise(self):
        for parse in (fwu.Capability.parse, fwu.Status.parse):
            with self.assertRaises(fwu.FwuError):
                parse(b"\x00" * 11)

    def test_result_names_cover_every_code(self):
        # 0-16 from the update session (16: A/B only), 17 from the Bluetooth handler
        self.assertEqual(sorted(fwu.RESULTS), list(range(18)))


class FakeDock:
    """Records each request and answers with whatever the test queues."""

    def __init__(self, replies):
        self.replies = list(replies)
        self.sent = []

    def request(self, cmd, comp, prop, data=b""):
        self.sent.append((cmd, comp, prop, bytes(data)))
        return self.replies.pop(0)


def status_reply(prop, **kw):
    f = dict(session=fwu.SESSION_IDLE, result=fwu.OK, next_offset=0, last=fwu.LAST_NONE,
             running=fwu.RUNNING_CONFIRMED, v=(1, 1, 30))
    f.update(kw)
    data = struct.pack("<BBIBBHBB", f["session"], f["result"], f["next_offset"], f["last"], f["running"], *f["v"])
    return fwu.Reply(fwu.CMD_RSP, fwu.COMP_FW_UPDATE, prop, data)


class Commands(unittest.TestCase):
    def test_start_payload(self):
        img = make_image(version=(1, 2, 3))
        d = FakeDock([status_reply(fwu.PROP_START, session=fwu.SESSION_RECEIVING)])
        fwu.FwuLink(d).start(img, allow_older=True)
        cmd, comp, prop, data = d.sent[0]
        self.assertEqual((cmd, comp, prop), (fwu.CMD_SET, fwu.COMP_FW_UPDATE, fwu.PROP_START))
        self.assertEqual(len(data), 13)
        self.assertEqual(struct.unpack("<IHBBIB", data), (img.length, 1, 2, 3, img.crc, fwu.FLAG_ALLOW_OLDER))

    def test_data_payload(self):
        d = FakeDock([status_reply(fwu.PROP_DATA)])
        fwu.FwuLink(d).data(0x70, b"\x11" * 16)
        self.assertEqual(d.sent[0][3], struct.pack("<I", 0x70) + b"\x11" * 16)

    def test_capability_bad_cmd_means_no_boot_stage(self):
        self.assertIsNone(fwu.FwuLink(FakeDock([fwu.Reply(fwu.BAD_CMD)])).capability())

    def test_status_bad_cmd_raises(self):
        with self.assertRaises(fwu.FwuError):
            fwu.FwuLink(FakeDock([fwu.Reply(fwu.BAD_CMD)])).status()

    def test_reply_for_another_property_raises(self):
        with self.assertRaises(fwu.FwuError):
            fwu.FwuLink(FakeDock([status_reply(fwu.PROP_STATUS)])).end()


class SimUnit:
    """A unit's update session, enough to drive send_image: the next offset,
    BUSY for the first few Starts, and an optional refusal at one offset."""

    def __init__(self, busy=0, refuse_at=None, refuse_code=fwu.FLASH_ERROR):
        self.busy, self.refuse_at, self.refuse_code = busy, refuse_at, refuse_code
        self.next = 0
        self.session = fwu.SESSION_IDLE
        self.written = bytearray()
        self.starts = 0

    def _st(self, result=fwu.OK):
        return fwu.Status(self.session, result, self.next, fwu.LAST_NONE, fwu.RUNNING_CONFIRMED, (1, 1, 30))

    def start(self, img, allow_older=False):
        self.starts += 1
        if self.busy:
            self.busy -= 1
            return self._st(fwu.BUSY)
        self.session, self.next = fwu.SESSION_RECEIVING, 0
        return self._st()

    def data(self, offset, chunk):
        if offset == self.refuse_at:
            return self._st(self.refuse_code)
        if offset != self.next:
            return self._st(fwu.BAD_OFFSET)
        self.written += chunk
        self.next += len(chunk)
        return self._st()

    def end(self):
        self.session = fwu.SESSION_VERIFIED
        return self._st()

    def status(self):
        return self._st()


class Sending(unittest.TestCase):
    def setUp(self):
        self.img = make_image(length=0x800)

    def test_whole_image_in_order(self):
        u = SimUnit()
        rep = fwu.send_image(u, self.img, 112)
        self.assertEqual(bytes(u.written), self.img.data)
        self.assertEqual(rep.end_status.session, fwu.SESSION_VERIFIED)
        self.assertEqual(rep.bytes_sent, len(self.img.data))

    def test_start_repeats_while_busy(self):
        u = SimUnit(busy=2)
        with mock.patch.object(fwu.time, "sleep"):
            fwu.send_image(u, self.img, 112)
        self.assertEqual(u.starts, 3)

    def test_stop_after_leaves_the_session_open(self):
        u = SimUnit()
        rep = fwu.send_image(u, self.img, 112, stop_after=0x400)
        self.assertGreaterEqual(rep.stopped_at, 0x400)
        self.assertEqual(u.session, fwu.SESSION_RECEIVING)
        self.assertIsNone(rep.end_status)

    def test_resume_carries_on_from_the_units_offset(self):
        u = SimUnit()
        fwu.send_image(u, self.img, 112, stop_after=0x200)
        fwu.send_image(u, self.img, 112, resume=True)
        self.assertEqual(bytes(u.written), self.img.data)

    def test_resume_without_a_session_raises(self):
        with self.assertRaises(fwu.FwuError):
            fwu.send_image(SimUnit(), self.img, 112, resume=True)

    def test_refusal_raises_with_its_status(self):
        u = SimUnit(refuse_at=0x150, refuse_code=fwu.FLASH_ERROR)
        with self.assertRaises(fwu.FwuError) as cm:
            fwu.send_image(u, self.img, 0x150)
        self.assertEqual(cm.exception.status.result, fwu.FLASH_ERROR)

    def test_block_size_must_be_a_multiple_of_16(self):
        with self.assertRaises(ValueError):
            list(self.img.blocks(100))


class SwdRead(unittest.TestCase):
    """swd_read() parses STM32_Programmer_CLI's -r32 listing. The listing's
    layout here is assumed from the CLI's documentation; confirm on the bench."""

    def test_parses_words_little_endian(self):
        listing = ("      -------------------------------------------------------------------\n"
                   "0x083F4000 : 46523353 00010001 FFFFFFFF 12345678\n"
                   "0x083F4010 : AABBCCDD\n")
        with mock.patch.object(fwu, "run_cli", return_value=listing):
            data = fwu.swd_read(Path("cli"), 0x083F4000, 20)
        self.assertEqual(data[:4], struct.pack("<I", 0x46523353))
        self.assertEqual(data[16:20], struct.pack("<I", 0xAABBCCDD))

    def test_short_read_raises(self):
        with mock.patch.object(fwu, "run_cli", return_value="0x083F4000 : 00000000\n"):
            with self.assertRaises(fwu.FwuError):
                fwu.swd_read(Path("cli"), 0x083F4000, 16)

    def test_page_numbers(self):
        self.assertEqual(fwu.page_number(0x08000000), 0)
        self.assertEqual(fwu.page_number(fwu.STATUS_PAGES[0]), 506)


class Frames(unittest.TestCase):
    """The dock protocol frames DockSerial sends and reads."""

    @staticmethod
    def reader(raw):
        buf = bytearray(raw)

        def read(n):
            out = bytes(buf[:n])
            del buf[:n]
            return out
        return read

    def test_frame_layout_and_crc(self):
        f = fwu.frame(fwu.CMD_SET, fwu.COMP_FW_UPDATE, fwu.PROP_DATA, b"\x01\x02")
        self.assertEqual(f[:5], bytes([0x24, fwu.CMD_SET, 4, fwu.COMP_FW_UPDATE, fwu.PROP_DATA]))
        self.assertEqual(struct.unpack("<H", f[-2:])[0], fwu.crc16(f[:-2]))

    def test_response_round_trip(self):
        body = bytes([0x24, fwu.CMD_RSP, 2 + 12, fwu.COMP_FW_UPDATE, fwu.PROP_STATUS]) + bytes(range(12))
        r = fwu.parse_reply(self.reader(body + struct.pack("<H", fwu.crc16(body))))
        self.assertEqual((r.code, r.comp, r.prop, r.data), (fwu.CMD_RSP, fwu.COMP_FW_UPDATE, fwu.PROP_STATUS,
                                                             bytes(range(12))))

    def test_bare_codes(self):
        for code in (fwu.ACK, fwu.BAD_CMD, fwu.BAD_ARG, fwu.BAD_CRC):
            head = bytes([0x24, code])
            r = fwu.parse_reply(self.reader(head + struct.pack("<H", fwu.crc16(head))))
            self.assertEqual(r.code, code)

    def test_nothing_is_none(self):
        self.assertIsNone(fwu.parse_reply(self.reader(b"")))

    def test_bad_frames_raise(self):
        head = bytes([0x24, fwu.ACK])
        for raw in (head + b"\x00\x00",                       # wrong CRC
                    bytes([0x23, fwu.ACK, 0, 0]),               # not '$'
                    bytes([0x24, fwu.CMD_RSP, 5, 1])):           # cut short
            with self.assertRaises(fwu.DockError):
                fwu.parse_reply(self.reader(raw))

    def test_crc_matches_the_host_reference(self):
        # shimmer_crc is what crosscheck_swcrc.py holds to the firmware's CRC
        from Shimmer_common import shimmer_crc
        msg = [0x24, 0x03, 0x02, 0x0C, 0x06]
        self.assertEqual(fwu.crc16(bytes(msg)), shimmer_crc.calc_crc(len(msg), msg))


if __name__ == "__main__":
    unittest.main(verbosity=1)
