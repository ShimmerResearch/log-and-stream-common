#!/usr/bin/env python3
"""Unit tests for the Bluetooth half of Shimmer_common/shimmer_fw_update.py
(DEV-1178, docs/SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md). Run:
python "Extras/python_scripts/Firmware update/test_fw_update_bt_offline.py"
(no hardware). make -C Test/host test runs it too.

What is checked here, without a unit:
  - the command bytes against the document: the fixed 3-byte commands, the
    CRC-16 check values, the lengths, FWU_DATA's length field and padding;
  - every reply shape in every reply-CRC mode: FF EC, FF ED, FE ED (result 17)
    and the bare FE of SD sync mode, and that the two NACKs are never confused;
  - the host rules against a simulated unit: resend after result 17, reconnect
    and read the status when nothing answers, give up with an abort after three
    retries, and a whole update that survives all of it;
  - the bench suite's own Bluetooth cases, run against the simulated unit: they
    pass on a good one, and the cut-off command cases fail on one with the
    DEV-1645 fault.

The simulated unit follows the document, not the firmware's C code, so these
tests check the host against the specification.
"""

import contextlib
import io
import struct
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

try:
    import serial  # noqa: F401
    from serial.tools import list_ports  # noqa: F401
except ImportError:
    _serial = types.ModuleType("serial")
    _serial.Serial = object
    _serial.SerialException = type("SerialException", (OSError,), {})
    _tools = types.ModuleType("serial.tools")
    _lp = types.ModuleType("serial.tools.list_ports")
    _lp.comports = lambda: []
    _serial.tools, _tools.list_ports = _tools, _lp
    sys.modules.update({"serial": _serial, "serial.tools": _tools, "serial.tools.list_ports": _lp})

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402
import fwu_bench as fb  # noqa: E402
import test_fw_update as suite  # noqa: E402


def make_image(length=0x800, version=(1, 1, 30)):
    buf = bytearray([0x5A]) * length
    struct.pack_into("<II", buf, 0, 0x20010000, fwu.APP_ADDR + 0x201)
    struct.pack_into(fwu.HEADER_FMT, buf, fwu.HEADER_OFFSET, fwu.HEADER_MAGIC, 1, fwu.PRODUCT_SHIMMER3R,
                     version[0], version[1], version[2], length, 0, fwu.APP_ADDR, b"\xff" * 8)
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 16, fwu.image_crc(bytes(buf)))
    return fwu.Image(bytes(buf))


class TheDocumentsBytes(unittest.TestCase):
    """Values written in SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md section 3."""

    def test_fixed_three_byte_commands(self):
        self.assertEqual(fwu.bt_command(fwu.BT_CAPABILITY).hex(" ").upper(), "E2 DB 10")
        self.assertEqual(fwu.bt_command(fwu.BT_END).hex(" ").upper(), "E5 4C 89")
        self.assertEqual(fwu.bt_command(fwu.BT_ABORT).hex(" ").upper(), "E6 1F DC")
        self.assertEqual(fwu.bt_command(fwu.BT_STATUS).hex(" ").upper(), "E8 10 FF")

    def test_crc_check_values(self):
        msg = bytes(range(1, 10))
        self.assertEqual(fwu.crc16(msg[:1]), 0x553A)
        self.assertEqual(fwu.crc16(msg[:8]), 0x48AA)
        self.assertEqual(fwu.crc16(msg), 0x2A5D)

    def test_bare_nack_crc_is_56c5(self):
        self.assertEqual(fwu.crc16(bytes([0xFE])), 0x56C5)

    def test_lengths(self):
        img = make_image()
        self.assertEqual(len(fwu.bt_start(img)), 16)
        self.assertEqual(len(fwu.bt_data(0, img.data[:48])), 56)
        for op in (fwu.BT_CAPABILITY, fwu.BT_END, fwu.BT_ABORT, fwu.BT_STATUS):
            self.assertEqual(len(fwu.bt_command(op)), 3)

    def test_opcode_is_e2_plus_the_usb_property(self):
        for bt, usb in ((fwu.BT_CAPABILITY, fwu.PROP_CAPABILITY), (fwu.BT_START, fwu.PROP_START),
                        (fwu.BT_DATA, fwu.PROP_DATA), (fwu.BT_END, fwu.PROP_END),
                        (fwu.BT_ABORT, fwu.PROP_ABORT), (fwu.BT_STATUS, fwu.PROP_STATUS)):
            self.assertEqual(bt, 0xE2 + usb)

    def test_opcodes_avoid_the_reserved_first_bytes(self):
        # the CYW20820 routes 0x80, 0xC0 and 0xD0 to EZ-Serial; SD transfer is 0xC0-0xCC
        for op in fwu.BT_LENGTHS:
            self.assertNotIn(op, (0x80, 0xC0, 0xD0))
            self.assertFalse(0xC0 <= op <= 0xCC)

    def test_start_payload(self):
        img = make_image(version=(1, 2, 3))
        cmd = fwu.bt_start(img, allow_older=True)
        self.assertEqual(cmd[0], fwu.BT_START)
        self.assertEqual(struct.unpack("<IHBBIB", cmd[1:14]), (img.length, 1, 2, 3, img.crc, fwu.FLAG_ALLOW_OLDER))
        self.assertEqual(struct.unpack("<H", cmd[14:])[0], fwu.crc16(cmd[:14]))

    def test_data_layout_and_padding(self):
        cmd = fwu.bt_data(0x1230, b"\x11" * 16)
        self.assertEqual(cmd[0], fwu.BT_DATA)
        self.assertEqual(struct.unpack("<IB", cmd[1:6]), (0x1230, 16))
        self.assertEqual(cmd[6:22], b"\x11" * 16)
        self.assertEqual(cmd[22:54], b"\xff" * 32)
        self.assertEqual(struct.unpack("<H", cmd[54:])[0], fwu.crc16(cmd[:54]))

    def test_data_test_overrides(self):
        cmd = fwu.bt_data(0, b"\x11" * 16, pad=0xA5)
        self.assertEqual(cmd[22:54], b"\xa5" * 32)
        cmd = fwu.bt_data(0, b"\x11" * 48, length=64)
        self.assertEqual(cmd[5], 64)
        self.assertEqual(len(cmd), 56)

    def test_data_refuses_odd_blocks(self):
        for n in (0, 8, 40, 64):
            with self.assertRaises(ValueError):
                fwu.bt_data(0, b"\x00" * n)

    def test_corrupt_breaks_the_crc(self):
        cmd = fwu.bt_command(fwu.BT_STATUS)
        bad = fwu.corrupt(cmd, 1)
        self.assertNotEqual(struct.unpack("<H", bad[1:])[0], fwu.crc16(bad[:1]))


def status_bytes(session=fwu.SESSION_IDLE, result=fwu.OK, offset=0, last=fwu.LAST_NONE,
                 running=fwu.RUNNING_CONFIRMED, v=(1, 1, 30), route=0):
    """13 bytes: over Bluetooth both options send byte 12."""
    return struct.pack("<BBIBBHBBB", session, result, offset, last, running, *v, route)


def reply(kind, payload=b"", mode=fwu.CRC_OFF, opcode=fwu.BT_STATUS_RESPONSE):
    if kind == "ack":
        f = bytes([fwu.BT_ACK, opcode]) + payload
    elif kind == "nack":
        f = bytes([fwu.BT_NACK, fwu.BT_STATUS_RESPONSE]) + payload
    else:
        f = bytes([fwu.BT_NACK])
    return f + fwu._reply_crc(f, mode)


def reader(raw):
    buf = bytearray(raw)

    def read(n):
        out = bytes(buf[:n])
        del buf[:n]
        return out
    return read


class Replies(unittest.TestCase):
    MODES = (fwu.CRC_OFF, fwu.CRC_1BYTE, fwu.CRC_2BYTES)

    def test_status_in_every_mode(self):
        p = status_bytes(fwu.SESSION_RECEIVING, offset=96)
        for m in self.MODES:
            r = fwu.read_bt_reply(reader(reply("ack", p, m)), m)
            self.assertEqual((r.kind, r.opcode, r.payload), ("ack", fwu.BT_STATUS_RESPONSE, p), m)

    def test_a_status_leaves_nothing_unread(self):
        for kind in ("ack", "nack"):
            raw = bytearray(reply(kind, status_bytes(route=2)))
            r = fwu.read_bt_reply(lambda n: bytes(raw.pop(0) for _ in range(min(n, len(raw)))))
            self.assertEqual((fwu.Status.parse(r.payload).route, len(raw)), (2, 0), kind)

    def test_a_12_byte_status_is_cut_short(self):
        with self.assertRaises(fwu.BtNoReply):
            fwu.read_bt_reply(reader(reply("ack", status_bytes()[:12])))

    def test_status_found_inside_stream_data(self):
        p = status_bytes(fwu.SESSION_RECEIVING, fwu.REFUSED_SENSING, 480)
        decoy = bytes([fwu.BT_ACK, fwu.BT_STATUS_RESPONSE]) + bytes(20)
        raw = b"\x00\x12" * 40 + decoy + reply("ack", p, fwu.CRC_2BYTES) + b"\x00\x34" * 9
        self.assertEqual(fwu.find_bt_status(raw).payload, p)
        self.assertIsNone(fwu.find_bt_status(raw[:80 + len(decoy) + 16]), "found before it was whole")
        with self.assertRaises(ValueError):
            fwu.find_bt_status(raw, fwu.CRC_OFF)

    def test_capability_in_every_mode(self):
        p = struct.pack("<BBHIHBB", 1, fwu.LAYOUT_AB, 1, 2000 * 1024, 48, 1, 0)
        for m in self.MODES:
            r = fwu.read_bt_reply(reader(reply("ack", p, m, fwu.BT_CAPABILITY_RESPONSE)), m)
            self.assertEqual(fwu.Capability.parse(r.payload).max_block, 48)

    def test_bad_check_nack_in_every_mode(self):
        p = status_bytes(result=fwu.BAD_CHECK)
        for m in self.MODES:
            r = fwu.read_bt_reply(reader(reply("nack", p, m)), m)
            self.assertEqual(r.kind, "nack")
            self.assertEqual(fwu.Status.parse(r.payload).result, fwu.BAD_CHECK)

    def test_bare_nack_in_every_mode(self):
        for m in self.MODES:
            self.assertEqual(fwu.read_bt_reply(reader(reply("bare", mode=m)), m).kind, "bare_nack", m)

    def test_bare_nack_crc_byte_is_never_ed(self):
        # with the reply CRC on, a bare NACK's next byte is C5, never ED
        self.assertEqual(reply("bare", mode=fwu.CRC_1BYTE)[1], 0xC5)

    def test_wrong_reply_crc_raises(self):
        raw = bytearray(reply("ack", status_bytes(), fwu.CRC_2BYTES))
        raw[-1] ^= 0xFF
        with self.assertRaises(fwu.FwuError):
            fwu.read_bt_reply(reader(bytes(raw)), fwu.CRC_2BYTES)

    def test_nothing_is_no_reply(self):
        with self.assertRaises(fwu.BtNoReply):
            fwu.read_bt_reply(reader(b""))

    def test_cut_short_is_no_reply(self):
        with self.assertRaises(fwu.BtNoReply):
            fwu.read_bt_reply(reader(bytes([fwu.BT_ACK, fwu.BT_STATUS_RESPONSE, 0, 0])))

    def test_unknown_first_byte_raises(self):
        with self.assertRaises(fwu.FwuError):
            fwu.read_bt_reply(reader(b"\x42"))


class SimBtUnit:
    """A Shimmer3R's Bluetooth update as the document describes it, with faults.

    Commands are read at their fixed lengths. A bad CRC-16 gets FE ED + status
    with result 17 and touches nothing. Faults, consumed one per command:
    `corrupt_in` flips a byte on the way in (the command arrives damaged);
    `swallow` loses the command (no reply, as when the parser waits for bytes
    that never come). `sd_sync` NACKs everything bare. `silent` drops every
    unknown opcode, as firmware without the update does."""

    def __init__(self, crc_mode=fwu.CRC_OFF, sd_sync=False, silent=False):
        self.crc_mode = crc_mode
        self.sd_sync, self.silent = sd_sync, silent
        self.corrupt_in, self.swallow = 0, 0
        self.session, self.next, self.length, self.last = fwu.SESSION_IDLE, 0, 0, fwu.OK
        self.flash = bytearray()
        self.out = bytearray()
        self.received = []

    # the serial-like side the client sees
    def reset_input_buffer(self):
        self.out.clear()

    def read(self, n):
        b = bytes(self.out[:n])
        del self.out[:n]
        return b

    def write(self, cmd):
        cmd = bytes(cmd)
        self.received.append(cmd)
        if cmd[0] == fwu.SET_CRC_COMMAND:
            self.crc_mode = cmd[1]
            self.out += bytes([fwu.BT_ACK]) + fwu._reply_crc(bytes([fwu.BT_ACK]), self.crc_mode)
            return len(cmd)
        if self.silent or cmd[0] not in fwu.BT_LENGTHS:
            return len(cmd)
        if self.swallow:
            self.swallow -= 1
            return len(cmd)
        if self.corrupt_in:
            self.corrupt_in -= 1
            cmd = fwu.corrupt(cmd, 1)
        self.out += self._handle(cmd)
        return len(cmd)

    def reconnect(self):
        self.crc_mode = fwu.CRC_OFF          # a disconnect the unit sees resets it
        self.out.clear()
        return self

    # the unit
    def _st(self, result):
        self.last = result
        return status_bytes(self.session, result, self.next, fwu.LAST_NONE, fwu.RUNNING_CONFIRMED)

    def _frame(self, kind, payload=b"", opcode=fwu.BT_STATUS_RESPONSE):
        return reply(kind, payload, self.crc_mode, opcode)

    def _handle(self, cmd):
        if self.sd_sync:
            return self._frame("bare")
        if struct.unpack("<H", cmd[-2:])[0] != fwu.crc16(cmd[:-2]):
            return self._frame("nack", status_bytes(self.session, fwu.BAD_CHECK, self.next))
        op = cmd[0]
        if op == fwu.BT_CAPABILITY:
            cap = struct.pack("<BBHIHBB", 1, fwu.LAYOUT_COPY_INSTALL, 1, 1000 * 1024, fwu.BT_BLOCK, 0, 0)
            return self._frame("ack", cap, fwu.BT_CAPABILITY_RESPONSE)
        if op == fwu.BT_STATUS:
            return self._frame("ack", status_bytes(self.session, self.last, self.next))
        if op == fwu.BT_ABORT:
            self.session = fwu.SESSION_IDLE
            return self._frame("ack", self._st(fwu.OK))
        if op == fwu.BT_START:
            self.length = struct.unpack("<I", cmd[1:5])[0]
            self.session, self.next = fwu.SESSION_RECEIVING, 0
            self.flash = bytearray()
            return self._frame("ack", self._st(fwu.OK))
        if op == fwu.BT_DATA:
            if self.session != fwu.SESSION_RECEIVING:
                return self._frame("ack", self._st(fwu.NO_SESSION))
            offset, real = struct.unpack("<IB", cmd[1:6])
            expected = min(fwu.BT_BLOCK, self.length - offset)
            if real != expected:
                return self._frame("ack", self._st(fwu.BAD_LENGTH))
            data = cmd[6:6 + real]
            if offset + real <= self.next:
                same = bytes(self.flash[offset:offset + real]) == data
                return self._frame("ack", self._st(fwu.OK if same else fwu.MISMATCH))
            if offset != self.next:
                return self._frame("ack", self._st(fwu.BAD_OFFSET))
            self.flash += data
            self.next += real
            return self._frame("ack", self._st(fwu.OK))
        if op == fwu.BT_END:
            ok = self.next == self.length
            if ok:
                self.session = fwu.SESSION_VERIFIED
            return self._frame("ack", self._st(fwu.OK if ok else fwu.BAD_IMAGE))
        raise AssertionError(f"unhandled {op:#x}")


class HostRules(unittest.TestCase):
    def setUp(self):
        self.img = make_image(length=0x800)

    def link(self, unit, **kw):
        return fwu.FwuBtLink(unit, reconnect=unit.reconnect, **kw)

    def test_whole_update(self):
        u = SimBtUnit()
        rep = fwu.send_image(self.link(u), self.img, fwu.BT_BLOCK)
        self.assertEqual(bytes(u.flash), self.img.data)
        self.assertEqual(rep.end_status.session, fwu.SESSION_VERIFIED)
        self.assertTrue(all(len(c) == 56 for c in u.received if c[0] == fwu.BT_DATA))

    def test_whole_update_with_reply_crc(self):
        for mode in (fwu.CRC_1BYTE, fwu.CRC_2BYTES):
            u = SimBtUnit()
            link = self.link(u)
            link.set_crc_mode(mode)
            fwu.send_image(link, self.img, fwu.BT_BLOCK)
            self.assertEqual(bytes(u.flash), self.img.data, mode)

    def test_image_not_a_multiple_of_48(self):
        img = make_image(length=0x800 + 16)     # last block 16 bytes, padded to 48
        u = SimBtUnit()
        fwu.send_image(self.link(u), img, fwu.BT_BLOCK)
        self.assertEqual(bytes(u.flash), img.data)

    def test_bad_crc_is_resent(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        u.corrupt_in = 2
        st = link.data(0, self.img.data[:48])
        self.assertTrue(st.ok)
        self.assertEqual(st.next_offset, 48)
        self.assertEqual(link.retries, 2)

    def test_bad_crc_changes_nothing(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        r = link.exchange(fwu.corrupt(fwu.bt_data(0, self.img.data[:48]), 10))
        self.assertEqual(r.kind, "nack")
        st = fwu.Status.parse(r.payload)
        self.assertEqual((st.result, st.next_offset, st.session), (fwu.BAD_CHECK, 0, fwu.SESSION_RECEIVING))
        self.assertEqual(len(u.flash), 0)

    def test_three_retries_then_abort(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        u.corrupt_in = 4
        with self.assertRaisesRegex(fwu.FwuError, "update failed"):
            link.data(0, self.img.data[:48])
        self.assertEqual(u.received[-1], fwu.bt_command(fwu.BT_ABORT))
        self.assertEqual(u.session, fwu.SESSION_IDLE)

    def test_retry_window(self):
        u = SimBtUnit()
        link = self.link(u, retry_window_s=10.0)
        link.start(self.img)
        u.corrupt_in = 2
        clock = iter([0.0, 5.0, 11.0, 11.0, 11.0])
        with mock.patch.object(fwu.time, "monotonic", lambda: next(clock)):
            with self.assertRaises(fwu.FwuError):
                link.data(0, self.img.data[:48])

    def test_no_reply_reconnects_and_carries_on(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        link.data(0, self.img.data[:48])
        u.swallow = 1                       # the next data block is lost
        st = link.data(48, self.img.data[48:96])
        self.assertEqual(link.reconnects, 1)
        self.assertEqual(st.next_offset, 96)    # the status said 48 again, so it was sent again
        rep = fwu.send_image(link, self.img, fwu.BT_BLOCK, resume=True)
        self.assertEqual(bytes(u.flash), self.img.data)
        self.assertEqual(rep.end_status.session, fwu.SESSION_VERIFIED)

    def test_a_block_that_never_arrives_gives_up(self):
        """Every reconnect and status works, the block never does: 3 retries, not for ever."""
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        real = u.write
        u.write = lambda c: len(c) if c[0] == fwu.BT_DATA else real(c)
        with self.assertRaisesRegex(fwu.FwuError, "update failed"):
            fwu.send_image(link, self.img, fwu.BT_BLOCK, resume=True)
        self.assertEqual(link.reconnects, 3)
        self.assertEqual(u.session, fwu.SESSION_IDLE, "no abort")

    def test_lost_reply_then_lost_status_is_retried(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        u.swallow = 2                       # the block, then the status after the reconnect
        self.assertEqual(link.data(0, self.img.data[:48]).next_offset, 48)
        self.assertEqual((link.retries, link.reconnects), (2, 2))

    def test_port_slow_to_reopen_is_retried(self):
        u = SimBtUnit()
        fails = [2]

        def reconnect():
            if fails[0]:
                fails[0] -= 1
                raise OSError("the device is not connected")
            return u.reconnect()
        link = fwu.FwuBtLink(u, reconnect=reconnect)
        link.start(self.img)
        u.swallow = 1
        self.assertEqual(link.data(0, self.img.data[:48]).next_offset, 48)
        self.assertEqual(link.retries, 3)
        fails[0], u.swallow = 9, 1
        with self.assertRaisesRegex(fwu.FwuError, "update failed"):
            link.data(48, self.img.data[48:96])

    def test_dropped_link_raises_oserror_and_is_retried(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        real, left = u.write, [1]

        def write(c):
            if left[0]:
                left[0] = 0
                raise OSError("link dropped")
            return real(c)
        u.write = write
        self.assertEqual(link.data(0, self.img.data[:48]).next_offset, 48)

    def test_lost_reply_to_end_sends_no_second_end(self):
        u = SimBtUnit()
        link = self.link(u)
        fwu.send_image(link, self.img, fwu.BT_BLOCK, end=False)
        real = u.read
        u.read = lambda n: b"" if u.received[-1][0] == fwu.BT_END else real(n)
        self.assertEqual(link.end().session, fwu.SESSION_VERIFIED)
        self.assertEqual([c[0] for c in u.received].count(fwu.BT_END), 1)

    def test_lost_refusal_of_end_is_reported(self):
        """The unit refused the image and ended the session, and that reply was lost: the status after
        the reconnect says why, and a second End would only get "no session"."""
        u = SimBtUnit()
        link = self.link(u)
        fwu.send_image(link, self.img, fwu.BT_BLOCK, end=False)
        real = u.write

        def write(c):
            if c[0] != fwu.BT_END:
                return real(c)
            u.received.append(c)
            u.session, u.last = fwu.SESSION_IDLE, fwu.BAD_IMAGE
            return len(c)
        u.write = write
        self.assertEqual(link.end().result, fwu.BAD_IMAGE)
        self.assertEqual([c[0] for c in u.received].count(fwu.BT_END), 1)

    def test_reply_times_are_kept_per_command(self):
        link = self.link(SimBtUnit())
        fwu.send_image(link, self.img, fwu.BT_BLOCK)
        n = {op: len(t) for op, t in link.reply_times.items()}
        self.assertEqual(n, {fwu.BT_START: 1, fwu.BT_DATA: -(-len(self.img.data) // 48), fwu.BT_END: 1})

    def test_install_still_to_do_is_not_settled(self):
        """Last update 4 (copy-install): the unit restarts once more to do it."""
        sts = [status_bytes(last=fwu.LAST_PENDING), status_bytes(last=fwu.LAST_OK, v=(1, 1, 31))]
        opener = lambda: types.SimpleNamespace(status=lambda: fwu.Status.parse(sts.pop(0)))   # noqa: E731
        with mock.patch.object(fwu.time, "sleep"):
            out = fwu.wait_outcome_bt(opener, fwu.time.monotonic(), (1, 1, 31))
        self.assertEqual(out.status.version, (1, 1, 31))

    def test_reconnect_resets_the_reply_crc(self):
        u = SimBtUnit()
        link = self.link(u)
        link.set_crc_mode(fwu.CRC_2BYTES)
        link.start(self.img)
        u.swallow = 1
        link.data(0, self.img.data[:48])
        self.assertEqual(link.crc_mode, fwu.CRC_OFF)

    def test_lost_start_is_resent_after_reconnect(self):
        u = SimBtUnit()
        link = self.link(u)
        u.swallow = 1
        st = link.start(self.img)
        self.assertEqual(st.session, fwu.SESSION_RECEIVING)
        self.assertEqual(link.reconnects, 1)

    def test_sd_sync_mode(self):
        u = SimBtUnit(sd_sync=True)
        link = self.link(u)
        self.assertEqual(link.probe(), "sd_sync")
        with self.assertRaises(fwu.BtSdSyncNack):
            link.capability()

    def test_firmware_without_the_update_is_silent(self):
        self.assertIsNone(self.link(SimBtUnit(silent=True)).probe())

    def test_probe_of_older_firmware_that_answers_the_crc_byte(self):
        """v1.01.031 on unit E, Dec 2026: E2 and DB are dropped, 10 is GET_CONFIG_SETUP_BYTES."""
        self.assertEqual(fwu.bt_command(fwu.BT_CAPABILITY)[-1], 0x10)
        out = bytearray()
        port = mock.Mock()
        port.write.side_effect = lambda b: out.extend(bytes.fromhex("ff0f") + bytes(7) if b[0] == fwu.BT_CAPABILITY
                                                      else bytes.fromhex("ff2f030001000120"))

        def read(n=1):
            got = bytes(out[:n])
            del out[:n]
            return got
        port.read.side_effect = read
        self.assertIsNone(fwu.FwuBtLink(port).probe())
        self.assertEqual(out, b"", "the rest of the settings reply was left for the next command")

    def test_probe_still_reports_any_other_answer(self):
        port = mock.Mock()
        port.read.side_effect = [b"\xff", b"\x24"]
        with self.assertRaisesRegex(fwu.FwuError, "ACK followed by 24"):
            fwu.FwuBtLink(port).probe()

    def test_a_bare_nack_is_not_a_reply_time(self):
        """The read waits its whole timeout for a byte after FE, so its time says nothing about the unit."""
        link = self.link(SimBtUnit(sd_sync=True))
        link.probe()
        self.assertEqual(link.reply_times, {})

    def test_probe_capability(self):
        cap = self.link(SimBtUnit()).probe()
        self.assertEqual(cap.max_block, fwu.BT_BLOCK)

    def test_wrong_length_field_is_refused(self):
        u = SimBtUnit()
        link = self.link(u)
        link.start(self.img)
        r = link.exchange(fwu.bt_data(0, self.img.data[:48], length=32))
        self.assertEqual(fwu.Status.parse(r.payload).result, fwu.BAD_LENGTH)
        r = link.exchange(fwu.bt_data(0, self.img.data[:48], length=64))
        self.assertEqual(fwu.Status.parse(r.payload).result, fwu.BAD_LENGTH)
        self.assertEqual(len(u.flash), 0)

    def test_padding_is_not_written(self):
        img = make_image(length=0x800 + 16)
        u = SimBtUnit()
        link = self.link(u)
        link.start(img)
        off = 0
        while off < img.length:
            chunk = img.data[off:off + 48]
            st = fwu.Status.parse(link.exchange(fwu.bt_data(off, chunk, pad=0xA5)).payload)
            self.assertTrue(st.ok, st.text())
            off = st.next_offset
        self.assertEqual(bytes(u.flash), img.data)
        self.assertNotIn(b"\xa5" * 16, bytes(u.flash))


class Clock:
    """time, for the suite, the bench and the client: sleeping costs nothing."""

    def __init__(self):
        self.t = 1000.0

    def monotonic(self):
        self.t += 0.001
        return self.t

    def sleep(self, s):
        self.t += max(0.0, s)

    perf_counter = time = monotonic


class SimUnit(SimBtUnit):
    """The simulated unit with what the bench cases also use: normal commands, streaming, a link that
    drops, the reset after End, and commands cut off part-way.

    `stuck`: the DEV-1645 fault. A command cut off by a dropped link leaves the receive waiting for
    its other bytes, which the next connection's commands are then swallowed into. A unit without
    the fault gives the cut command up when the link drops."""
    LENGTHS = {suite.GET_FW_VERSION: 1, suite.GET_STATUS: 1, suite.START_STREAMING: 1, suite.STOP_STREAMING: 1,
               suite.SET_INFOMEM: 132, fwu.SET_CRC_COMMAND: 2, **fwu.BT_LENGTHS}

    def __init__(self, clock, layout=fwu.LAYOUT_COPY_INSTALL, stuck=False, blind=False):
        super().__init__()
        self.clock, self.layout, self.stuck, self.blind = clock, layout, stuck, blind
        self.version, self.last_update, self.route = (1, 1, 32), fwu.LAST_NONE, 0
        self.partial, self.up, self.streaming, self.reset_at = b"", False, False, None
        self.infomem, self.image = bytes(range(256)) * 128, None

    def tick(self):
        if self.reset_at is not None and self.clock.t >= self.reset_at and not self.streaming:
            self.version, self.last_update, self.route = self.image, fwu.LAST_OK, fwu.ROUTE_BT
            self.session, self.next, self.last, self.reset_at = fwu.SESSION_IDLE, 0, fwu.OK, None
            self.partial, self.up = b"", False

    def connect(self):
        self.tick()
        self.up, self.crc_mode = True, fwu.CRC_OFF
        self.out.clear()

    def drop(self):
        self.up = self.blind
        if not self.stuck:
            self.partial = b""

    def _status_payload(self, result):
        route = self.route if self.layout == fwu.LAYOUT_AB else 0
        return status_bytes(self.session, result, self.next, self.last_update, fwu.RUNNING_CONFIRMED, self.version, route)

    def _st(self, result):
        self.last = result
        return self._status_payload(result)

    def feed(self, data):
        self.tick()
        for c in data:
            self.partial += bytes([c])
            if len(self.partial) == self.LENGTHS.get(self.partial[0], 1):
                cmd, self.partial = self.partial, b""
                self._whole(cmd)

    def _ack(self, body=b""):
        f = bytes([fwu.BT_ACK]) + body
        self.out += f + fwu._reply_crc(f, self.crc_mode)

    def _whole(self, cmd):
        self.received.append(cmd)
        op = cmd[0]
        if op == suite.GET_FW_VERSION:
            self._ack(bytes([suite.FW_VERSION_RESPONSE]) + bytes(6))
        elif op == suite.GET_STATUS:
            self._ack(bytes([suite.INSTREAM_RESPONSE, suite.STATUS_RESPONSE, 0, 0]))
        elif op in (suite.START_STREAMING, suite.STOP_STREAMING):
            self.streaming = op == suite.START_STREAMING
            self._ack()
        elif op == suite.SET_INFOMEM:
            self.infomem = cmd[4:] + self.infomem[128:]
            self._ack()
        elif op == fwu.SET_CRC_COMMAND:
            self.crc_mode = cmd[1]
            self._ack()
        elif op in fwu.BT_LENGTHS:
            self.out += self._handle(cmd)

    def _handle(self, cmd):
        op, s = cmd[0], self.session
        if struct.unpack("<H", cmd[-2:])[0] == fwu.crc16(cmd[:-2]):
            answer = lambda result: self._frame("ack", self._st(result))     # noqa: E731
            if op == fwu.BT_STATUS:
                return self._frame("ack", self._status_payload(self.last))
            if op in (fwu.BT_START, fwu.BT_ABORT) and s == fwu.SESSION_VERIFIED:
                return answer(fwu.BUSY)
            if op in (fwu.BT_END, fwu.BT_ABORT, fwu.BT_DATA) and s == fwu.SESSION_IDLE:
                return answer(fwu.NO_SESSION)
            if op == fwu.BT_START:
                if self.streaming:
                    return answer(fwu.REFUSED_SENSING)
                major, minor, patch = v = struct.unpack("<HBB", cmd[5:9])
                if v < fwu.FLOORS[self.layout]:
                    return answer(fwu.BELOW_FLOOR)
                if v < self.version and not cmd[13]:
                    return answer(fwu.OLDER)
                self.image = v
            if op == fwu.BT_DATA and self.streaming:
                return answer(fwu.REFUSED_SENSING)
            if op == fwu.BT_END:
                if self.next != self.length:
                    return answer(fwu.BAD_LENGTH)
                if self.streaming:
                    return answer(fwu.REFUSED_SENSING)
                hdr = fwu.Image(bytes(self.flash))
                product = struct.unpack_from("<H", self.flash, fwu.HEADER_OFFSET + 6)[0]
                if product != fwu.PRODUCT_SHIMMER3R or fwu.image_crc(hdr.data) != hdr.crc:
                    self.session = fwu.SESSION_IDLE
                    return answer(fwu.BAD_IMAGE)
                self.reset_at = self.clock.t + 2.0
        return super()._handle(cmd)


class SimPort:
    """One connection to a SimUnit. Dead once the unit has reset or dropped it."""

    def __init__(self, unit, clock):
        self.u, self.clock, self.open = unit, clock, True
        unit.connect()

    def _alive(self):
        self.u.tick()
        if not (self.open and self.u.up):
            raise OSError("the device is not connected")

    def write(self, b):
        self._alive()
        self.u.feed(bytes(b))
        return len(b)

    def read(self, n=1):
        self._alive()
        if self.u.streaming:
            self.u.out += b"\x00\x11\x22"
        got = bytes(self.u.out[:n])
        del self.u.out[:n]
        if len(got) < n:
            self.clock.sleep(3.0)
            self.u.tick()
        return got

    @property
    def in_waiting(self):
        self._alive()
        return len(self.u.out) + (3 if self.u.streaming else 0)

    def reset_input_buffer(self):
        self._alive()
        self.u.out.clear()

    def close(self):
        if self.open:
            self.open = False
            self.u.drop()


class SimBench(fb.Bench):
    """The bench with the simulated unit in place of the USB link, the ST-Link and the Bluetooth port."""

    def __init__(self, unit, clock, img, folder):
        super().__init__(fb.BenchConfig(layout=unit.layout, bt_classic_port="SIM"), quiet=True)
        self.u, self.clock, self.img, self.folder = unit, clock, img, Path(folder)
        self.resets, self.port = 0, None

    def release_for(self, cap):
        return self.img

    def has(self, need):
        return True

    def _open_bt_port(self, link):
        if self.port is not None and self.port.open:    # as Windows does for a COM port that is still open
            raise PermissionError(13, "Access is denied.")
        self.port = SimPort(self.u, self.clock)
        return self.port

    def bt_connected(self):
        self.u.tick()
        return self.u.up

    def read(self, addr, length):
        assert addr == fwu.INFOMEM_ADDR
        return self.u.infomem[:length]

    def write_infomem(self, data):
        self.u.infomem = data

    def hard_reset(self):
        self.resets += 1
        self.u.partial, self.u.up, self.u.session, self.u.streaming = b"", False, fwu.SESSION_IDLE, False

    def wait_usb(self, present=True, timeout_s=None):
        end = self.clock.t + (timeout_s or 90.0)
        while not present and self.clock.t < end:       # USB drops at the reset after End
            before = self.u.last_update
            self.clock.sleep(0.5)
            self.u.tick()
            if self.u.last_update != before or self.u.reset_at is None:
                return True
        return present

    def wait_healthy(self, timeout_s=120.0):
        return True

    def drive(self):
        return self.folder

    def raw_read(self, path):
        if self.u.reset_at is not None:                 # a PC reading the drive holds the reset
            self.u.reset_at = max(self.u.reset_at, self.clock.t + 10.0)
        return True


class CasesOnTheSimulatedUnit(unittest.TestCase):

    def run_case(self, name, **unit_kw):
        """The bench case's result, with every failure's text, and the unit and the bench after it."""
        clock = Clock()
        img = fwu.with_version(make_image(length=0x1800), (1, 1, 32))
        unit = SimUnit(clock, **unit_kw)

        class Case(suite.G4Bluetooth):
            def setUp(self):
                self.links, self.item = [], name
                self.cap = fwu.Capability(1, unit.layout, 1, 1000 * 1024, fwu.BT_BLOCK, 1 if unit.layout == 1 else 0)
                self.st0 = fwu.Status(0, 0, 0, 0, 0, unit.version, 0)

            def tearDown(self):
                self.close_links()
        result = unittest.TestResult()
        with tempfile.TemporaryDirectory() as td:
            bench = SimBench(unit, clock, img, td)
            bench.ev = fb.Evidence(Path(td), "sim")
            Case.bench = bench
            with mock.patch.object(fwu, "time", clock), mock.patch.object(fb.time, "monotonic", clock.monotonic), \
                    mock.patch.object(fb.time, "sleep", clock.sleep), contextlib.redirect_stdout(io.StringIO()):
                Case(name).run(result)
            bench.ev.close()
        self.assertEqual(result.testsRun, 1)
        self.assertEqual(result.skipped, [])
        return "\n".join(t for _c, t in result.failures + result.errors), unit, bench

    def passes(self, name, **kw):
        bad, unit, bench = self.run_case(name, **kw)
        self.assertEqual(bad, "", f"{name} on a good unit")
        return unit, bench

    def test_every_case_the_model_covers_passes_on_a_good_unit(self):
        for name in ("test_cut_command", "test_cut_settings", "test_parser_stall", "test_lost_replies",
                     "test_link_kept_open", "test_refusals", "test_sensing", "test_drop_resume", "test_bad_crc",
                     "test_retries", "test_length_field", "test_offsets", "test_reply_crc"):
            for layout in (fwu.LAYOUT_AB, fwu.LAYOUT_COPY_INSTALL):
                with self.subTest(name, layout=layout):
                    _unit, bench = self.passes(name, layout=layout)
                    self.assertEqual(bench.resets, 0)

    def test_the_dev1645_fault_fails_every_cut_case(self):
        for name in ("test_cut_command", "test_cut_settings", "test_parser_stall"):
            with self.subTest(name):
                bad, unit, bench = self.run_case(name, stuck=True)
                self.assertRegex(bad, "no reply|answered nothing|reply cut short")
                self.assertNotIn("inconclusive", bad)
                self.assertGreater(bench.resets, 0, "a unit left stuck was not reset")
                self.assertEqual(unit.infomem, bytes(range(256)) * 128, "the settings were not put back")

    def test_cut_command_names_every_cut_point_that_failed(self):
        bad, _unit, _bench = self.run_case("test_cut_command", stuck=True)
        for point in ("data cut after 1", "data cut after 28", "abort cut after 1", "start cut after 8"):
            self.assertIn(point, bad)

    def test_a_link_that_never_dropped_is_inconclusive_not_a_pass(self):
        for name in ("test_cut_command", "test_parser_stall"):
            bad, _unit, _bench = self.run_case(name, blind=True)
            self.assertIn("inconclusive: the unit was not seen to notice the disconnect", bad, name)


if __name__ == "__main__":
    unittest.main(verbosity=1)
