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
    retries, and a whole update that survives all of it.

The simulated unit follows the document, not the firmware's C code, so these
tests check the host against the specification.
"""

import struct
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import serial  # noqa: F401
except ImportError:
    _serial = types.ModuleType("serial")
    _serial.Serial = object
    _serial.SerialException = type("SerialException", (OSError,), {})
    sys.modules["serial"] = _serial

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402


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
                 running=fwu.RUNNING_CONFIRMED, v=(1, 1, 30)):
    return struct.pack("<BBIBBHBB", session, result, offset, last, running, *v)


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
        self.assertEqual(st.next_offset, 48)    # status says: send 48 again
        rep = fwu.send_image(link, self.img, fwu.BT_BLOCK, resume=True)
        self.assertEqual(bytes(u.flash), self.img.data)
        self.assertEqual(rep.end_status.session, fwu.SESSION_VERIFIED)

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


if __name__ == "__main__":
    unittest.main(verbosity=1)
