#!/usr/bin/env python3
"""Unit tests for fwu_bench.py and the shape of test_fw_update.py, the DEV-1667
bench suite. Run: python "Extras/python_scripts/Firmware update/test_fw_update_bench_offline.py"
(no hardware). make -C Test/host test runs it too.

What is checked here, without a unit:
  - the status pages decoded as SHIMMER3R_FIRMWARE_UPDATE.md section 4 lays
    them out: the page header, records, a torn entry, the current page;
  - the replay of records into what each slot or area holds, for both layouts;
  - the boot-decision model against section 5, rule by rule, for both layouts;
  - the hand-off registers;
  - every invariant check, passing on a clean pair and failing on each fault;
  - the bench file and its --bench argument;
  - the suite: one test per item of the test architecture (G1 19, G3 14,
    G4 35, G5 8), the runs select what they should, and without a bench every
    case skips rather than fails.
"""

import contextlib
import io
import json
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
    _tools = types.ModuleType("serial.tools")
    _lp = types.ModuleType("serial.tools.list_ports")
    _lp.comports = lambda: []
    _tools.list_ports = _lp
    _serial.tools = _tools
    _serial.Serial = object
    _serial.SerialException = type("SerialException", (OSError,), {})
    sys.modules.update({"serial": _serial, "serial.tools": _tools, "serial.tools.list_ports": _lp})

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402
import fwu_bench as fb  # noqa: E402
import test_fw_update as suite  # noqa: E402

AB, CI = fwu.LAYOUT_AB, fwu.LAYOUT_COPY_INSTALL
OLD, NEW, OTHER = 0x11111111, 0x22222222, 0x33333333


def E(t, loc=0, count=0, crc=0, length=0x1000):
    return fb.make_entry(t, loc, count, crc, length)


def recs(layout, *entries):
    return fb.decode_records(fb.make_page(1, list(entries)), fb.make_page(None)).records


def img(loc, crc, layout=AB, version=(1, 1, 30), valid=True):
    return fb.FlashImage(fb.LOCATIONS[layout][loc], valid, version if valid else None, 0x1000 if valid else 0,
                         crc if valid else None, f"sha{crc:x}" if valid else "")


class ReadImage(unittest.TestCase):
    """Bench.read_image() on an image linked for the app slot, in each location of each layout."""

    def test_link_address(self):
        data = bytearray(b"\x5a" * 0x1000)
        head = [fwu.HEADER_MAGIC, 1, fwu.PRODUCT_SHIMMER3R, 1, 1, 32, len(data), 0, fwu.APP_ADDR, b""]
        struct.pack_into(fwu.HEADER_FMT, data, fwu.HEADER_OFFSET, *head)
        head[7] = fwu.image_crc(bytes(data))
        struct.pack_into(fwu.HEADER_FMT, data, fwu.HEADER_OFFSET, *head)
        for layout, valid in ((fwu.LAYOUT_COPY_INSTALL, {1: True, 2: True, 3: True}), (AB, {1: True, 2: False})):
            for loc, want in valid.items():
                b = types.SimpleNamespace(cfg=types.SimpleNamespace(layout=layout),
                                          read=lambda addr, n: bytes(data[:n]))
                got = fb.Bench.read_image(b, loc)
                self.assertEqual(got.valid, want, f"layout {layout}, {fb.LOCATION_NAMES[layout][loc]}: {got.text()}")


class ElfSymbol(unittest.TestCase):

    def elf(self, *symbols):
        names = b"\0" + b"".join(n + b"\0" for n, _ in symbols)
        table, at = b"\0" * 16, 1
        for n, value in symbols:
            table += struct.pack("<IIIBBH", at, value, 1, 1, 0, 5)
            at += len(n) + 1
        body = b"\x7fELF\x01\x01".ljust(32, b"\0") + struct.pack("<I", 52 + len(names) + len(table)) + bytes(10)
        body += struct.pack("<HHH", 40, 3, 0)
        sec = lambda *v: struct.pack("<10I", *v)
        return body + names + table + bytes(40) + sec(0, 3, 0, 0, 52, len(names), 0, 0, 0, 0) \
            + sec(0, 2, 0, 0, 52 + len(names), len(table), 1, 0, 4, 16)

    def test_address_by_name(self):
        e = self.elf((b"deferredReset", 0x200CA57C), (b"deferredResetX", 0x20000000))
        self.assertEqual(fb.elf_symbol(e, "deferredReset"), 0x200CA57C)
        with self.assertRaises(fwu.FwuError):
            fb.elf_symbol(e, "missing")
        with self.assertRaises(fwu.FwuError):
            fb.elf_symbol(self.elf((b"a", 1), (b"a", 2)), "a")
        with self.assertRaises(fwu.FwuError):
            fb.elf_symbol(b"no", "a")


class Pages(unittest.TestCase):

    def test_header_records_and_free(self):
        p = fb.decode_page(fwu.STATUS_PAGES[0], fb.make_page(7, [E(fb.ADOPT, 1, 0, OLD), E(fb.RESULT, 0, 1)]))
        self.assertEqual(p.seq, 7)
        self.assertEqual([r.type for r in p.records], [fb.ADOPT, fb.RESULT])
        self.assertEqual(p.records[0].crc, OLD)
        self.assertEqual(p.first_free, 6)
        self.assertEqual(p.free, fb.ENTRIES - 6)
        self.assertEqual(p.torn, [])

    def test_torn_entry_is_skipped_and_reported(self):
        bad = bytearray(E(fb.INSTALL, 2, 0, NEW))
        bad[13] ^= 0xFF
        p = fb.decode_page(fwu.STATUS_PAGES[0], fb.make_page(1, [E(fb.ADOPT, 1, 0, OLD), bytes(bad)]))
        self.assertEqual([r.type for r in p.records], [fb.ADOPT])
        self.assertEqual(p.torn, [4])
        self.assertEqual(p.first_free, 6)

    def test_one_bad_copy_changes_nothing(self):
        good = fb.make_page(7, [E(fb.ADOPT, 1, 0, OLD), E(fb.TRIAL, 2, 0, NEW)])
        want = fb.decode_page(fwu.STATUS_PAGES[0], good)
        for n in range(6):
            p = fb.decode_page(fwu.STATUS_PAGES[0], fb.damage(good, n))
            self.assertEqual((p.seq, p.records, p.first_free, p.torn), (7, want.records, 6, []), n)
            self.assertEqual(p.half, [n])
        both = fb.decode_page(fwu.STATUS_PAGES[0], fb.damage(fb.damage(good, 2), 3))
        self.assertEqual(([r.type for r in both.records], both.torn, both.half), ([fb.TRIAL], [2], []))
        # a cut between the two copies: the first is enough, and the pair is used up
        cut = good[:7 * fb.ENTRY] + b"\xff" * fb.ENTRY + good[8 * fb.ENTRY:]
        cut = cut[:6 * fb.ENTRY] + E(fb.CONFIRM, 2, 0, NEW) + cut[7 * fb.ENTRY:]
        p = fb.decode_page(fwu.STATUS_PAGES[0], cut)
        self.assertEqual((p.records[-1].type, p.half, p.first_free), (fb.CONFIRM, [7], 8))

    def test_erased_and_foreign_pages(self):
        blank = fb.decode_page(fwu.STATUS_PAGES[0], fb.make_page(None))
        self.assertIsNone(blank.seq)
        self.assertTrue(blank.blank)
        foreign = bytearray(fb.make_page(3))
        foreign[0] ^= 1
        foreign[fb.ENTRY] ^= 1
        p = fb.decode_page(fwu.STATUS_PAGES[1], bytes(foreign))
        self.assertIsNone(p.seq)
        self.assertFalse(p.blank)

    def test_higher_sequence_is_current(self):
        r = fb.decode_records(fb.make_page(4, [E(fb.ADOPT, 1, 0, OLD)]), fb.make_page(5, [E(fb.ADOPT, 2, 0, NEW)]))
        self.assertIs(r.current, r.pages[1])
        self.assertEqual(r.records[0].crc, NEW)
        r = fb.decode_records(fb.make_page(None), fb.make_page(None))
        self.assertIsNone(r.current)
        self.assertEqual(r.records, [])

    def test_wrong_size_refused(self):
        with self.assertRaises(ValueError):
            fb.decode_page(0, b"\xff" * 100)

    def test_text_names_types_by_layout(self):
        r = fb.decode_records(fb.make_page(1, [E(fb.REJECT, 2, 0, NEW)]), fb.make_page(None))
        self.assertIn("REJECT", r.text(AB))
        self.assertIn("INVALIDATE", r.text(CI))


AB_UPDATE = [E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, 0, NEW), E(fb.TRIAL, 2, 0, NEW),
             E(fb.ATTEMPT, 2, 1, NEW), E(fb.CONFIRM, 2, 0, NEW), E(fb.RESULT, 0, fwu.LAST_OK)]
CI_START = [E(fb.ADOPT, 1, 0, OLD), E(fb.BACKUP_START, 3, 0, OLD), E(fb.BACKUP_DONE, 3, 0, OLD)]
CI_UPDATE = CI_START + [E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, 0, NEW), E(fb.TRIAL, 2, 0, NEW),
                        E(fb.ATTEMPT, 2, 1, NEW), E(fb.CONFIRM, 2, 0, NEW), E(fb.RESULT, 0, fwu.LAST_OK)]


class ReplayAB(unittest.TestCase):

    def test_update_confirms_new_slot_and_keeps_fallback(self):
        rp = fb.replay(AB, recs(AB, *AB_UPDATE))
        self.assertEqual((rp.confirmed_loc, rp.confirmed_crc), (2, NEW))
        self.assertEqual(rp.locs[1].state, "fallback")
        self.assertEqual(rp.fallback(), 1)
        self.assertEqual(rp.last_result, fwu.LAST_OK)
        self.assertIsNone(rp.trial_loc)

    def test_failed_trial_rejects_and_old_stays(self):
        rp = fb.replay(AB, recs(AB, *AB_UPDATE[:5], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 2, 0, NEW),
                                E(fb.RESULT, 0, fwu.LAST_ROLLED_BACK)))
        self.assertEqual((rp.confirmed_loc, rp.confirmed_crc), (1, OLD))
        self.assertEqual(rp.locs[2].state, "rejected")
        self.assertTrue(rp.named(2, NEW))
        self.assertFalse(rp.named(2, OTHER))
        self.assertEqual(rp.last_result, fwu.LAST_ROLLED_BACK)

    def test_confirm_and_trial_failed_set_the_result_without_a_result_record(self):
        # Both layouts' shimmer_fwu_records.c: CONFIRM means succeeded and TRIAL_FAILED
        # rolled back; a RESULT record is written only for an abandoned update (or by
        # compaction). Seen on unit C, option 1, 10 Dec 2026: no RESULT after CONFIRM.
        rp = fb.replay(AB, recs(AB, *AB_UPDATE[:-1]))
        self.assertEqual(rp.last_result, fwu.LAST_OK)
        rp = fb.replay(AB, recs(AB, *AB_UPDATE[:5], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 2, 0, NEW)))
        self.assertEqual(rp.last_result, fwu.LAST_ROLLED_BACK)
        rp = fb.replay(CI, recs(CI, *CI_UPDATE[:-1]))
        self.assertEqual(rp.last_result, fwu.LAST_OK)
        rp = fb.replay(CI, recs(CI, *CI_UPDATE[:6], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 1, 0, NEW)))
        self.assertEqual(rp.last_result, fwu.LAST_ROLLED_BACK)
        rp = fb.replay(AB, recs(AB, E(fb.ADOPT, 1, 0, OLD)))
        self.assertEqual(rp.last_result, fwu.LAST_NONE, "an outside flash is not an update")

    def test_routes_from_option1_e2a8eac9(self):
        # SHIMMER3R_FIRMWARE_UPDATE.md §4.2 at common cc5da6c: INSTALL/TRIAL carry the route,
        # CONFIRM takes it, ADOPT count 3/4 is a new image from outside (succeeded), ROUTE in compaction.
        usb = [E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, fwu.ROUTE_USB, NEW),
               E(fb.TRIAL, 2, fwu.ROUTE_USB, NEW), E(fb.ATTEMPT, 2, 1, NEW), E(fb.CONFIRM, 2, 0, NEW)]
        rp = fb.replay(AB, recs(AB, *usb))
        self.assertEqual((rp.last_result, rp.last_route), (fwu.LAST_OK, fwu.ROUTE_USB))
        rp = fb.replay(AB, recs(AB, *usb, E(fb.ADOPT, 1, fwu.ROUTE_ST_BOOTLOADER, OTHER)))
        self.assertEqual((rp.last_result, rp.last_route, rp.confirmed_crc), (fwu.LAST_OK, fwu.ROUTE_ST_BOOTLOADER, OTHER))
        rp = fb.replay(AB, recs(AB, *usb[:5], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 2, 0, NEW)))
        self.assertEqual((rp.last_result, rp.last_route), (fwu.LAST_ROLLED_BACK, fwu.ROUTE_NONE),
                         "a failed trial does not change the route")
        rp = fb.replay(AB, recs(AB, E(fb.KNOWN, 2, 0, NEW), E(fb.ADOPT, 1, 0, OLD), E(fb.ROUTE, 0, fwu.ROUTE_DOCK, 0)))
        self.assertEqual((rp.last_result, rp.last_route), (fwu.LAST_NONE, fwu.ROUTE_DOCK), "ROUTE from compaction")
        self.assertIn("ROUTE", fb.decode_records(fb.make_page(1, [E(fb.ROUTE, 0, 4, 0)]), fb.make_page(None)).text(AB))

    def test_pending_install_and_trial(self):
        rp = fb.replay(AB, recs(AB, *AB_UPDATE[:3]))
        self.assertEqual((rp.install_loc, rp.install_crc), (2, NEW))
        rp = fb.replay(AB, recs(AB, *AB_UPDATE[:5]))
        self.assertEqual((rp.trial_loc, rp.trial_crc, rp.attempts), (2, NEW, 1))
        self.assertIsNone(rp.install_loc)


class ReplayCopyInstall(unittest.TestCase):

    def test_backup_then_update(self):
        rp = fb.replay(CI, recs(CI, *CI_UPDATE))
        self.assertEqual(rp.confirmed_crc, NEW)
        self.assertEqual(rp.locs[2].state, "copy")
        self.assertEqual(rp.copy_of_confirmed(), 2)
        # its copy names it too; the boot stage asks "is it the confirmed firmware" first
        self.assertTrue(rp.named(1, NEW))
        d = fb.predict(rp, {1: img(1, NEW, CI), 2: img(2, NEW, CI), 3: img(3, OLD, CI)}, False, True)
        self.assertEqual(d.action, "start")

    def test_adopt_supersedes_everything_before(self):
        rp = fb.replay(CI, recs(CI, *CI_UPDATE[:5], E(fb.ADOPT, 1, 0, OTHER)))
        self.assertEqual(rp.confirmed_crc, OTHER)
        self.assertIsNone(rp.install_loc)
        self.assertFalse(rp.named(1, NEW) or rp.named(1, OLD))
        self.assertIsNone(rp.copy_of_confirmed())

    def test_failed_trial_names_the_image(self):
        rp = fb.replay(CI, recs(CI, *CI_UPDATE[:6], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 1, 0, NEW)))
        self.assertEqual(rp.confirmed_crc, OLD)
        self.assertTrue(rp.named(1, NEW))
        self.assertEqual(rp.copy_of_confirmed(), 3)

    def test_an_unfinished_download_or_backup_names_nothing(self):
        rp = fb.replay(CI, recs(CI, E(fb.ADOPT, 1, 0, OLD), E(fb.BACKUP_START, 3, 0, OTHER), E(fb.DL_START, 2, 0, NEW)))
        self.assertFalse(rp.named(1, NEW) or rp.named(1, OTHER))
        rp = fb.replay(CI, recs(CI, E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, 0, NEW)))
        self.assertTrue(rp.named(1, NEW))

    def test_a_new_download_clears_the_last_result(self):
        rp = fb.replay(CI, recs(CI, *CI_UPDATE, E(fb.DL_START, 3, 0, OTHER)))
        self.assertEqual(rp.last_result, fwu.LAST_NONE)
        rp = fb.replay(CI, recs(CI, *CI_UPDATE, E(fb.DL_START, 3, 0, OTHER), E(fb.INVALIDATE, 3, 0, 0),
                                E(fb.RESULT, 0, fwu.LAST_ABANDONED)))
        self.assertEqual((rp.last_result, rp.locs[3].state), (fwu.LAST_ABANDONED, "empty"))

    def test_confirm_frees_the_old_copy_and_only_a_matching_trial_confirms(self):
        rp = fb.replay(CI, recs(CI, *CI_UPDATE))
        self.assertEqual(rp.locs[3].state, "empty")
        rp = fb.replay(CI, recs(CI, E(fb.TRIAL, 2, 0, NEW), E(fb.CONFIRM, 1, 0, OTHER)))
        self.assertIsNone(rp.confirmed_crc, "another image's CONFIRM during a trial")

    def test_one_lost_record(self):
        # SHIMMER3R_FIRMWARE_UPDATE.md 4.3 at common fca9b3b: any one record unreadable
        done = lambda *e: fb.replay(CI, recs(CI, *e))
        rp = done(E(fb.ADOPT, 1, 0, OLD), E(fb.CONFIRM, 1, 0, NEW))
        self.assertEqual((rp.confirmed_crc, rp.last_result), (NEW, fwu.LAST_OK), "CONFIRM without its TRIAL")
        rp = done(*CI_UPDATE[:5], E(fb.TRIAL_FAILED, 1, 0, NEW))
        self.assertEqual((rp.failed_trial_crc, rp.install_loc, rp.confirmed_crc), (NEW, None, OLD),
                         "TRIAL_FAILED without its TRIAL cancels the install")
        rp = done(*CI_UPDATE[:6], E(fb.ATTEMPT, 1, 1, NEW), E(fb.DL_START, 3, 0, OTHER))
        self.assertEqual((rp.confirmed_crc, rp.copy_of_confirmed()), (NEW, 2), "DL_START, the other area: confirmed")
        rp = done(*CI_UPDATE[:6], E(fb.ATTEMPT, 1, 2, NEW), E(fb.DL_START, 2, 0, OTHER))
        self.assertEqual((rp.confirmed_crc, rp.failed_trial_crc), (OLD, NEW), "DL_START, the trial's area: failed")
        rp = done(E(fb.ADOPT, 1, 0, OLD), E(fb.BACKUP_DONE, 3, 0, OLD))
        self.assertEqual(rp.copy_of_confirmed(), 3, "BACKUP_DONE without its BACKUP_START")

    def test_i4_judges_an_adopt_by_the_records_before_it(self):
        images = {1: img(1, NEW, CI), 2: img(2, 0, CI, valid=False), 3: img(3, 0, CI, valid=False)}
        before = snap([E(fb.ADOPT, 1, 0, OLD)], images, CI)
        dl = [E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW)]
        i4 = lambda *e: [x for x in fb.check_invariants(before, snap(list(e), images, CI), None, {1, 2, 3}) if x.startswith("I4")]
        self.assertEqual(i4(*dl, E(fb.ADOPT, 1, 0, NEW)), [], "a download never finished does not name its image")
        self.assertEqual(len(i4(*dl, E(fb.INSTALL, 2, 0, NEW), E(fb.ADOPT, 1, 0, NEW))), 1)


class PredictAB(unittest.TestCase):
    """Section 5 of the A/B document, rule by rule."""

    def rp(self, *entries):
        return fb.replay(AB, recs(AB, *entries))

    def test_st_bootloader_only_with_external_power(self):
        rp = self.rp(E(fb.ADOPT, 1, 0, OLD))
        imgs = {1: img(1, OLD), 2: img(2, 0, valid=False)}
        self.assertEqual(fb.predict(rp, imgs, True, True).action, "st_bootloader")
        d = fb.predict(rp, imgs, True, False)
        self.assertEqual((d.action, d.crc), ("start", OLD))

    def test_install_pending_starts_trial(self):
        d = fb.predict(self.rp(*AB_UPDATE[:3]), {1: img(1, OLD), 2: img(2, NEW)}, False, True)
        self.assertEqual((d.action, d.loc, d.crc), ("trial", 2, NEW))

    def test_install_whose_image_is_gone_is_not_tried(self):
        d = fb.predict(self.rp(*AB_UPDATE[:3]), {1: img(1, OLD), 2: img(2, OTHER)}, False, True)
        self.assertNotEqual(d.action, "trial")

    def test_trial_gets_two_starts(self):
        imgs = {1: img(1, OLD), 2: img(2, NEW)}
        self.assertEqual(fb.predict(self.rp(*AB_UPDATE[:5]), imgs, False, True).action, "trial")
        d = fb.predict(self.rp(*AB_UPDATE[:5], E(fb.ATTEMPT, 2, 2, NEW)), imgs, False, True)
        self.assertEqual((d.action, d.crc), ("start", OLD))

    def test_unnamed_valid_image_adopted_slot_a_first(self):
        d = fb.predict(self.rp(), {1: img(1, OLD), 2: img(2, NEW)}, False, True)
        self.assertEqual((d.action, d.loc), ("adopt", 1))
        d = fb.predict(self.rp(E(fb.ADOPT, 1, 0, OLD)), {1: img(1, OLD), 2: img(2, OTHER)}, False, True)
        self.assertEqual((d.action, d.loc, d.crc), ("adopt", 2, OTHER))

    def test_a_lost_confirm_does_not_roll_back(self):
        # common 229b607: on trial by the records, but its last start got healthy
        rp, imgs = self.rp(*AB_UPDATE[:5]), {1: img(1, OLD), 2: img(2, NEW)}
        d = fb.predict(rp, imgs, False, True, 0, 2)
        self.assertEqual((d.action, d.loc, d.crc), ("confirm", 2, NEW))
        self.assertEqual(fb.predict(rp, imgs, False, True, 0, 1).action, "trial")
        after = self.rp(*AB_UPDATE[:5], E(fb.DL_START, 1, 0, OTHER))    # refused on trial: so it was confirmed
        self.assertEqual((after.confirmed_loc, after.confirmed_crc, after.trial_loc), (2, NEW, None))
        self.assertEqual(after.locs[1].state, "downloading")

    def test_a_rejected_image_is_the_last_resort(self):
        rp = self.rp(*AB_UPDATE[:5], E(fb.TRIAL_FAILED, 2, 0, NEW))
        imgs = {1: img(1, 0, valid=False), 2: img(2, NEW)}
        self.assertEqual((lambda d: (d.action, d.loc))(fb.predict(rp, imgs, False, True)), ("adopt", 2))
        self.assertEqual(fb.predict(rp, imgs, False, True, 10).action, "st_bootloader")

    def test_handoff_healthy_trial(self):
        self.assertEqual(fb.Handoff(True, 0, 0, 0, fb.STARTED_TRIAL | 2).healthy_trial_loc, 2)
        self.assertIsNone(fb.Handoff(True, 0, 0, 1, fb.STARTED_TRIAL | 2).healthy_trial_loc)
        self.assertIsNone(fb.Handoff(True, 0, 0, 0, fb.ENTERED_ST_BOOTLOADER).healthy_trial_loc)

    def test_rejected_image_flashed_again_is_not_adopted(self):
        rp = self.rp(*AB_UPDATE[:5], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 2, 0, NEW))
        d = fb.predict(rp, {1: img(1, OLD), 2: img(2, NEW)}, False, True)
        self.assertEqual((d.action, d.crc), ("start", OLD))

    def test_damaged_confirmed_falls_back(self):
        d = fb.predict(self.rp(*AB_UPDATE), {1: img(1, OLD), 2: img(2, 0, valid=False)}, False, True)
        self.assertEqual((d.action, d.loc, d.crc), ("adopt", 1, OLD))

    def test_nothing_valid(self):
        imgs = {1: img(1, 0, valid=False), 2: img(2, 0, valid=False)}
        self.assertEqual(fb.predict(self.rp(), imgs, False, True).action, "st_bootloader")
        self.assertEqual(fb.predict(self.rp(), imgs, False, False).action, "stop")

    def test_boot_loop_goes_to_st_only_with_power(self):
        rp = self.rp(E(fb.ADOPT, 1, 0, OLD))
        imgs = {1: img(1, OLD), 2: img(2, 0, valid=False)}
        self.assertEqual(fb.predict(rp, imgs, False, True, 10).action, "st_bootloader")
        self.assertEqual(fb.predict(rp, imgs, False, False, 10).action, "start")
        self.assertEqual(fb.predict(rp, imgs, False, True, 9).action, "start")


class PredictCopyInstall(unittest.TestCase):

    def rp(self, *entries):
        return fb.replay(CI, recs(CI, *entries))

    def imgs(self, app, h1=None, h2=OLD):
        return {1: img(1, app, CI), 2: img(2, h1 or 0, CI, valid=h1 is not None), 3: img(3, h2 or 0, CI, valid=h2 is not None)}

    def test_install_needs_a_copy_of_the_confirmed_firmware(self):
        d = fb.predict(self.rp(*CI_UPDATE[:5]), self.imgs(OLD, NEW), False, True)
        self.assertEqual((d.action, d.crc), ("trial", NEW))
        no_copy = [E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, 0, NEW)]
        d = fb.predict(self.rp(*no_copy), self.imgs(OLD, NEW, None), False, True)
        self.assertEqual((d.action, d.crc), ("start", OLD))

    def test_failed_trial_restores(self):
        rp = self.rp(*CI_UPDATE[:6], E(fb.ATTEMPT, 2, 2, NEW))
        d = fb.predict(rp, self.imgs(NEW, NEW), False, True)
        self.assertEqual((d.action, d.loc, d.crc), ("restore", 3, OLD))

    def test_named_image_in_app_is_restored_over(self):
        rp = self.rp(*CI_UPDATE[:6], E(fb.ATTEMPT, 2, 2, NEW), E(fb.TRIAL_FAILED, 1, 0, NEW))
        d = fb.predict(rp, self.imgs(NEW, NEW), False, True)
        self.assertEqual((d.action, d.crc), ("restore", OLD))

    def test_unnamed_image_adopted(self):
        d = fb.predict(self.rp(*CI_START), self.imgs(OTHER), False, True)
        self.assertEqual((d.action, d.crc), ("adopt", OTHER))

    def test_an_outside_image_overrides_a_pending_install(self):
        d = fb.predict(self.rp(*CI_UPDATE[:5]), self.imgs(OTHER, NEW), False, True)
        self.assertEqual((d.action, d.crc), ("adopt", OTHER))

    def test_a_download_that_reads_back_wrong_is_not_installed(self):
        d = fb.predict(self.rp(*CI_UPDATE[:5]), self.imgs(OLD, OTHER), False, True)
        self.assertEqual((d.action, d.crc), ("start", OLD))

    def test_with_nothing_in_the_app_slot_the_download_is_installed(self):
        no_copy = [E(fb.ADOPT, 1, 0, OLD), E(fb.DL_START, 2, 0, NEW), E(fb.INSTALL, 2, 0, NEW)]
        imgs = {**self.imgs(OLD, NEW, None), 1: img(1, 0, CI, valid=False)}
        self.assertEqual((lambda d: (d.action, d.crc))(fb.predict(self.rp(*no_copy), imgs, False, True)), ("trial", NEW))

    def test_taken_back_restored_or_the_last_resort(self):
        act = lambda rp, imgs, **kw: (lambda d: (d.action, d.loc, d.crc))(fb.predict(rp, imgs, False, True, **kw))
        bad = img(1, 0, CI, valid=False)
        # its ADOPT is lost, and the backup still names it
        rp = self.rp(E(fb.BACKUP_START, 3, 0, OLD), E(fb.BACKUP_DONE, 3, 0, OLD))
        self.assertEqual(act(rp, self.imgs(OLD)), ("adopt", 1, OLD))
        self.assertEqual(act(rp, {**self.imgs(OLD), 1: bad}), ("restore", 3, OLD))
        # BACKUP_DONE is lost
        rp = self.rp(E(fb.ADOPT, 1, 0, OLD), E(fb.BACKUP_START, 3, 0, OLD))
        self.assertEqual(act(rp, {**self.imgs(OLD), 1: bad}), ("restore", 3, OLD))
        # a failed trial with no copy left
        rp = self.rp(E(fb.TRIAL, 2, 0, NEW), E(fb.TRIAL_FAILED, 1, 0, NEW))
        self.assertEqual(act(rp, self.imgs(NEW, None, None)), ("adopt", 1, NEW))
        self.assertEqual(act(rp, self.imgs(NEW, None, None), failed_starts=10)[0], "st_bootloader")

    def test_confirmed_starts(self):
        d = fb.predict(self.rp(*CI_UPDATE), self.imgs(NEW, NEW, OLD), False, False)
        self.assertEqual((d.action, d.crc), ("start", NEW))


class Handoff(unittest.TestCase):

    def block(self, cause, req, failed, check=None):
        magic = fb.HANDOFF_MAGIC
        c = (~(magic ^ cause ^ req ^ failed)) & 0xFFFFFFFF if check is None else check
        return struct.pack("<8I", magic, cause, req, failed, c, 0, 0, 0)

    def test_valid_block(self):
        h = fb.decode_handoff(self.block(fb.IWDG_FLAG | fb.PIN_FLAG, fb.REQUEST_ST_BOOTLOADER, 3))
        self.assertTrue(h.valid)
        self.assertTrue(h.st_requested)
        self.assertEqual(h.failed_starts, 3)
        self.assertEqual(set(h.causes), {"independent watchdog", "pin"})
        self.assertIn("requested", h.text())

    def test_entered_st_marker_is_word_5_outside_the_check(self):
        raw = bytearray(self.block(0, 0, 0)[:20]) + struct.pack("<3I", fb.ENTERED_ST_BOOTLOADER, 0, 0)
        h = fb.decode_handoff(bytes(raw))
        self.assertTrue(h.valid and h.st_entered_marker)
        self.assertIn("marker", h.text())
        self.assertFalse(fb.decode_handoff(self.block(0, 0, 0)).st_entered_marker)

    def test_status_reply_12_or_13_bytes(self):
        twelve = bytes.fromhex("00000000000000000100011e")
        self.assertIsNone(fwu.Status.parse(twelve).route)
        st = fwu.Status.parse(twelve + bytes([3]))
        self.assertEqual((st.route, st.version), (fwu.ROUTE_ST_BOOTLOADER, (1, 1, 30)))
        self.assertIn("ST's bootloader", st.text())
        with self.assertRaises(fwu.FwuError):
            fwu.Status.parse(twelve + b"\x00\x00")

    def test_route_disagreement_is_an_i8_failure(self):
        before = snap([E(fb.ADOPT, 1, 0, OLD)], {1: img(1, OLD), 2: img(2, 0, valid=False)})
        after = snap([E(fb.ADOPT, 1, 0, OLD), E(fb.ADOPT, 1, fwu.ROUTE_ST_BOOTLOADER, OTHER)],
                     {1: img(1, OTHER), 2: img(2, 0, valid=False)})
        ok = fwu.Status(0, 0, 0, fwu.LAST_OK, 0, (1, 1, 30), fwu.ROUTE_ST_BOOTLOADER)
        self.assertEqual(fb.check_invariants(before, after, ok, {1}), [])
        bad = fwu.Status(0, 0, 0, fwu.LAST_OK, 0, (1, 1, 30), fwu.ROUTE_DOCK)
        self.assertTrue(any("route" in x for x in fb.check_invariants(before, after, bad, {1})))

    def test_bad_check_reads_as_defaults(self):
        h = fb.decode_handoff(self.block(0, fb.REQUEST_ST_BOOTLOADER, 1, check=0))
        self.assertFalse(h.valid)
        self.assertFalse(h.st_requested)
        self.assertFalse(fb.decode_handoff(b"\x00" * 32).valid)


class SettingsFaults(unittest.TestCase):
    def test_marks_of_a_broken_page(self):
        good = bytearray(512)
        struct.pack_into("<H", good, 0, 640)
        good[187:199] = b"Shimmer_4C80"
        self.assertEqual(fb.settings_faults(bytes(good)), [])
        self.assertEqual(len(fb.settings_faults(b"\xff" * 512)), 5)
        for block in range(15):       # a save cut at any block up to the MAC leaves a mark
            cut = bytes(good[:block * 16]) + b"\xff" * (512 - block * 16)
            self.assertTrue(fb.settings_faults(cut), block)


class FakeSwdBench(fb.Bench):
    """A Bench whose ST-Link is a dict of 32-bit words: read() and the CLI's -w32 act on it."""

    def __init__(self, cfg=None):
        super().__init__(cfg or fb.BenchConfig(), quiet=True)
        self.mem = {}

    def read(self, addr, length):
        return b"".join(struct.pack("<I", self.mem.get(addr + i, 0)) for i in range(0, length, 4))

    def _cli(self, args, timeout_s=120):
        if "-w32" in args:
            i = args.index("-w32")
            self.mem[int(args[i + 1], 16)] = int(args[i + 2], 16)
        return ""

    def put_handoff(self, cause, req, failed, marker=0, w7=0):
        m = fb.HANDOFF_MAGIC
        for k, v in enumerate((m, cause, req, failed, (~(m ^ cause ^ req ^ failed)) & 0xFFFFFFFF,
                               marker, 0, w7)):
            self.mem[fb.HANDOFF_ADDR + 4 * k] = v


class HandoffArming(unittest.TestCase):
    """The armed hand-off block, and what a read after ST's DFU Go says ran (DEV-1316)."""

    def armed(self, marker=fb.ENTERED_ST_BOOTLOADER):
        b = FakeSwdBench()
        # as the boot stage leaves it when it enters ST's bootloader
        b.put_handoff(fb.PIN_FLAG | fb.SOFTWARE_FLAG, 0, 0, marker)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIn("(ok)", b.arm_handoff())
        return b

    def verdict(self, b):
        with contextlib.redirect_stdout(io.StringIO()):
            return b.handoff_verdict()

    def test_arming_clears_the_cause_keeps_the_marker_and_seals(self):
        b = self.armed()
        h = fb.decode_handoff(b.read(fb.HANDOFF_ADDR, fb.HANDOFF_SIZE))
        self.assertTrue(h.valid)
        self.assertEqual(h.reset_cause, 0)
        self.assertTrue(h.st_entered_marker, "the marker gives route 3: it must survive the arming")
        self.assertEqual(b.mem[fb.HANDOFF_ADDR + 28], fb.HANDOFF_ARMED)
        self.assertTrue(b.mem[fb.RCC_APB3ENR_ADDR] & (1 << 21) and b.mem[fb.PWR_DBPR_ADDR] & 1)

    def test_untouched_block_is_dev1316_the_boot_stage_never_ran(self):
        self.assertIn("did NOT run", self.verdict(self.armed()))

    def test_reset_first_then_a_slot(self):
        b = self.armed()
        b.put_handoff(fb.PIN_FLAG | fb.SOFTWARE_FLAG, 0, 1, 0, fb.HANDOFF_ARMED)
        self.assertIn("ran after the Go and started a slot", self.verdict(b))

    def test_no_reset_first_still_counts_as_ran(self):
        # e2a8eac9: no reset after the Go, so cause 0, but the start count and the check move
        b = self.armed(marker=0)
        b.put_handoff(0, 0, 1, 0, fb.HANDOFF_ARMED)
        self.assertIn("without a reset first", self.verdict(b))

    def test_back_into_st_bootloader(self):
        b = self.armed()
        b.put_handoff(fb.SOFTWARE_FLAG, 0, 0, fb.ENTERED_ST_BOOTLOADER, fb.HANDOFF_ARMED)
        b.mem[fb.HANDOFF_ADDR + 4] = fb.SOFTWARE_FLAG     # a different cause: not as armed
        self.assertIn("entered ST's bootloader again", self.verdict(b))

    def test_word_7_gone_means_the_backup_registers_were_cleared(self):
        b = self.armed()
        b.mem[fb.HANDOFF_ADDR + 28] = 0
        self.assertIn("cleared", self.verdict(b))


class Faults(unittest.TestCase):
    """The fault_injection build's backup register."""

    def test_struck_is_not_lost(self):
        b = FakeSwdBench()
        b.arm_fault(fb.FAULT_RESET, 5, 64)
        self.assertEqual((b.fault_state(), b.fault_word()), ("armed", 0xEC205040))
        b.mem[fb.FAULT_ADDR] |= 0x01000000       # as the firmware marks it
        self.assertEqual(b.fault_state(), "struck")
        b.clear_fault()
        self.assertEqual(b.fault_state(), "lost")


class ResetLoopProbe(unittest.TestCase):
    """Review finding 1's signature: PC in the boot stage, software resets, failedStarts flat."""

    def bench(self, pc, cause, failed):
        b = FakeSwdBench()
        b.put_handoff(cause, 0, failed)
        real = b._cli

        def cli(args, timeout_s=120):
            if "-coreReg" in args:
                return f"R0       = 0x00000000\nPC       = {pc:#010X}\nSP       = 0x20001000\n"
            return real(args, timeout_s)
        b._cli = cli
        return b

    def probe(self, b):
        with contextlib.redirect_stdout(io.StringIO()):
            return b.probe_reset_loop(samples=4, gap_s=0)

    def test_boot_stage_pc_software_cause_flat_count_is_a_loop(self):
        loop, text = self.probe(self.bench(0x080001A4, fb.SOFTWARE_FLAG, 0))
        self.assertTrue(loop, text)
        self.assertIn("boot-stage reset loop", text)

    def test_st_rom_is_not_a_loop(self):
        loop, _ = self.probe(self.bench(0x0BF924CC, fb.PIN_FLAG | fb.SOFTWARE_FLAG, 0))
        self.assertFalse(loop, "DEV-1316's PC in ST's ROM is not the boot-stage loop")

    def test_the_app_running_is_not_a_loop(self):
        loop, _ = self.probe(self.bench(0x0801234C, fb.SOFTWARE_FLAG, 1))
        self.assertFalse(loop)


class InfomemToWrite(unittest.TestCase):

    def test_blank_unit_gets_the_master_copy(self):
        with tempfile.TemporaryDirectory() as td:
            master = Path(td) / "m.bin"
            master.write_bytes(b"\x11" * fb.INFOMEM_SIZE)
            b = FakeSwdBench(fb.BenchConfig(infomem_master=str(master)))
            self.assertEqual(b.infomem_to_write(b"\xff" * fb.INFOMEM_SIZE), b"\x11" * fb.INFOMEM_SIZE)
            own = b"\x22" * fb.INFOMEM_SIZE
            self.assertEqual(b.infomem_to_write(own), own, "a unit's own infomem is kept")


def snap(entries, images, layout=AB, infomem=b"\x01" * 16, boot="boot"):
    return fb.Snapshot("t", layout, (fb.make_page(1, list(entries)), fb.make_page(None)), images,
                       boot_sha=boot, infomem=infomem)


def status(version=(1, 1, 30), last=fwu.LAST_OK, running=fwu.RUNNING_CONFIRMED, session=fwu.SESSION_IDLE):
    return fwu.Status(session, 0, 0, last, running, version)


class Invariants(unittest.TestCase):

    def setUp(self):
        self.imgs = {1: img(1, OLD), 2: img(2, NEW, version=(1, 1, 31))}
        self.before = snap(AB_UPDATE[:1], {1: img(1, OLD), 2: img(2, 0, valid=False)})
        self.after = snap(AB_UPDATE, self.imgs)
        self.st = status((1, 1, 31))

    def test_clean_update_passes(self):
        self.assertEqual(fb.check_invariants(self.before, self.after, self.st, {2}), [])

    def test_i1_not_settled(self):
        bad = fb.check_invariants(self.before, self.after, status((1, 1, 31), running=fwu.RUNNING_TRIAL), {2})
        self.assertTrue(any(b.startswith("I1") for b in bad), bad)
        self.assertEqual(fb.check_invariants(self.before, self.after, None, {2}, "st_bootloader")[:0], [])
        self.assertTrue(fb.check_invariants(self.before, self.after, None, {2}, "silent")[0].startswith("I1"))

    def test_i2_infomem_and_i3_boot(self):
        after = snap(AB_UPDATE, self.imgs, infomem=b"\x02" + b"\x01" * 15, boot="other")
        bad = fb.check_invariants(self.before, after, self.st, {2})
        self.assertTrue(any(b.startswith("I2") for b in bad))
        self.assertTrue(any(b.startswith("I3") for b in bad))
        self.assertEqual(fb.check_invariants(self.before, after, self.st, {2, "infomem", "boot"}), [])

    def test_i4_adopting_a_named_image(self):
        after = snap(AB_UPDATE[:3] + [E(fb.ADOPT, 2, 0, NEW), E(fb.RESULT, 0, 1)], self.imgs)
        bad = fb.check_invariants(self.before, after, self.st, {2})
        self.assertTrue(any(b.startswith("I4") for b in bad), bad)

    def test_i5_third_start(self):
        after = snap(AB_UPDATE[:5] + [E(fb.ATTEMPT, 2, 2, NEW), E(fb.ATTEMPT, 2, 3, NEW), E(fb.CONFIRM, 2, 0, NEW),
                                      E(fb.RESULT, 0, 1)], self.imgs)
        bad = fb.check_invariants(self.before, after, self.st, {2})
        self.assertTrue(any(b.startswith("I5") for b in bad), bad)

    def test_i6_confirmed_image_changed(self):
        before = snap(AB_UPDATE[:1], {1: img(1, OLD), 2: img(2, 0, valid=False)})
        changed = {1: fb.FlashImage(fwu.SLOT_A_ADDR, True, (1, 1, 30), 0x1000, OLD, "different"), 2: img(2, 0, valid=False)}
        bad = fb.check_invariants(before, snap(AB_UPDATE[:1] + [E(fb.RESULT, 0, 0)], changed), status(last=0), set())
        self.assertTrue(any(b.startswith("I6") for b in bad), bad)

    def test_i8_an_install_not_yet_done(self):
        images = {1: img(1, OLD, CI), 2: img(2, NEW, CI), 3: img(3, OLD, CI)}
        s = snap(CI_UPDATE[:5], images, CI)
        i8 = lambda last: [x for x in fb.check_invariants(s, s, status(last=last), {1, 2, 3}) if x.startswith("I8")]
        self.assertEqual(i8(fwu.LAST_PENDING), [])
        self.assertEqual(len(i8(fwu.LAST_NONE)), 1)

    def test_i7_torn_entries(self):
        torn = bytearray(E(fb.RESULT, 0, 1))
        torn[15] ^= 1
        mid = snap(AB_UPDATE[:3] + [bytes(torn)] + AB_UPDATE[3:], self.imgs)
        bad = fb.check_invariants(self.before, mid, self.st, {2})
        self.assertTrue(any(b.startswith("I7") and "not the last" in b for b in bad), bad)
        end = snap(AB_UPDATE + [bytes(torn)], self.imgs)
        self.assertEqual(fb.check_invariants(self.before, end, self.st, {2}), [])
        two = snap(AB_UPDATE + [bytes(torn), bytes(torn)], self.imgs)
        self.assertTrue(any("2 torn" in b for b in fb.check_invariants(self.before, two, self.st, {2})))

    def test_i8_status_disagrees(self):
        bad = fb.check_invariants(self.before, self.after, status((1, 1, 30)), {2})
        self.assertTrue(any(b.startswith("I8") for b in bad), bad)
        bad = fb.check_invariants(self.before, self.after, status((1, 1, 31), last=fwu.LAST_NONE), {2})
        self.assertTrue(any("last update" in b for b in bad), bad)

    def test_i12_untouched_area_changed(self):
        bad = fb.check_invariants(self.before, self.after, self.st, set())
        self.assertTrue(any(b.startswith("I12") for b in bad), bad)


class BenchFile(unittest.TestCase):

    def test_load_and_unknown_key(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "b.json"
            p.write_text(json.dumps({"usb_port": "COM7", "layout": 2, "attended": True,
                                     "test_builds": {"crash_loop": "x.hex"}, "comment": "ok"}), encoding="utf-8")
            cfg = fb.BenchConfig.load(p)
            self.assertEqual((cfg.usb_port, cfg.layout, cfg.attended), ("COM7", 2, True))
            b = fb.Bench(cfg, quiet=True)
            self.assertTrue(b.has("attended"))
            self.assertTrue(b.has("test_build:crash_loop"))
            self.assertFalse(b.has("test_build:hang_after_start"))
            self.assertFalse(b.has("classic"))
            p.write_text(json.dumps({"usb_prt": "COM7"}), encoding="utf-8")
            with self.assertRaises(ValueError):
                fb.BenchConfig.load(p)

    def test_example_file_loads(self):
        cfg = fb.BenchConfig.load(HERE / "fwu_bench.example.json")
        self.assertIn(cfg.layout, (1, 2))

    def test_bench_argument(self):
        path, rest = fb.bench_argv(["COM7", "--bench", "x.json", "-v"])
        self.assertEqual((str(path), rest), ("x.json", ["COM7", "-v"]))
        path, rest = fb.bench_argv(["--bench=y.json", "--run", "all"])
        self.assertEqual((str(path), rest), ("y.json", ["--run", "all"]))

    def test_battery_kinds(self):
        """none: USB-C out cuts the power, no battery cases; wired: no power cut."""
        want = {"none": (False, True, "unplug USB-C"),
                "wired": (True, False, "unplug USB-C AND pull the battery"),
                "removable": (True, True, "unplug USB-C AND pull the battery")}
        for kind, (battery, cut, words) in want.items():
            b = fb.Bench(fb.BenchConfig(battery=kind), quiet=True)
            self.assertEqual((b.has("battery"), b.has("power_cut"), b.cut_words), (battery, cut, words), kind)
        self.assertEqual(fb.BenchConfig().battery, "removable")

    def test_prompt_answer_file(self):
        """A stale answer is removed; the answer written after the prompt is returned."""
        import threading
        with tempfile.TemporaryDirectory() as td:
            ans = Path(td) / "answer.txt"
            ans.write_text("stale", encoding="utf-8")
            b = fb.Bench(fb.BenchConfig(attended=True, answer_file=str(ans)), quiet=True)
            threading.Timer(0.4, lambda: ans.write_text("y\n", encoding="utf-8")).start()
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertTrue(b.ask_yes("drive empty?"))
            self.assertFalse(ans.exists())

    def test_prompt_refused_unattended(self):
        with self.assertRaises(RuntimeError):
            fb.Bench(fb.BenchConfig(), quiet=True).prompt("unplug")


class SuiteShape(unittest.TestCase):

    def items(self):
        return [(cls, fn) for cls, _n, fn in suite.all_cases()]

    def test_one_test_per_item(self):
        names = [fn.item for cls, fn in self.items() if cls is not suite.G4BluetoothBle]
        self.assertEqual(len(names), len(set(names)), "an item twice")
        per = {g: sum(1 for n in names if n.startswith(f"fwu.{g}.")) for g in ("g1", "g3", "g4", "g5")}
        self.assertEqual(per, {"g1": 26, "g3": 25, "g4": 35, "g5": 8})
        ble = [fn.item for cls, fn in self.items() if cls is suite.G4BluetoothBle]
        self.assertEqual(sorted(ble), sorted(n for n in names if n.startswith("fwu.g4.")))

    def test_every_case_is_marked_and_documented(self):
        for cls, fn in self.items():
            self.assertTrue(fn.__doc__, fn.item)
            self.assertTrue(set(fn.how.replace(",", "")) <= set("APV"), fn.item)
            self.assertTrue(set(fn.layouts) <= {1, 2}, fn.item)

    def test_runs(self):
        def run(name):
            return {cls.item_name(fn) for cls, fn in self.items() if suite.selected(name, cls, fn)}
        self.assertEqual(run("first-pass"), suite.FIRST_PASS)
        self.assertTrue(all("@" in i or i in {f"fwu.g3.{x}" for x in ("capability", "update_both_ways", "refusals",
                                                                       "bad_images", "resume")} for i in run("bluetooth")))
        self.assertEqual(run("verdicts"), {"fwu.g1.vos", "fwu.g1.torn_record"})
        self.assertFalse(run("automated") & run("attended"))
        self.assertTrue(all(i.startswith(("fwu.g1.", "fwu.g3.", "fwu.g5.")) for i in run("automated") | run("attended")))
        self.assertEqual(len(run("all")), 94 + 35)
        self.assertEqual(run("bluetooth-unattended") | run("bluetooth-attended"), run("bluetooth"))
        self.assertFalse(run("bluetooth-unattended") & run("bluetooth-attended"))
        self.assertEqual({i for i in run("bluetooth-attended") if i.endswith("@classic")},
                         {f"fwu.g4.{x}@classic" for x in ("battery", "update_battery", "logging_battery", "power_cut")})
        # once per Bluetooth build: every G4 item and the whole option1/option2 list
        self.assertEqual({i for i in run("bluetooth-full") if "@" not in i}, suite.OPTION2)
        self.assertEqual({i for i in run("bluetooth-full") if "@" in i}, {i for i in run("bluetooth") if "@" in i})
        self.assertEqual(run("bluetooth-full-unattended") | run("bluetooth-full-attended"), run("bluetooth-full"))

    def test_option1_run_is_the_52(self):
        names = {fn.item for _cls, fn in self.items()}
        self.assertEqual(len(suite.OPTION1), 52)
        self.assertLessEqual(suite.OPTION1, names, "an OPTION1 item that is not a case")
        per = {g: sum(1 for n in suite.OPTION1 if n.startswith(f"fwu.{g}.")) for g in ("g1", "g3", "g4", "g5")}
        self.assertEqual(per, {"g1": 24, "g3": 21, "g4": 0, "g5": 7})
        sel = {cls.item_name(fn) for cls, fn in self.items() if suite.selected("option1", cls, fn)}
        self.assertEqual(sel, suite.OPTION1)
        unattended = {cls.item_name(fn) for cls, fn in self.items() if suite.selected("option1-unattended", cls, fn)}
        self.assertEqual(len(unattended), 38)
        self.assertTrue(all("P" not in fn.how for cls, fn in self.items() if cls.item_name(fn) in unattended))
        attended = {cls.item_name(fn) for cls, fn in self.items() if suite.selected("option1-attended", cls, fn)}
        self.assertEqual(len(attended), 14)
        self.assertEqual(attended | unattended, suite.OPTION1)

    def test_option2_run_is_the_same_52_and_its_own_four(self):
        run = lambda name: {cls.item_name(fn) for cls, fn in self.items() if suite.selected(name, cls, fn)}
        self.assertEqual(run("option2"), suite.OPTION1 | {"fwu.g3.busy_backup", "fwu.g1.reset_mid_copy",
                                                           "fwu.g3.bt_reconnect", "fwu.g3.held_reset_logging"})
        self.assertEqual((len(run("option2-unattended")), len(run("option2-attended"))), (41, 15))
        self.assertEqual(run("option2-unattended") | run("option2-attended"), run("option2"))
        by_item = {fn.item: fn for _cls, fn in self.items()}
        self.assertTrue(all(2 in by_item[i].layouts for i in suite.OPTION2), "an option 2 item that layout 2 skips")
        self.assertTrue(all(1 in by_item[i].layouts for i in suite.OPTION1), "an option 1 item that layout 1 skips")

    def test_without_a_bench_every_case_skips(self):
        suite.BenchCase.bench = None
        s = suite.build_suite("all", [])
        r = unittest.TextTestRunner(stream=io.StringIO(), resultclass=suite.BenchResult).run(s)
        self.assertEqual(len(r.skipped), s.countTestCases())
        self.assertTrue(r.wasSuccessful())
        self.assertEqual({row["outcome"] for row in r.rows}, {"skip"})

    def test_pattern(self):
        s = suite.build_suite("all", ["rollback"])
        self.assertEqual(s.countTestCases(), 4)   # g1 hang, g1 reset, g4 over Classic and BLE

    def test_list(self):
        text = suite.list_cases()
        self.assertIn("fwu.g4.padding@ble", text)
        self.assertEqual(len(text.splitlines()), 1 + 94 + 35)


class StLinkRead(unittest.TestCase):

    def bench(self, failures):
        b = fb.Bench(fb.BenchConfig(stlink_serial="S"), quiet=True)
        left = [failures]

        def cli(args, timeout_s=120):
            if left[0]:
                left[0] -= 1
                raise fwu.FwuError("Error: Data read failed")
            Path(args[-1]).write_bytes(b"\x5a" * int(args[-2]))
        b._cli = cli
        return b

    def test_a_failed_read_is_tried_again_and_counted(self):
        b = self.bench(2)
        with mock.patch.object(fb.time, "sleep"):
            self.assertEqual(b.read(0x083F8000, 1024), b"\x5a" * 1024)
        self.assertEqual(b.stlink_rereads, 2)

    def test_a_read_that_keeps_failing_is_an_error(self):
        b = self.bench(3)
        with mock.patch.object(fb.time, "sleep"), self.assertRaisesRegex(fwu.FwuError, "Data read failed"):
            b.read(0x083F8000, 1024)


class BenchFault(unittest.TestCase):

    def fault(self, classic=True, port=True, read=None):
        b = fb.Bench(fb.BenchConfig(bt_classic_port="COM54"), quiet=True)
        with mock.patch.object(fwu, "port_present", return_value=port), \
                mock.patch.object(b, "read", side_effect=read, return_value=bytes(12)):
            return b.bench_fault(classic)

    def test_a_good_bench(self):
        self.assertIsNone(self.fault())

    def test_pc_bluetooth_off(self):
        self.assertIn("the PC's Bluetooth is off", self.fault(port=False))
        self.assertIsNone(self.fault(classic=False, port=False), "a case without Bluetooth does not need it")

    def test_st_link_cable_off(self):
        self.assertIn("its cable is off", self.fault(read=fwu.FwuError("Voltage     : 0.00V\nError: Unable")))

    def test_another_st_link_error_is_left_to_the_case(self):
        self.assertIsNone(self.fault(read=fwu.FwuError("Voltage     : 3.29V\nError: Data read failed")))


class BluetoothHelpers(unittest.TestCase):

    def test_a_port_that_will_not_open_is_tried_again(self):
        b = fb.Bench(fb.BenchConfig(timeouts={"bt_open": 5.0}), quiet=True)
        left = [2]

        def open_port(link):
            if left[0]:
                left[0] -= 1
                raise OSError(1167, "the device is not connected")
            return "port"
        b._open_bt_port = open_port
        with mock.patch.object(fb.time, "sleep"):
            self.assertEqual(b._open_bt_retry("classic"), "port")
        self.assertEqual(b.bt_reopens, {"classic": 2})
        left[0] = 10 ** 9
        clock = iter(range(0, 1000, 2))
        with mock.patch.object(fb.time, "sleep"), mock.patch.object(fb.time, "monotonic", lambda: next(clock)):
            with self.assertRaises(OSError):
                b._open_bt_retry("classic")

    def test_connected_flag_is_byte_1_bit_0(self):
        b = fb.Bench(fb.BenchConfig(), quiet=True)
        for base in (0x20000100, 0x20000103):            # aligned, and across a word
            mem = {}
            b.symbol = lambda name, base=base: base
            b.read = lambda addr, n, mem=mem: bytes(mem.get(addr + i, 0) for i in range(n))
            mem[base] = 0xFF
            self.assertFalse(b.bt_connected())
            mem[base + 1] = 0x01
            self.assertTrue(b.bt_connected())

    def test_unittest_outcome(self):
        ok = "x ... ok\n\nRan 12 tests in 3.1s\n\nOK (skipped=2)\n"
        self.assertEqual(suite.unittest_outcome(ok), (12, 2, True))
        self.assertEqual(suite.unittest_outcome("Ran 3 tests in 1.0s\n\nFAILED (failures=1)\n"), (3, 0, False))
        # the port did not open: test_bt_cmds.py leaves with exit code 0 and no test run
        self.assertEqual(suite.unittest_outcome("Serial port exception.\n"), (0, 0, False))


if __name__ == "__main__":
    unittest.main()
