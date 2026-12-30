#!/usr/bin/env python3
"""Bench suite for the Shimmer3R firmware update and recovery (DEV-1667).

One unittest per case of the test architecture, section 7, named after its
item: G1 boot stage (DEV-1661), G3 USB update (DEV-1662), G4 Bluetooth update
(DEV-1178), G5 recovery through ST's bootloader (DEV-1663). The unit runs one
option at a time; the bench file says which build is loaded and what is wired.

  python test_fw_update.py COM7 --bench C:\\hil\\fwu-bench.json --run first-pass -v
  python test_fw_update.py --list

The COM port (the unit's USB-C port) comes first, as in the other on-device
suites; it overrides the bench file's usb_port. Runs (test architecture 8):

  first-pass   the ten items that show an option works at all (about an hour)
  automated    every item that needs no operator
  attended     every item that prompts the operator (USB, battery, SD, button)
  verdicts     fwu.g1.vos and fwu.g1.torn_record
  bluetooth    the G4 items, then the G3 first-pass items again (the USB
               regression on an option N + Bluetooth build). -unattended and
               -attended split it
  bluetooth-full  the G4 items and the whole option1/option2 list: once per
               option N + Bluetooth build. Also with -unattended, -attended
  all          everything the bench can run

-k PATTERN keeps the items whose name contains it (repeatable).

How each case judges the unit (test architecture 3): by what the firmware
reports, and by the flash read through the ST-Link, decoded on the PC. Both
must agree. fwu_bench.check_invariants() checks I1-I12 on the flash before and
after; the Bluetooth items add I13-I15 in their own asserts. Evidence for
every case goes to a folder per run under the bench file's evidence_root.

A case skips, and says why, when the bench lacks what it needs: the other
layout, an operator (attended: false), a test build, a baseline release, a
Bluetooth link, the dock, or a low battery. A case that leaves the unit outside
I1 is followed by recovery (fwu_bench.Bench.recover); if that fails, the run
stops and reports the unit out of service rather than failing what follows.

Written to the documents, before the firmware has been run on this bench:
SHIMMER3R_FIRMWARE_UPDATE.md (DEV-699, each option's copy) and
SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md (DEV-1178). Timings and the STM32 CLI's
output formats are to be confirmed at the first run.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import struct
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402
import fwu_bench as fb  # noqa: E402

TICKETS = {"g1": "DEV-1661", "g3": "DEV-1662", "g4": "DEV-1178", "g5": "DEV-1663"}
FIRST_PASS = {"fwu.g1.migrate", "fwu.g3.capability", "fwu.g3.update_both_ways", "fwu.g3.refusals",
              "fwu.g3.bad_images", "fwu.g3.resume", "fwu.g1.trial_ok", "fwu.g1.rollback_hang",
              "fwu.g5.cmd_0x09", "fwu.g1.outside_flash"}
USB_REGRESSION = {"fwu.g3.capability", "fwu.g3.update_both_ways", "fwu.g3.refusals",
                  "fwu.g3.bad_images", "fwu.g3.resume"}
# The cases that verify option 1's own code (boot stage, A/B slots, USB update, recovery):
# 37, agreed with the user on 10 Dec 2026 as the only ones to run until option 1 is
# settled; 38 from 16 Dec, when fwu.g3.logging was split and stream_during_update added;
# 42 from 22 Dec, when a review found two faults the 38 do not reach (the settings_* and
# bt_* reboot cases); 48 for the frozen builds of 22 Dec (the factory test under the watchdog,
# the restarts held for the USB drive, the module-restart limit, a record that will not write).
# Left out: Bluetooth OTA (G4, parked), and what does not test option 1's code (start-up time,
# timings, DEV-1316, option 2's own cases).
OPTION1 = {
    # G1 boot stage and A/B slots, the settings page, the factory test (24)
    "fwu.g1.trial_ok", "fwu.g1.rollback_hang", "fwu.g1.rollback_reset", "fwu.g1.trial_reset_once",
    "fwu.g1.trial_reset_twice", "fwu.g1.outside_flash", "fwu.g1.compaction", "fwu.g1.migrate",
    "fwu.g1.cut_download", "fwu.g1.cut_after_end", "fwu.g1.cut_switch", "fwu.g1.cut_trial",
    "fwu.g1.torn_record", "fwu.g1.vos", "fwu.g1.wdg_hang", "fwu.g1.wdg_debug", "fwu.g1.wdg_idle",
    "fwu.g1.settings_bad_block", "fwu.g1.settings_cut", "fwu.g1.damaged_copy", "fwu.g1.record_cut",
    "fwu.g1.wdg_factory", "fwu.g1.factory_bt_drop", "fwu.g1.factory_cable",
    # G3 USB update (21)
    "fwu.g3.capability", "fwu.g3.update_both_ways", "fwu.g3.same_version", "fwu.g3.refusals",
    "fwu.g3.bad_images", "fwu.g3.resume", "fwu.g3.repeat_block", "fwu.g3.abort_timeout", "fwu.g3.on_trial",
    "fwu.g3.logging", "fwu.g3.stream_during_update", "fwu.g3.no_sd", "fwu.g3.dock_and_usb",
    "fwu.g3.no_sd_stream", "fwu.g3.bt_reboot", "fwu.g3.bt_module_restart",
    "fwu.g3.bt_module_limit", "fwu.g3.drive_busy", "fwu.g3.record_failed",
    "fwu.g3.end_record_failed", "fwu.g3.cdc_stall",
    # G5 recovery (7)
    "fwu.g5.cmd_0x09", "fwu.g5.no_image", "fwu.g5.button", "fwu.g5.battery_no_dfu", "fwu.g5.boot_loop",
    "fwu.g5.consensys", "fwu.g5.dock_regression",
}
# Option 2 (copy-install) runs the same 52, and the four cases only its layout has: 56.
OPTION2 = OPTION1 | {"fwu.g3.busy_backup", "fwu.g1.reset_mid_copy", "fwu.g3.bt_reconnect",
                     "fwu.g3.held_reset_logging"}

# Bluetooth commands outside the update (BT_COMMUNICATION_PROTOCOL)
GET_FW_VERSION, FW_VERSION_RESPONSE = 0x2E, 0x2F
SET_INFOMEM = 0x8C                          # [length][offset, 2 bytes][length bytes]
START_LOGGING, STOP_LOGGING = 0x92, 0x93
START_STREAMING, STOP_STREAMING = 0x07, 0x20
GET_STATUS, INSTREAM_RESPONSE, STATUS_RESPONSE = 0x72, 0x8A, 0x71
STATUS_SENSING, STATUS_SD_LOGGING, STATUS_BT_STREAMING = 0x02, 0x08, 0x10   # status byte 0, section 5.3
BSL_DELAY_S = 30    # 0x09's delay in battery_no_dfu: time for an operator relayed through a chat
SET_FEATURE, FEATURE_REBOOT_ON_DISCONNECT = 0xB7, 2
SET_FACTORY_TEST = 0xA8
BATTERY_SETTLE_S = 60.0                     # copy-install: FWU_BATTERY_SETTLE_S after external power went
BT_NAMES = {fwu.BT_CAPABILITY: "capability", fwu.BT_START: "start", fwu.BT_DATA: "data", fwu.BT_END: "end",
            fwu.BT_ABORT: "abort", fwu.BT_STATUS: "status"}
FACTORY_LIMIT_S = 300                       # the watchdog is fed for at most this long in a factory test
BT_REBOOT_LIMIT = 2                         # restarts in a row for a Bluetooth module that keeps restarting
NAME_BYTE = 187                             # infomem: the first character of the unit's name
SD_SYNC_BYTE, SD_SYNC_BIT = 217, 0x04       # infomem: syncEnable (SHIMMER3_CONFIGURATION_INFOMEM.md)
DOCK_INFOMEM, DOCK_VER, DOCK_TEST = 0x06, 0x03, 0x0B   # dock properties / component (SHIMMER3_DOCK_PROTOCOL.md)


def case(item: str, how: str = "A", layouts=(1, 2), needs=(), start_state: bool = True):
    """Mark a test as a case of the architecture.

    how: A automated, P prompts the operator, V a verdict to record.
    needs: what the bench file must provide (fwu_bench.Bench.has)."""
    def deco(fn):
        fn.item, fn.how, fn.layouts, fn.needs, fn.start_state = item, how, tuple(layouts), tuple(needs), start_state
        return fn
    return deco


class BenchCase(unittest.TestCase):
    bench: fb.Bench | None = None
    LINK = "usb"

    # --- each case: what it needs, a known starting state, evidence --------------
    def setUp(self):
        b = self.bench
        if b is None:
            self.skipTest("no bench (run from main())")
        if b.out_of_service:
            self.skipTest(f"unit out of service: {b.out_of_service}")
        m = getattr(self, self._testMethodName)
        self.item = self.item_name(m)
        if b.cfg.layout not in m.layouts:
            self.skipTest(f"layout {m.layouts[0]} only; this build is layout {b.cfg.layout}")
        if "P" in m.how and not b.cfg.attended:
            self.skipTest("needs an operator: set attended in the bench file")
        for need in m.needs + self.link_needs():
            if not b.has(need):
                self.skipTest(f"the bench file has no {need}")
        b.ev.open_case(self.item.replace("@", "_at_"))
        b.say(f"--- {self.item}: {(m.__doc__ or '').strip().splitlines()[0]}")
        self.cap = None
        self.st0 = None
        fault = b.bench_fault("classic" in m.needs + self.link_needs())
        if fault:
            self.fail(f"BENCH, not the unit: {fault}")
        if m.start_state:
            self.start_state()
        self.before = b.snapshot("before")

    def tearDown(self):
        b = self.bench
        if b is None or b.out_of_service:
            return
        try:
            self.close_links()
            if not self.unit_ok():
                if not b.usb_present() and not b.dfu_present():
                    # no USB at all: record where the unit is before recovery changes it
                    # (DEV-1316 in ST's ROM, a boot-stage reset loop, or something else)
                    b.capture_stuck("teardown_no_usb")
                    b.probe_reset_loop()
                b.say("the unit is not back on the build under test: putting it back")
                if not self.go_back():
                    b.recover()
            b.wait_healthy()     # the next case starts with no start pending (boot-loop limit)
        except fb.UnitOutOfService as e:
            b.say(f"UNIT OUT OF SERVICE: {e}")
        except Exception as e:   # noqa: BLE001 - recovery must not hide the case's own result
            b.say(f"recovery step failed: {e}")
            try:
                b.recover()
            except fb.UnitOutOfService as e2:
                b.say(f"UNIT OUT OF SERVICE: {e2}")

    @classmethod
    def item_name(cls, m) -> str:
        return m.item

    def link_needs(self) -> tuple:
        return ()

    def close_links(self):
        pass

    def start_state(self):
        """The build under test, confirmed, idle (test architecture 8)."""
        b = self.bench
        if not b.in_known_state():
            b.say("starting state wrong: restoring the build under test")
            b.restore_release()
        self.cap = b.capability()
        self.st0 = b.status()
        self.assertIsNotNone(self.cap, "the unit has no boot stage")
        self.assertEqual(self.cap.layout, b.cfg.layout, "the unit's layout is not the bench file's")

    def unit_ok(self) -> bool:
        return self.bench.in_known_state()

    def go_back(self) -> bool:
        """Back to the release over USB when the unit runs another good version."""
        b = self.bench
        st = b.try_status()
        if st is None or st.running != fwu.RUNNING_CONFIRMED:
            return False
        try:
            if st.session != fwu.SESSION_IDLE:
                with b.usb() as d:
                    fwu.FwuLink(d).abort()
            cap = b.capability()
            self.update_usb(b.release_for(cap), allow_older=True, record=False)
            return b.in_known_state()
        except (fwu.FwuError, fwu.DockError, OSError) as e:
            b.say(f"update back failed: {e}")
            return False

    # --- helpers ---------------------------------------------------------------------
    def newer(self, cap=None) -> fwu.Image:
        return fwu.bumped(self.bench.release_for(cap or self.cap))

    def target_locs(self, cap=None) -> set:
        """What an update may write: A/B the other slot; copy-install the app slot and both areas."""
        cap = cap or self.cap
        if cap.layout == fwu.LAYOUT_AB:
            return {2 if cap.running_slot == 1 else 1}
        return {1, 2, 3}

    def update_usb(self, img: fwu.Image, allow_older: bool = False, record: bool = True,
                   want_version=None) -> tuple[fwu.SendReport, fwu.Outcome]:
        b = self.bench
        with b.usb() as d:
            rep = fwu.send_image(fwu.FwuLink(d), img, fb.BLOCK_USB, allow_older)
            t_end = time.monotonic()
        out = b.wait_settled(want_version or img.version, t_end)
        if record:
            self.record_timing("usb", rep, out)
        return rep, out

    def record_timing(self, link: str, rep: fwu.SendReport, out: fwu.Outcome | None, **extra):
        row = {"item": self.item, "link": link, "layout": self.bench.cfg.layout, "bytes": rep.bytes_sent,
               "blocks": rep.blocks, "transfer_s": round(rep.transfer_s, 2), "rate_Bps": round(rep.rate_bps),
               "busy_s": round(rep.busy_s, 2),
               "offline_s": round(out.offline_s, 1) if out and out.offline_s is not None else None,
               "settle_s": round(out.settle_s, 1) if out else None, **extra}
        self.bench.timings.append(row)
        self.bench.ev.log("timing", **row)

    def assert_invariants(self, status: fwu.Status | None, changed=frozenset(), unit_state="running",
                          tag="after") -> fb.Snapshot:
        after = self.bench.snapshot(tag)
        bad = fb.check_invariants(self.before, after, status, set(changed), unit_state)
        self.bench.ev.log("invariants", tag=tag, failed=bad)
        self.assertEqual(bad, [], "invariants failed:\n  " + "\n  ".join(bad))
        return after

    def assert_settled(self, out: fwu.Outcome, version, last=None):
        st = out.status
        self.assertTrue(out.confirmed, f"not settled on a confirmed image: {st.text()}")
        self.assertEqual(st.version, version, f"running v{fwu.version_text(st.version)}, "
                                              f"expected v{fwu.version_text(version)}")
        if last is not None:
            self.assertEqual(st.last_update, last, f"last update {fwu.LAST_NAMES.get(st.last_update)}, "
                                                   f"expected {fwu.LAST_NAMES.get(last)}")

    def assert_result(self, st: fwu.Status, result: int, what: str = ""):
        self.assertEqual(st.result, result, f"{what}: got {fwu.RESULTS.get(st.result, st.result)}, "
                                            f"expected {fwu.RESULTS.get(result, result)} ({st.text()})")

    def assert_refused(self, fn, results, what: str) -> fwu.Status:
        """fn() must raise FwuError carrying a status with one of `results`."""
        results = (results,) if isinstance(results, int) else tuple(results)
        with self.assertRaises(fwu.FwuError, msg=f"{what}: accepted") as cm:
            fn()
        st = cm.exception.status
        self.assertIsNotNone(st, f"{what}: refused without a status: {cm.exception}")
        self.assertIn(st.result, results, f"{what}: {st.text()}")
        return st

    def records_of(self, snap: fb.Snapshot, crc: int) -> list[int]:
        return [r.type for r in snap.records.records if r.crc == crc]

    def check(self, ok: bool, msg: str) -> None:
        """Behaviour added in the review rounds: option 1 from fw a69a34b1 / common 06762ba,
        option 2 from fw 0d046394 / common 1b53f86. The boot stage resets first when jumped to;
        0x09 and the button hold are ignored on battery; Start and Abort after End answer busy.
        (Until 22 Dec 2026 option 2 lacked it, and these were only noted there.)"""
        self.assertTrue(ok, msg)

    def assert_reset_after_jump(self, dev1316_before: int) -> None:
        """Left ST's bootloader by its Go (DFU leave): the boot stage was jumped to, so it
        resets first and records a software reset, not 'none' (a69a34b1)."""
        b = self.bench
        h = b.handoff()
        b.say(f"hand-off after leaving ST's bootloader: {h.text()}")
        b.ev.log("jump_reset", cause=h.reset_cause, causes=h.causes)
        if len(b.dev1316) > dev1316_before:
            b.say("ST's bootloader was left by an ST-Link reset (DEV-1316): no jump to check")
            return
        self.check(h.valid and bool(h.reset_cause & fb.SOFTWARE_FLAG),
                   f"after ST's Go the boot stage did not reset first: {h.text()}")

    def assert_back_after_dfu(self, tag: str) -> None:
        """Back on USB after ST's DFU left by Go. If not, capture where the unit is first, then:

        - DEV-1316, ST's ROM lost the jump before any of our code ran: no USB presence, OTG
          GAHBCFG 0 with DCTL.SDIS set (the ROM stopped its USB for the leave), and the armed
          hand-off untouched. Counted as DEV-1316, recovered by an ST-Link reset, and the case
          carries on: its own checks then assert the written image was adopted.
        - Anything else (ST's DFU listed again, USB left on, or the boot stage ran) is an
          option 1 failure, and the case fails."""
        b = self.bench
        if b.wait_usb(True):
            b.handoff_verdict()
            return
        b.capture_stuck(f"not_back_{tag}")
        verdict = b.handoff_verdict()
        gahbcfg = struct.unpack("<I", b.read(fb.OTG_BASE + 0x008, 4))[0]
        dctl = struct.unpack("<I", b.read(fb.OTG_BASE + 0x804, 4))[0]
        otg = f"OTG GAHBCFG {gahbcfg:#010x}, DCTL {dctl:#010x}"
        dev1316 = (not b.dfu_present() and gahbcfg == 0 and dctl & 0x2
                   and "did NOT run" in verdict)
        if not dev1316:
            _, loop = b.probe_reset_loop()
            self.fail(f"{tag}: not back on USB after the DFU Go, and not DEV-1316's signature "
                      f"(an option 1 failure); {otg}; {verdict}; {loop} (see capture_not_back_{tag}.txt)")
        event = {"case": tag, "form": "lost jump: no USB, GAHBCFG 0, SDIS set, boot stage not run",
                 "otg": otg, "verdict": verdict, "t": time.time()}
        b.say(f"DEV-1316 (no USB presence after Go) in {tag}: ST-Link reset")
        b.hard_reset()
        event["recovered"] = b.wait_usb(True)
        b.dev1316.append(event)
        b.ev.log("dev1316", **event)
        self.assertTrue(event["recovered"], f"{tag}: not back on USB after the DFU flash, nor after an "
                                            f"ST-Link reset; {verdict}")

    def pin_reset_settled(self) -> None:
        """An ST-Link reset and a settled unit, so the hand-off reset cause reads 'pin'
        until the next reset: a later software reset shows."""
        b = self.bench
        t = time.monotonic()
        b.hard_reset()
        b.wait_settled(self.st0.version if self.st0 else None, t)
        h = b.handoff()
        self.assertTrue(h.valid and h.reset_cause & fb.PIN_FLAG, f"no pin reset recorded: {h.text()}")

    def assert_no_reset_since_pin(self, what: str) -> None:
        h = self.bench.handoff()
        self.bench.say(f"hand-off: {h.text()}")
        self.check(h.valid and bool(h.reset_cause & fb.PIN_FLAG) and not h.reset_cause & fb.SOFTWARE_FLAG,
                   f"{what}: the unit reset (it must carry on): {h.text()}")

    def _abort_answered(self) -> None:
        """Abort with a reboot held by the session: the answer must arrive before the reboot. It was
        lost on unit E, option 2 fw 406b0bae (23 Dec 2026). A failure here does not end the case:
        the reboot itself is still checked."""
        with self.subTest(step="the answer to Abort"), self.bench.usb() as d:
            self.assert_result(fwu.FwuLink(d).abort(), fwu.OK, "Abort with a reboot held")

    def _wait_software_reset(self, timeout_s: float) -> float | None:
        """Seconds until the hand-off shows a software reset (none since the pin reset), or None."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            try:
                _, h = self.bench.handoff_clocked()
                if h.valid and h.reset_cause & fb.SOFTWARE_FLAG:
                    return time.monotonic() - t0
            except fwu.FwuError:
                pass
            time.sleep(1.0)
        return None

    def _bt_ready(self, timeout_s: float = 90.0):
        """The Classic port open and answering: the module takes a while after a reset."""
        import serial
        end = time.monotonic() + timeout_s
        while True:
            bt = None
            try:
                bt = serial.Serial(self.bench.cfg.bt_classic_port, 1000000, timeout=3.0)
                self.bt_status0(bt)
                return bt
            except (OSError, AssertionError) as e:
                if bt is not None:
                    bt.close()
                if time.monotonic() > end:
                    self.fail(f"no Bluetooth connection: {e}")
                time.sleep(3.0)

    @staticmethod
    def bt_status0(bt) -> int:
        """Status byte 0 over Bluetooth: [ACK][0x8A][0x71][byte 0]... (section 5.3)."""
        bt.reset_input_buffer()
        bt.write(bytes([GET_STATUS]))
        got = b""
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            got += bt.read(bt.in_waiting or 1)
            i = got.find(bytes([fwu.BT_ACK, INSTREAM_RESPONSE, STATUS_RESPONSE]))
            if i >= 0 and len(got) > i + 3:
                return got[i + 3]
        raise AssertionError(f"no status reply over Bluetooth ({got.hex()})")

    def _fault_build(self) -> None:
        """The fault_injection test build up, settled and noted as the starting state."""
        b = self.bench
        b.flash_file(b.cfg.test_builds["fault_injection"])
        b.hard_reset()
        self.assertTrue(b.wait_usb(True), "the fault_injection build did not come up")
        b.wait_settled()
        self.cap, self.st0 = b.capability(), b.status()

    def wait_on_trial(self, timeout_s: float = 60.0) -> fwu.Status:
        """After End: the port gone, back, and the status saying on trial."""
        b = self.bench
        b.wait_usb(False, b.timeouts["port_gone"])
        end = time.monotonic() + timeout_s + b.timeouts["back"]
        while time.monotonic() < end:
            st = b.try_status()
            if st is not None and st.running == fwu.RUNNING_TRIAL:
                return st
            time.sleep(0.5)
        self.fail("the new image never showed on trial")

    def send_no_end(self, img, allow_older=False, stop_after=None) -> fwu.SendReport:
        with self.bench.usb() as d:
            return fwu.send_image(fwu.FwuLink(d), img, fb.BLOCK_USB, allow_older, stop_after=stop_after, end=False)

    def end_usb(self) -> fwu.Status:
        with self.bench.usb() as d:
            st = fwu.FwuLink(d).end()
        self.assert_result(st, fwu.OK, "End")
        return st

    def check_model(self, snap: fb.Snapshot, external_power: bool = True) -> fb.Decision:
        d = fb.predict(snap.replay, snap.images, snap.handoff.st_requested, external_power,
                       snap.handoff.failed_starts, snap.handoff.healthy_trial_loc)
        self.bench.ev.log("model", decision=d.text())
        self.bench.say(f"model: next reset -> {d.text()}")
        return d

    def assert_runs(self, crc: int, what: str):
        """The image with this CRC is what runs now (status version, flash header)."""
        b = self.bench
        st = b.status()
        imgs = [im for im in b.snapshot("runs", full=False).images.values() if im.valid and im.crc == crc]
        self.assertTrue(imgs, f"{what}: no valid image with CRC {crc:#010x} in flash")
        self.assertEqual(st.version, imgs[0].version, f"{what}: running v{fwu.version_text(st.version)}, "
                                                      f"the image with CRC {crc:#010x} is v{fwu.version_text(imgs[0].version)}")


# =====================================================================================
class G1BootStage(BenchCase):
    """G1 boot stage (DEV-1661)."""

    @case("fwu.g1.migrate", needs=("baseline",), start_state=False)
    def test_migrate(self):
        """Combined hex through ST's DFU onto a unit without a boot stage."""
        b = self.bench
        b.flash_clean(b.cfg.baseline_hex)
        self.assertTrue(b.wait_usb(True), "the release without a boot stage did not come up on USB")
        time.sleep(3.0)
        self.assertIsNone(b.capability(), "a release from before the boot stage answered capability")
        # what the boot stage will find after the DFU flash: SWD flashes and the old firmware
        # leave the backup registers alone (a request or a start count left here would explain
        # a boot stage that enters ST's bootloader with no record written)
        raw, h = b.handoff_clocked()
        b.say(f"hand-off before 0x09: {h.text()} [{raw}]")
        b.ev.log("handoff_before_0x09", raw=raw, text=h.text())
        b.enter_st_bootloader(1)
        self.assertTrue(b.wait_dfu(True), "ST's DFU did not appear after 0x09")
        n1316 = len(b.dev1316)
        b.arm_handoff()
        b.dfu_flash(b.cfg.release_hex)
        self.assert_back_after_dfu("migrate")
        out = b.wait_settled()
        cap = b.capability()
        self.assertIsNotNone(cap, "no capability after migrating")
        self.assertEqual(cap.layout, b.cfg.layout)
        self.assert_settled(out, b.release_version)
        # option 1: ST's Go jumps into the boot stage, which resets once first (undocked)
        self.assert_reset_after_jump(n1316)
        self.assert_invariants(out.status, changed={"boot", 1, 2, 3})
        if out.status.route is not None:
            # The old firmware entered ST's bootloader itself, so the boot stage left no marker:
            # the route reads as the dock (option 1 §4.2: no marker = dock).
            b.say(f"after migration: last update {fwu.LAST_NAMES.get(out.status.last_update)}, "
                  f"route {fwu.ROUTE_NAMES.get(out.status.route)}")

    @case("fwu.g1.startup_time")
    def test_startup_time(self):
        """Reset to CDC back, and reset to the healthy point."""
        b = self.bench
        b.hard_reset()
        t0 = time.monotonic()
        b.wait_usb(False, 3.0)
        self.assertTrue(b.wait_usb(True), "not back on USB after a reset")
        t_cdc = time.monotonic() - t0
        seen_start, t_healthy = False, None
        while time.monotonic() - t0 < 90:
            h = b.handoff()
            if h.valid and h.failed_starts >= 1:
                seen_start = True
            elif h.valid and h.failed_starts == 0 and seen_start:
                t_healthy = time.monotonic() - t0
                break
            time.sleep(0.5)
        figures = {"reset_to_cdc_s": round(t_cdc, 1), "reset_to_healthy_s": t_healthy and round(t_healthy, 1),
                   "start_count_seen": seen_start}
        b.ev.save("startup_time.json", json.dumps(figures, indent=2))
        b.say(f"start-up: {figures}")
        self.assertIsNotNone(t_healthy, "never saw the start count set and then cleared at the healthy point")

    @case("fwu.g1.vos", how="A,V")
    def test_vos(self):
        """Boot-stage flash writes at its voltage setting: 20 updates, records read back each time."""
        b = self.bench
        written = []
        for n in range(20):
            cap = b.capability()
            img = self.newer(cap) if n % 2 == 0 else b.release_for(cap)
            _, out = self.update_usb(img, allow_older=n % 2 == 1)
            self.assert_settled(out, img.version, fwu.LAST_OK)
            rec = b.read_records()
            rp = fb.replay(b.cfg.layout, rec.records)
            ok = rec.current is not None and not rec.current.torn and rp.confirmed_crc == img.crc
            written.append({"update": n + 1, "records": len(rec.records), "torn": rec.current.torn if rec.current else None,
                            "confirmed_matches": rp.confirmed_crc == img.crc})
            self.assertTrue(ok, f"update {n + 1}: records not as written:\n{rec.text(b.cfg.layout)}")
        verdict = {"item": self.item, "updates": len(written), "all_records_written_and_readable": True,
                   "verdict": "boot-stage writes at its own voltage setting held for 20 updates; "
                              "switching to the firmware's setting (decided 3 Dec) is still to be confirmed"}
        b.ev.save("verdict.json", json.dumps({**verdict, "per_update": written}, indent=2))

    @case("fwu.g1.torn_record", how="P,V", needs=("power_cut",))
    def test_torn_record(self):
        """Battery pulled at End, when the install record is written; 10 times. Torn records skipped."""
        b = self.bench
        seen = []
        for n in range(10):
            cap = b.capability()
            img = self.newer(cap) if n % 2 == 0 else b.release_for(cap)
            self.send_no_end(img, allow_older=n % 2 == 1)
            b.prompt(f"Cut {n + 1}/10. Press Enter, and as soon as NOW appears {b.cut_words}.")
            with b.usb() as d:
                fwu.FwuLink(d).end()
            print("\n>>> NOW <<<\n", flush=True)
            b.ev.log("cut", step="End answered: install record written")
            b.prompt(b.restore_words)
            self.assertTrue(b.wait_usb(True), "the unit did not come back")
            out = b.wait_settled()
            rec = b.read_records()
            h = b.handoff()
            seen.append({"pull": n + 1, "torn": rec.current.torn if rec.current else None,
                         "running": fwu.version_text(out.status.version), "reset_cause": h.causes})
            self.assertTrue(out.confirmed, f"pull {n + 1}: not settled: {out.status.text()}")
            bad = fb.check_invariants(self.before, b.snapshot(f"pull{n + 1}"), out.status, {1, 2, 3})
            self.assertEqual([x for x in bad if x.startswith(("I4", "I5", "I7", "I8"))], [], f"pull {n + 1}")
        b.ev.save("verdict.json", json.dumps({"item": self.item, "pulls": seen,
                                              "verdict": "record whether any pull tore a record, and the "
                                                         "reset causes seen (NMI vs fault)"}, indent=2))

    @case("fwu.g1.wdg_idle", how="P", needs=("classic", "battery"))
    def test_wdg_idle(self):
        """Undocked and idle for 5 minutes, Bluetooth connected: the link never drops."""
        # The idle time is the bench file's timeouts.wdg_idle_s (default 300). The shortest
        # that still means something is 90 s: the 10 s watchdog nine times over, and one of
        # the battery checks that run every 60 s undocked (BATT_INTERVAL_SECS_UNDOCKED).
        import serial
        b = self.bench
        idle_s = float(b.timeouts.get("wdg_idle_s", 300.0))
        self.assertGreaterEqual(idle_s, 90.0, "wdg_idle_s under 90 s misses the 60 s battery check")
        b.prompt("Unplug the USB-C cable (the unit runs on its battery).")
        p = serial.Serial(b.cfg.bt_classic_port, 1000000, timeout=3.0)
        try:
            p.write(bytes([GET_FW_VERSION]))
            self.assertEqual(p.read(1), bytes([fwu.BT_ACK]), "no ACK at the start")
            p.read(64)
            b.say(f"idle for {idle_s:.0f} s with the Bluetooth link up")
            time.sleep(idle_s)
            p.reset_input_buffer()
            p.write(bytes([GET_FW_VERSION]))
            self.assertEqual(p.read(1), bytes([fwu.BT_ACK]), "the link dropped, or the unit reset, while idle")
        finally:
            p.close()
            b.prompt("Plug the USB-C cable back in.")
        h = b.handoff()
        self.assertNotIn("independent watchdog", h.causes, f"watchdog reset while idle: {h.text()}")

    @case("fwu.g1.wdg_hang", needs=("test_build:hang_after_start",), start_state=False)
    def test_wdg_hang(self):
        """Firmware hang after start-up (test build): reset in about 10 s by the watchdog."""
        b = self.bench
        b.flash_file(b.cfg.test_builds["hang_after_start"])
        b.hard_reset()
        time.sleep(40.0)
        h = b.handoff()
        self.assertTrue(h.valid, "no hand-off block")
        self.assertIn("independent watchdog", h.causes, f"reset cause: {h.text()}")

    @case("fwu.g1.wdg_factory")
    def test_wdg_factory(self):
        """Full factory test, suites MAIN and LEDS: 'Overall Result' with no reset."""
        b = self.bench
        h0 = b.handoff()
        results = {}
        for suite, prop in (("MAIN", 0), ("LEDS", 1)):
            d = fwu.DockSerial(b.cfg.usb_port, timeout_s=5.0)
            try:
                d.ser.write(fwu.frame(fwu.CMD_SET, DOCK_TEST, prop))
                lines, end = [], time.monotonic() + 300
                while time.monotonic() < end:
                    line = d.ser.readline().decode("utf-8", "replace")
                    lines.append(line)
                    if "TEST END" in line:
                        break
            finally:
                d.close()
            text = "".join(lines)
            b.ev.save(f"factory_{suite}.txt", text)
            # Ran to the end without a reset: TEST END arrives. Only MAIN prints an "Overall
            # Result" line; LEDS does not (first bench run, 10 Dec 2026). Its PASS/FAIL is
            # recorded, not asserted: it covers the board and the test rig, not the update.
            self.assertTrue(any("TEST END" in ln for ln in lines), f"{suite}: no TEST END line (a reset part-way?)")
            results[suite] = next((ln.strip() for ln in lines if "Overall Result" in ln), "no overall result line")
            if suite == "MAIN":
                self.assertNotEqual(results[suite], "no overall result line", "MAIN: no 'Overall Result' line")
        h1 = b.handoff()
        self.assertEqual(h0.failed_starts, h1.failed_starts, "the start count moved: the unit reset")
        self.assertTrue(b.usb_present(), "USB dropped during the factory test")
        b.say(f"factory test: {results}")

    def _alive_after_factory(self, what: str, since: float) -> None:
        """The unit answers again within the test's 300 s limit and one start, runs the same
        image, confirmed, and is not caught in a run of failed starts."""
        b = self.bench
        end = since + FACTORY_LIMIT_S + 10.0 + b.timeouts["back"]
        st = None
        while st is None and time.monotonic() < end:
            st = b.try_status()
            time.sleep(2.0)
        self.assertIsNotNone(st, f"{what}: the unit did not come back by itself")
        h = b.handoff()
        b.say(f"{what}: answers {time.monotonic() - since:.0f} s later; {h.text()}")
        b.ev.log("factory_recovered", what=what, seconds=round(time.monotonic() - since), causes=h.causes)
        self.assertEqual((st.version, st.running), (self.st0.version, fwu.RUNNING_CONFIRMED), st.text())
        self.assertTrue(b.wait_healthy(), f"{what}: the firmware never got healthy again")

    @case("fwu.g1.factory_bt_drop", needs=("classic",))
    def test_factory_bt_drop(self):
        """Factory test over Bluetooth, the link dropped part-way: the test ends by itself, with no
        watchdog reset, and Bluetooth takes a new connection."""
        b = self.bench
        self.pin_reset_settled()
        b.wait_healthy()
        bt = self._bt_ready()
        try:
            bt.reset_input_buffer()
            bt.write(bytes([SET_FACTORY_TEST, 0]))
            self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "the factory test was not accepted")
            time.sleep(3.0)
            self.assertGreater(bt.in_waiting, 0, "no report over Bluetooth: the test did not start")
        finally:
            bt.close()
        t0 = time.monotonic()
        time.sleep(15.0)
        self._alive_after_factory("link dropped", t0)
        self.assertNotIn("independent watchdog", b.handoff().causes, "the dropped link ended in a watchdog reset")
        self._bt_ready().close()

    @case("fwu.g1.factory_cable", how="P", needs=("battery",))
    def test_factory_cable(self):
        """Factory test over USB, the cable pulled part-way (the unit on its battery): the unit
        recovers by itself, within about 5 minutes."""
        b = self.bench
        b.prompt("Hold the USB-C cable. Press Enter, and as soon as NOW appears unplug it.")
        d = fwu.DockSerial(b.cfg.usb_port, timeout_s=5.0)
        try:
            d.ser.write(fwu.frame(fwu.CMD_SET, DOCK_TEST, 0))
            self.assertTrue(d.ser.readline(), "no report over USB: the test did not start")
        finally:
            d.close()
        t0 = time.monotonic()
        print("\n>>> NOW <<<\n", flush=True)
        b.prompt("Wait 10 s, then plug the USB-C cable back in.")
        self._alive_after_factory("cable pulled", t0)

    @case("fwu.g1.reset_mid_copy", layouts=(2,))
    def test_reset_mid_copy(self):
        """An ST-Link reset while the boot stage copies the new image in: the install is done
        again, and the new image confirmed."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        self.end_usb()
        t_end = time.monotonic()
        self.assertTrue(b.wait_usb(False, b.timeouts["port_gone"]), "no reset after End")
        b.hard_reset()                       # the CLI takes about 1 s to connect: mid-copy
        try:
            app = b.read_image(1)
            b.say(f"app slot just after the reset: {app.text()}")
            b.ev.log("cut", step="ST-Link reset during the copy", app_valid=app.valid, app_crc=app.crc)
        except fwu.FwuError as e:            # the boot stage is erasing or writing it: a note, not a verdict
            b.say(f"app slot not readable just after the reset: {str(e).splitlines()[-1][-60:]}")
            b.ev.log("cut", step="ST-Link reset during the copy", app_valid=None, error=str(e))
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.wdg_debug", needs=("debug_build",), start_state=False)
    def test_wdg_debug(self):
        """Debugger halt in a Debug build: no reset while halted."""
        b = self.bench
        # one ST-Link session (erase, write, infomem, reset): a plain -w over the running
        # Release build failed with "failed to download Sector[0]" (a69a34b1, 11 Dec)
        b.flash_clean(b.cfg.debug_hex)
        self.assertTrue(b.wait_usb(True), "the Debug build did not come up")
        b.wait_settled()
        # healthy first: otherwise failedStarts goes 1 -> 0 during the halt-and-run on its own
        # (the firmware marks itself healthy about 42 s after a reset on unit C), which reads
        # as a change across the halt
        self.assertTrue(b.wait_healthy(), "the Debug build never marked itself healthy")
        h0 = b.handoff()
        b.halt()
        time.sleep(30.0)
        b.run()
        time.sleep(15.0)
        h1 = b.handoff()
        self.assertTrue(b.usb_present(), "USB gone after the halt: the watchdog reset the unit")
        self.assertEqual((h0.reset_cause, h0.failed_starts), (h1.reset_cause, h1.failed_starts),
                         f"hand-off changed across the halt: {h0.text()} -> {h1.text()}")

    @case("fwu.g1.trial_ok")
    def test_trial_ok(self):
        """Update to a newer image: on trial, then confirmed within about 40 s; A/B flips slot."""
        b = self.bench
        img = self.newer()
        rep, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        b.say(f"states after End: {out.states}")
        # about 40 s; the reset itself may wait up to 60 s more for the PC to leave the drive alone
        self.assertLess(out.settle_s, 150.0, "took over 150 s from End to confirmed")
        if b.cfg.layout == fwu.LAYOUT_AB:
            cap = b.capability()
            self.assertNotEqual(cap.running_slot, self.cap.running_slot, "A/B: the running slot did not flip")
        after = self.assert_invariants(out.status, changed=self.target_locs())
        types = self.records_of(after, img.crc)
        for t in (fb.TRIAL, fb.ATTEMPT, fb.CONFIRM):
            self.assertIn(t, types, f"no {fb.TYPE_NAMES[b.cfg.layout][t]} record for the new image")
        if out.status.route is not None:
            self.assertEqual(out.status.route, fwu.ROUTE_USB, "the last route after an update over USB")

    def _rollback(self, img: fwu.Image, cause: str):
        b = self.bench
        with b.usb() as d:
            fwu.send_image(fwu.FwuLink(d), img, fb.BLOCK_USB)
            t_end = time.monotonic()
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, self.st0.version, fwu.LAST_ROLLED_BACK)
        after = self.assert_invariants(out.status, changed=self.target_locs())
        types = self.records_of(after, img.crc)
        self.assertIn(fb.TRIAL_FAILED, types, "no TRIAL_FAILED record")
        self.assertEqual(types.count(fb.ATTEMPT), fb.TRIAL_STARTS, f"trial starts: {types}")
        b.say(f"hand-off after the rollback: {after.handoff.text()}")
        return out

    @case("fwu.g1.rollback_hang")
    def test_rollback_hang(self):
        """Image that hangs at start-up: two starts, each ended by the 65 s watchdog, then the previous image."""
        self._rollback(fwu.hangs_at_start(self.newer()), "independent watchdog")

    @case("fwu.g1.rollback_reset")
    def test_rollback_reset(self):
        """Image that resets itself: rolled back after two starts."""
        self._rollback(fwu.resets_at_start(self.newer()), "software")

    def _trial_resets(self, resets: int):
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        self.end_usb()
        t_end = time.monotonic()
        for n in range(resets):
            self.wait_on_trial()
            snap = b.snapshot(f"trial{n + 1}", full=False)
            d = self.check_model(snap)
            b.hard_reset()
            b.ev.log("cut", step=f"ST-Link reset {n + 1} during the trial", prediction=d.text())
        return img, b.wait_settled(img.version, t_end)

    @case("fwu.g1.trial_reset_once")
    def test_trial_reset_once(self):
        """One ST-Link reset during the trial: still confirms the new image."""
        img, out = self._trial_resets(1)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.trial_reset_twice")
    def test_trial_reset_twice(self):
        """Two resets during the trial: rolled back."""
        img, out = self._trial_resets(2)
        self.assert_settled(out, self.st0.version, fwu.LAST_ROLLED_BACK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.cut_download", how="P", needs=("power_cut",))
    def test_cut_download(self):
        """Battery pulled during the download: old image runs; the next update starts at offset 0."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img, stop_after=len(img.data) // 2)
        b.prompt(f"Now {b.cut_words}; wait 5 s. {b.restore_words}")
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        out = b.wait_settled()
        self.assert_settled(out, self.st0.version)
        rep, out = self.update_usb(img)
        self.assertEqual(rep.start_status.next_offset, 0, "the new update did not start at offset 0")
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.cut_after_end", how="P", needs=("power_cut",))
    def test_cut_after_end(self):
        """Battery pulled within 2 s of End: old or new image, never neither; never adopted without its trial."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        b.prompt(f"Press Enter, and at NOW {b.cut_words}.")
        self.end_usb()
        print("\n>>> NOW <<<\n", flush=True)
        b.ev.log("cut", step="within 2 s of End")
        b.prompt(b.restore_words)
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        out = b.wait_settled(img.version)
        self.assertTrue(out.confirmed, out.status.text())
        self.assertIn(out.status.version, (self.st0.version, img.version))
        after = self.assert_invariants(out.status, changed=self.target_locs())
        if out.status.version == img.version:
            self.assertIn(fb.TRIAL, self.records_of(after, img.crc), "the new image runs with no trial on record")

    @case("fwu.g1.cut_switch", how="P", needs=("power_cut",))
    def test_cut_switch(self):
        """Battery pulled during the copy (copy-install) or the switch (A/B): the install repeats."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        b.prompt(f"Press Enter and wait (up to a minute). As soon as NOW appears {b.cut_words}.")
        self.end_usb()
        # the reset comes 2 to 62 s after End (it waits for the PC to leave the drive alone)
        self.assertTrue(b.wait_usb(False, b.timeouts["port_gone"]), "no reset after End")
        print("\n>>> NOW <<<\n", flush=True)
        b.ev.log("cut", step="during the copy or switch, as the USB port went")
        b.prompt(b.restore_words)
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        out = b.wait_settled(img.version)
        self.assert_settled(out, img.version)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.cut_trial", how="P", needs=("power_cut",))
    def test_cut_trial(self):
        """Battery pulled during the trial: counts as a start; confirms or rolls back (I5)."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        self.end_usb()
        b.ev.log("note", text="waiting for the trial")
        self.wait_on_trial()
        print(f"\n>>> NOW: {b.cut_words} <<<\n", flush=True)
        b.prompt(f"Done? {b.restore_words}")
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        out = b.wait_settled(img.version)
        self.assertTrue(out.confirmed, out.status.text())
        if out.status.version == img.version:
            self.assertEqual(out.status.last_update, fwu.LAST_OK)
        else:
            self.assertEqual(out.status.last_update, fwu.LAST_ROLLED_BACK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g1.compaction")
    def test_compaction(self):
        """Updates until the records need compacting, then resets during the compaction. Records survive."""
        b = self.bench
        rec = b.read_records()
        seq0 = rec.current.seq if rec.current else None
        n = 0
        # Stop when the next update is sure to compact at its restart: it writes DL_START and INSTALL
        # before the restart and TRIAL at it, and the boot stage looks for a full page again after TRIAL
        while rec.current is not None and rec.current.free >= fb.COMPACT_BELOW + 6 and n < 90:
            cap = b.capability()
            img = self.newer(cap) if n % 2 == 0 else b.release_for(cap)
            _, out = self.update_usb(img, allow_older=n % 2 == 1)
            self.assert_settled(out, img.version, fwu.LAST_OK)
            rec = b.read_records()
            n += 1
        b.say(f"{n} updates; {rec.current.free if rec.current else '?'} places left in the current page")
        self.assertLess(n, 90, "the page never got close to full: nothing was tested")
        seq1 = rec.current.seq if rec.current else 0
        cap = b.capability()
        img = self.newer(cap) if n % 2 == 0 else b.release_for(cap)
        self.send_no_end(img, allow_older=n % 2 == 1)
        self.end_usb()
        t_end = time.monotonic()
        time.sleep(2.2)              # the unit resets about 2 s after End and compacts at that start
        b.hard_reset()
        time.sleep(0.4)
        b.hard_reset()
        b.ev.log("cut", step="two ST-Link resets about 2.2 and 2.6 s after End (compaction)")
        out = b.wait_settled(img.version, t_end)
        self.assertTrue(out.confirmed, out.status.text())
        rec = b.read_records()
        b.say(rec.text(b.cfg.layout))
        self.assertIsNotNone(rec.current, "no current page after the compaction")
        self.assertGreater(rec.current.seq, seq1, "the records were not compacted: nothing was tested")
        b.ev.log("compaction", seq_before=seq0, seq_after=rec.current.seq, updates=n)
        self.assert_invariants(out.status, changed={1, 2, 3})

    # --- the settings page (infomem): a save cut part-way ---------------------------------
    def _fault_build_running(self) -> bytes:
        """The fault_injection test build up and settled. Returns infomem, to put back."""
        b = self.bench
        saved = b.infomem_to_write()
        b.ev.save("infomem_saved.bin", saved)
        self.assertEqual(fb.settings_faults(saved[:512]), [], "the unit's own settings are bad before the test")
        b.flash_file(b.cfg.test_builds["fault_injection"])
        b.hard_reset()
        self.assertTrue(b.wait_usb(True), "the fault_injection build did not come up")
        b.wait_settled()
        return saved

    def _judge_settings(self, what: str) -> None:
        """After the fault and a restart: it struck, and the settings in flash are usable."""
        b = self.bench
        self.assertTrue(b.wait_usb(True), f"{what}: the unit did not come back on USB")
        b.wait_settled()
        self.assertEqual(b.fault_state(), "struck", f"{what}: nothing was tested: the fault is not on "
                                                    f"record as having struck ({b.fault_word():#010x})")
        page = b.read(fwu.INFOMEM_ADDR, 512)
        b.ev.save(f"settings_{what.replace(' ', '_').replace(',', '')}.bin", page)
        bad, ecc = fb.settings_faults(page), b.fault_count()
        b.say(f"{what}: settings {'BAD: ' + '; '.join(bad) if bad else 'usable'}; "
              f"{ecc} settings read(s) failed")
        b.ev.log("settings", what=what, bad=bad, ecc_reads=ecc)
        self.assertEqual(bad, [], f"{what}: the unit runs on a broken configuration")

    @case("fwu.g1.settings_bad_block", needs=("test_build:fault_injection",), start_state=False)
    def test_settings_bad_block(self):
        """One 16-byte block of the settings fails the flash error check at start-up (first,
        middle, last): the unit falls back to the default configuration."""
        # ShimConfig_readRam() looks at bytes 0-4 only before it takes the page; hal_Infomem.c
        # returns the whole read as 0xFF when any block in it is bad.
        b = self.bench
        saved = self._fault_build_running()
        try:
            for block in (0, 16, 31):
                with self.subTest(block=block):
                    b.write_infomem(saved)
                    b.wait_usb(True)
                    b.wait_settled()
                    b.wait_healthy()
                    b.arm_fault(fb.FAULT_READ, block)
                    b.hard_reset()
                    self._judge_settings(f"bad block {block}")
        finally:
            b.write_infomem(saved)
            b.wait_usb(True)
            b.wait_settled()

    @case("fwu.g1.settings_cut", needs=("test_build:fault_injection",), start_state=False)
    def test_settings_cut(self):
        """A reset part-way through a settings save, at several blocks and moments: the unit
        restarts on a usable configuration."""
        # A reset stands in for the power cut (the write window, about 4 ms, is too short for a
        # hand). The blocks after the cut stay blank, which is not a flash error; whether the
        # block being written is torn as well shows in the count of failed reads. Both options write
        # blocks 1 to 31 and then block 0, which says that the page holds a configuration.
        b = self.bench
        saved = self._fault_build_running()
        fine = (0, 1, 2, 4, 8, 16, 32, 64, 256)
        cuts = [(1, 2000), (14, 2000), (31, 2000), (0, 2000)] + [(n, d) for n in (5, 0) for d in fine]
        try:
            for block, delay in cuts:
                with self.subTest(block=block, delay=delay):
                    b.write_infomem(saved)
                    b.wait_usb(True)
                    b.wait_settled()
                    b.wait_healthy()
                    b.arm_fault(fb.FAULT_RESET, block, delay)
                    try:
                        with b.usb() as d:       # the same first character of the name: a save
                            d.request(fwu.CMD_SET, 0x01, DOCK_INFOMEM,
                                      bytes([1, NAME_BYTE & 0xFF, NAME_BYTE >> 8, saved[NAME_BYTE]]))
                    except (fwu.DockError, OSError):
                        pass                     # the unit reset inside the save: no reply
                    b.wait_usb(False, 5.0)
                    self._judge_settings(f"cut at block {block}, delay {delay}")
        finally:
            b.write_infomem(saved)
            b.wait_usb(True)
            b.wait_settled()

    # --- every record and page header is stored twice ---------------------------------------
    @case("fwu.g1.damaged_copy", start_state=False)
    def test_damaged_copy(self):
        """One copy of a record, or of the page header, damaged in flash: the unit behaves as if
        nothing happened."""
        b = self.bench
        b.restore_release(clear_records=True)       # few records, so nothing is compacted meanwhile
        self.start_state()
        _, out = self.update_usb(self.newer())
        self.assert_settled(out, self.newer().version, fwu.LAST_OK)
        b.wait_healthy()
        want, rec = b.status(), b.read_records()
        page = rec.current
        self.assertEqual((page.torn, page.half), ([], []), "the page is damaged before the test")
        raw = b.read(page.addr, fwu.PAGE_SIZE)
        b.ev.save("page_good.bin", raw)
        last = {t: [r.index for r in rec.records if r.type == t][-1:] for t in (fb.ADOPT, fb.TRIAL, fb.CONFIRM)}
        self.assertTrue(all(last.values()), f"a record type is missing: {rec.text(b.cfg.layout)}")
        on_trial = raw[:last[fb.CONFIRM][0] * fb.ENTRY].ljust(fwu.PAGE_SIZE, b"\xff")   # as before its CONFIRM
        names = fb.TYPE_NAMES[b.cfg.layout]
        tries = [(f"{names[t]} copy {c + 1}", raw, last[t][0] + c) for t in last for c in (0, 1)]
        tries += [(f"header copy {c + 1}", raw, c) for c in (0, 1)]
        tries += [(f"{names[t]} copy {c + 1}, on trial", on_trial, last[t][0] + c)
                  for t in (fb.ADOPT, fb.TRIAL) for c in (0, 1)]
        try:
            for what, good, place in tries:
                with self.subTest(what=what):
                    if any(not p.blank for p in b.read_records().pages if p.addr != page.addr):
                        b.erase_records()           # the try before left the other page in use
                    b.write_page(page.addr, fb.damage(good, place))
                    self.assertTrue(b.wait_usb(True), f"{what}: the unit did not come back")
                    out = b.wait_settled(want.version)
                    self.assert_settled(out, want.version, want.last_update)
                    self.assertEqual(out.status.route, want.route, f"{what}: the last route changed")
                    now = b.read_records()
                    b.ev.log("damaged_copy", what=what, records=now.text(b.cfg.layout))
                    self.assertEqual(now.current.torn, [], f"{what}: a record was lost")
                    self.assertEqual(now.current.addr, page.addr, f"{what}: the other page is in use")
                    types = lambda r: [(x.type, x.loc, x.crc) for x in r.records if x.type != fb.ATTEMPT]
                    self.assertEqual(types(now), types(rec), f"{what}: the records changed")
        finally:
            b.erase_records()
            b.write_page(page.addr, raw)
            b.wait_usb(True)
            b.wait_settled()
        b.wait_healthy()
        _, out = self.update_usb(fwu.bumped(b.release_for(b.capability()), 2))
        self.assert_settled(out, fwu.bumped(self.newer(), 1).version, fwu.LAST_OK)

    @case("fwu.g1.record_cut", needs=("test_build:fault_injection",), start_state=False)
    def test_record_cut(self):
        """A reset part-way through writing either copy of the records of Start, End and the
        confirmation (test build): the update finishes, or the last successful firmware runs."""
        # The reset stands in for the power cut, as in settings_cut. The firmware's writes to the
        # status pages in an update: 0 and 1 are Start's record, 2 and 3 End's, 4 and 5 the
        # confirmation by the new image, so that image is the test build as well.
        b = self.bench
        self._fault_build()
        mem = fwu.read_hex(b.cfg.test_builds["fault_injection"])
        by, seen = 0, []
        cuts = [(n, d) for n in (0, 1) for d in (0, 8, 32, 2000)] + [(n, d) for n in (2, 3, 4, 5) for d in (0, 16, 2000)]
        for skip, delay in cuts:
            with self.subTest(write=skip, delay=delay):
                b.wait_healthy()
                cap, old = b.capability(), b.status().version
                by += 1
                addr = fwu.APP_ADDR if cap.layout == fwu.LAYOUT_COPY_INSTALL else \
                    (fwu.SLOT_B_ADDR if cap.running_slot == 1 else fwu.SLOT_A_ADDR)
                img = fwu.bumped(fwu.image_at(mem, addr), by)
                if cap.layout == fwu.LAYOUT_COPY_INSTALL:    # so that Start does not begin with a backup
                    with b.usb() as d:
                        fl = fwu.FwuLink(d)
                        self.assert_result(fwu.start_session(fl, img), fwu.OK, "Start, so that a backup exists")
                        fl.abort()
                b.arm_fault(fb.FAULT_RECORD_CUT, skip, delay)
                try:
                    with b.usb() as d:
                        if skip < 2:
                            fwu.FwuLink(d).start(img)
                        else:
                            fwu.send_image(fwu.FwuLink(d), img, fb.BLOCK_USB)
                except (fwu.FwuError, fwu.DockError, OSError):
                    pass                         # the unit reset inside the command: no reply
                self.assertEqual(b.wait_struck(b.timeouts["port_gone"] + b.timeouts["back"]), "struck",
                                 "the write was never reached: nothing was tested")
                self.assertTrue(b.wait_usb(True), "the unit did not come back")
                out = b.wait_settled()
                rec = b.read_records()
                seen.append({"write": skip, "delay": delay, "torn": rec.current.torn if rec.current else None,
                             "half": rec.current.half if rec.current else None,
                             "ran": "new" if out.status.version == img.version else "old"})
                b.ev.log("record_cut", **seen[-1], records=rec.text(b.cfg.layout))
                self.assertTrue(out.confirmed, f"not settled: {out.status.text()}")
                self.assertIn(out.status.version, (old, img.version), "neither the new firmware nor the last good one")
                self.assertIsNotNone(rec.current, "no status page with a valid header")
        b.ev.save("record_cut.json", json.dumps(seen, indent=2))
        self.assertTrue(any(x["torn"] or x["half"] for x in seen), "no cut left a damaged copy: nothing was torn")
        b.wait_healthy()
        img = fwu.bumped(b.release_for(b.capability()), by + 1)
        _, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)

    @case("fwu.g1.outside_flash")
    def test_outside_flash(self):
        """Another image flashed through ST's DFU over a unit with records: adopted as confirmed."""
        b = self.bench
        addr = fwu.SLOT_A_ADDR if b.cfg.layout == fwu.LAYOUT_AB else fwu.APP_ADDR
        # An image the records name is never adopted (SHIMMER3R_FIRMWARE_UPDATE.md 4.2), and the
        # records keep the images of earlier runs of this case: take the first version up whose
        # CRC no record names
        base = fwu.image_at(b.release_mem, addr)
        named = {r.crc for r in b.read_records().records}
        img = next(i for i in (fwu.bumped(base, n) for n in range(2, 250)) if i.crc not in named)
        path = img.to_hex(b.ev.case_dir / "outside.hex")
        b.enter_st_bootloader(1)
        self.assertTrue(b.wait_dfu(True), "ST's DFU did not appear after 0x09")
        n1316 = len(b.dev1316)
        b.arm_handoff()
        b.dfu_flash(path)
        self.assert_back_after_dfu("outside_flash")
        out = b.wait_settled(img.version)
        self.assert_settled(out, img.version)
        self.assert_reset_after_jump(n1316)
        after = self.assert_invariants(out.status, changed={1, 2, 3})
        self.assertEqual(after.replay.confirmed_crc, img.crc, "the outside image is not the confirmed one")
        self.assertIn(fb.ADOPT, self.records_of(after, img.crc), "no ADOPT record for the outside image")
        if out.status.route is not None:     # builds that report the route (option 1 from fw e2a8eac9)
            self.assertEqual((out.status.last_update, out.status.route), (fwu.LAST_OK, fwu.ROUTE_ST_BOOTLOADER),
                             "an image flashed through ST's bootloader: last update succeeded, route 3")


# =====================================================================================
class G3UsbUpdate(BenchCase):
    """G3 USB update (DEV-1662)."""

    @case("fwu.g3.capability")
    def test_capability(self):
        """Capability and status when idle: layout, boot stage version, block size 112, the slot."""
        b = self.bench
        cap = self.cap
        b.say(cap.text())
        self.assertEqual(cap.protocol, fwu.PROTOCOL_VERSION)
        self.assertEqual(cap.layout, b.cfg.layout)
        self.assertEqual(cap.boot_version, b.boot_version, "boot stage version differs from the release file's")
        self.assertEqual(cap.max_block, fb.BLOCK_USB)
        self.assertEqual(cap.max_image, fb.MAX_IMAGE[cap.layout])
        optr = struct.unpack("<I", b.read(fb.FLASH_OPTR_ADDR, 4))[0]
        self.assertEqual(optr & fb.FLASH_OPTR_SWAP_BANK, 0, f"the option bytes swap the flash banks ({optr:#010x})")
        if cap.layout == fwu.LAYOUT_AB:
            self.assertIn(cap.running_slot, (1, 2))
        else:
            self.assertEqual(cap.running_slot, 0)
        st = b.status()
        self.assertEqual((st.session, st.running), (fwu.SESSION_IDLE, fwu.RUNNING_CONFIRMED), st.text())
        self.assertEqual(st.version, b.release_version)

    @case("fwu.g3.update_both_ways")
    def test_update_both_ways(self):
        """Update newer, then back with 'allow older': both confirmed; I1-I12."""
        b = self.bench
        img = self.newer()
        _, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        mid = self.assert_invariants(out.status, changed=self.target_locs(), tag="newer")
        cap = b.capability()
        back = b.release_for(cap)
        self.before = mid
        with b.usb() as d:         # without the flag the older release is refused (5), nothing changed
            self.assert_result(fwu.FwuLink(d).start_raw(back.length, back.version, back.crc), fwu.OLDER,
                               "the older release without allow-older")
        _, out = self.update_usb(back, allow_older=True)
        self.assert_settled(out, b.release_version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs(cap))

    @case("fwu.g3.same_version")
    def test_same_version(self):
        """The same version: accepted."""
        img = self.bench.release_for(self.cap)
        _, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g3.refusals")
    def test_refusals(self):
        """Too large, older, below floor, no session, bad offset, bad length: results 4, 5, 15, 12, 8, 9."""
        b = self.bench
        img = b.release_for(self.cap)
        v = img.version
        newer = self.newer()
        older = (v[0], v[1], v[2] - 1) if v[2] else (v[0], v[1] - 1, 255)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            with self.subTest("too large"):
                self.assert_result(fl.start_raw(self.cap.max_image + 16, newer.version, newer.crc), fwu.TOO_LARGE, "too large")
            if older >= fwu.FLOORS[self.cap.layout]:
                with self.subTest("older"):
                    self.assert_result(fl.start_raw(img.length, older, img.crc), fwu.OLDER, "older")
            floor = fwu.FLOORS[self.cap.layout]
            just_below = (floor[0], floor[1], floor[2] - 1) if floor[2] else (floor[0], floor[1] - 1, 255)
            for what, ver in (("below floor", (1, 0, 0)), ("one below the floor", just_below)):
                with self.subTest(what):
                    self.assert_result(fl.start_raw(img.length, ver, img.crc, fwu.FLAG_ALLOW_OLDER),
                                       fwu.BELOW_FLOOR, f"{fwu.version_text(ver)}, allow-older set "
                                       f"(floor {fwu.version_text(floor)})")
            with self.subTest("no session"):
                self.assert_result(fl.data(0, img.data[:fb.BLOCK_USB]), fwu.NO_SESSION, "data with no session")
            with self.subTest("bad length: image length not a multiple of 16"):
                self.assert_result(fl.start_raw(newer.length + 8, newer.version, newer.crc), fwu.BAD_LENGTH,
                                   "Start with a length that is not a multiple of 16")
            st = fwu.start_session(fl, newer)
            self.assert_result(st, fwu.OK, "Start")
            with self.subTest("bad offset"):
                st = fl.data(fb.BLOCK_USB, img.data[fb.BLOCK_USB:2 * fb.BLOCK_USB])
                self.assert_result(st, fwu.BAD_OFFSET, "data at the wrong offset")
                self.assertEqual(st.next_offset, 0, "bad offset: the reply must give the offset wanted")
            with self.subTest("block size: 20 bytes is refused by the dock layer"):
                # shimmer_dock_args.c: a block is 16-112 bytes, a multiple of 16, or the frame
                # gets BAD_ARG before the update session sees it (first bench run, 10 Dec 2026).
                r = d.request(fwu.CMD_SET, fwu.COMP_FW_UPDATE, fwu.PROP_DATA, struct.pack("<I", 0) + newer.data[:20])
                self.assertEqual(r.code, fwu.BAD_ARG, f"a 20-byte block got {r.name}")
            with self.subTest("bad length: End before the whole image"):
                self.assert_result(fl.end(), fwu.BAD_LENGTH, "End with nothing sent")
            fl.abort()
            st = fl.status()
        self.assertEqual(st.session, fwu.SESSION_IDLE)
        self.assertEqual(st.version, self.st0.version)
        self.assert_invariants(st, changed=self.target_locs())

    @case("fwu.g3.bad_images")
    def test_bad_images(self):
        """Bad CRC, wrong product, link address, magic; A/B also the wrong slot's build: refused, no reset."""
        b = self.bench
        base = self.newer()
        bad = [("bad CRC", fwu.with_bad_crc(base), (fwu.BAD_IMAGE,)),
               ("wrong product", fwu.with_product(base, 0x7777), (fwu.BAD_IMAGE,)),
               ("wrong link address", fwu.with_link(base, base.link + 0x1000), (fwu.BAD_IMAGE, fwu.WRONG_SLOT)),
               ("bad magic", fwu.with_magic(base, 0x12345678), (fwu.BAD_IMAGE,))]
        if b.cfg.layout == fwu.LAYOUT_AB:
            bad.append(("the running slot's build", fwu.bumped(b.running_build(self.cap)), (fwu.WRONG_SLOT,)))
        for name, img, results in bad:
            with self.subTest(name):
                def send():
                    with b.usb() as d:
                        fwu.send_image(fwu.FwuLink(d), img, fb.BLOCK_USB)
                st = self.assert_refused(send, results, name)
                b.ev.log("refused", image=name, status=st.text())
                time.sleep(5.0)
                self.assertTrue(b.usb_present(), f"{name}: the unit reset")
                st = b.status()
                self.assertEqual(st.version, self.st0.version, name)
                if st.session != fwu.SESSION_IDLE:
                    with b.usb() as d:
                        fwu.FwuLink(d).abort()
        self.assert_invariants(b.status(), changed=self.target_locs())

    @case("fwu.g3.resume")
    def test_resume(self):
        """Port closed mid-download, reopened, carried on: next offset matches; the update completes."""
        b = self.bench
        img = self.newer()
        rep = self.send_no_end(img, stop_after=len(img.data) // 2)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            st = fl.status()
            self.assertEqual(st.session, fwu.SESSION_RECEIVING, st.text())
            self.assertEqual(st.next_offset, rep.stopped_at, "next offset after reopening")
            fwu.send_image(fl, img, fb.BLOCK_USB, resume=True)
            t_end = time.monotonic()
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(out.status, changed=self.target_locs())

    @case("fwu.g3.repeat_block")
    def test_repeat_block(self):
        """A block sent twice: the same is OK; a changed one is refused (10) and changes nothing."""
        # The session stays open after result 10 (shimmer_fwu_session.c; the doc does not say it
        # ends): first bench run, 10 Dec 2026. End's CRC check stops a mixed image.
        b = self.bench
        img = self.newer()
        blk = fb.BLOCK_USB
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            self.assert_result(fwu.start_session(fl, img), fwu.OK, "Start")
            for off in range(0, 3 * blk, blk):
                self.assert_result(fl.data(off, img.data[off:off + blk]), fwu.OK, f"block at {off}")
            st = fl.data(0, img.data[:blk])
            self.assert_result(st, fwu.OK, "the same block again")
            self.assertEqual(st.next_offset, 3 * blk, "a repeated block moved the offset")
            changed = bytearray(img.data[:blk])
            changed[100] ^= 0xFF
            self.assert_result(fl.data(0, bytes(changed)), fwu.MISMATCH, "a changed repeat")
            st = fl.status()
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 3 * blk),
                             "a changed repeat moved the session")
            fl.abort()

    @case("fwu.g3.abort_timeout")
    def test_abort_timeout(self):
        """Abort; and 60 s with no command: the session idle both times. Start with no block,
        then a reset, Abort or the timeout: the confirmed slot runs, nothing adopted."""
        b = self.bench
        img = self.newer()
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            fwu.start_session(fl, img)
            fl.data(0, img.data[:fb.BLOCK_USB])
            self.assertEqual(fl.abort().session, fwu.SESSION_IDLE, "abort")
            fwu.start_session(fl, img)
            fl.data(0, img.data[:fb.BLOCK_USB])
        time.sleep(b.timeouts["session_idle"] + 5)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            self.assertEqual(fl.status().session, fwu.SESSION_IDLE, "the session outlived 60 s with no command")
            self.assert_result(fl.data(fb.BLOCK_USB, img.data[fb.BLOCK_USB:2 * fb.BLOCK_USB]), fwu.NO_SESSION, "data after the timeout")
        for how in ("reset", "abort", "timeout"):
            with self.subTest(f"Start, no block, then {how}"):
                self._start_then(img, how)

    def _start_then(self, img: fwu.Image, how: str) -> None:
        """a69a34b1: Start erases the destination's first page, so the old image there is
        gone before the records rename the slot. Then a reset (after the Abort or timeout
        too) must start the confirmed slot, and adopt nothing."""
        b = self.bench
        cap = b.capability()
        before = b.snapshot(f"before_start_{how}", full=False)
        if cap.layout == fwu.LAYOUT_AB:
            dest = self.target_locs(cap).pop()
        else:           # the area without the confirmed copy; with none yet, Start backs up into area 1
            dest = 2 if before.replay.copy_of_confirmed() == 3 else 3
        old = b.read_image(dest)
        b.say(f"destination before Start: {old.text()}")
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            self.assert_result(fwu.start_session(fl, img), fwu.OK, "Start")
            if how == "abort":
                self.assertEqual(fl.abort().session, fwu.SESSION_IDLE, "Abort after Start")
        after_start = b.read_image(dest)
        if cap.layout == fwu.LAYOUT_AB:
            self.check(not after_start.valid,
                       f"the destination still holds a valid image after Start: {after_start.text()}")
        if how == "timeout":
            time.sleep(b.timeouts["session_idle"] + 5)
            self.assertEqual(b.status().session, fwu.SESSION_IDLE, "the session outlived 60 s with no block")
        t = time.monotonic()
        b.hard_reset()
        out = b.wait_settled(self.st0.version, t)
        self.assert_settled(out, self.st0.version)
        self.assertEqual(b.capability().running_slot, cap.running_slot, f"Start then {how}: another slot runs")
        snap = b.snapshot(f"start_then_{how}", full=False)
        if cap.layout == fwu.LAYOUT_COPY_INSTALL:
            n = [sum(r.type == fb.ADOPT for r in x.records.records) for x in (before, snap)]
            self.check(n[1] == n[0], f"Start then {how}: an image was adopted")
        elif old.valid:
            adopts = (self.records_of(before, old.crc).count(fb.ADOPT), self.records_of(snap, old.crc).count(fb.ADOPT))
            self.check(adopts[1] == adopts[0], f"Start then {how}: the destination's old image was adopted")
        else:
            b.say("the destination held no valid image before Start: the adopt check is weaker")

    @case("fwu.g3.busy_backup", layouts=(2,))
    def test_busy_backup(self):
        """First Start after a flash from outside: BUSY until the backup is made, then OK; time recorded."""
        b = self.bench
        b.restore_release(clear_records=True)
        img = self.newer(b.capability())
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            t0 = time.monotonic()
            first = fl.start(img)
            rep = fwu.SendReport(img)
            st = first if first.result != fwu.BUSY else fwu.start_session(fl, img, report=rep)
            busy_s = time.monotonic() - t0
            self.assert_result(st, fwu.OK, "Start after the backup")
            fl.abort()
        b.say(f"first Start: {fwu.RESULTS.get(first.result)}; OK after {busy_s:.1f} s")
        b.ev.log("busy_backup", first=first.result, busy_s=round(busy_s, 1))
        # cleared records and a flash from outside: no copy exists, so the first Start must make one
        self.assertEqual(first.result, fwu.BUSY, "the first Start did not start a backup")
        rp = b.read_records()
        self.assertIsNotNone(fb.replay(2, rp.records).copy_of_confirmed(), "no checked backup copy on record")

    @case("fwu.g3.on_trial")
    def test_on_trial(self):
        """Start or Abort after End: result 1 (busy), nothing changed. Start while the new
        image is still on trial: result 7."""
        b = self.bench
        img = self.newer()
        self.send_no_end(img)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            self.assert_result(fl.end(), fwu.OK, "End")
            t_end = time.monotonic()
            # option 1 from fw 27414f1a: until the reset after End, Start and Abort answer busy
            # and leave the recorded install alone. The reset comes about 2 s after End
            try:
                after = [("Start", fl.start(img)), ("Abort", fl.abort())]
            except (fwu.FwuError, fwu.DockError, OSError) as e:
                after = []
                b.say(f"the unit reset before Start/Abort after End could be sent: {e}")
        for what, st in after:
            b.say(f"{what} after End: {st.text()}")
            self.check(st.result == fwu.BUSY and st.session == fwu.SESSION_VERIFIED,
                       f"{what} after End: expected busy (1) with the install kept, got {st.text()}")
        self.wait_on_trial()
        with b.usb() as d:
            st = fwu.FwuLink(d).start(img)
        self.assert_result(st, fwu.ON_TRIAL, "Start on trial")
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, img.version, fwu.LAST_OK)

    @case("fwu.g3.logging", needs=("classic",))
    def test_logging(self):
        """No SD log during a USB update: a log start mid-download is ACKed and starts nothing
        (a Shimmer3R logs only off USB), and the update carries on to a confirmed image."""
        # BT_COMMUNICATION_PROTOCOL: while docked or on USB, START_LOGGING is ACKed and
        # nothing starts (sdlogReady is 0 with usbPluggedIn), so a log can never overlap a
        # USB update. Unit E, 16 Dec 2026: the earlier version of this case assumed it could.
        # What does overlap an update, a Bluetooth stream, is fwu.g3.stream_during_update.
        import serial
        b = self.bench
        img = self.newer()
        bt = serial.Serial(b.cfg.bt_classic_port, 1000000, timeout=3.0)
        try:
            self.send_no_end(img, stop_after=len(img.data) // 4)
            bt.reset_input_buffer()
            bt.write(bytes([START_LOGGING]))
            self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "no ACK to the log start")
            time.sleep(2.0)
            status = self.bt_status0(bt)
            self.assertEqual(status & (STATUS_SD_LOGGING | STATUS_SENSING), 0,
                             f"an SD log started during a USB update (status {status:#04x})")
        finally:
            bt.close()
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            st = fl.status()
            self.assertEqual((st.version, st.session), (self.st0.version, fwu.SESSION_RECEIVING),
                             f"the session or the image changed after the log start: {st.text()}")
            self.assertGreater(st.next_offset, 0, "the session lost its place after the log start")
            fwu.send_image(fl, img, fb.BLOCK_USB, resume=True)     # carries on, no new Start
            t_end = time.monotonic()
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, img.version, fwu.LAST_OK)

    @case("fwu.g3.stream_during_update", needs=("classic",))
    def test_stream_during_update(self):
        """A Bluetooth stream during a USB update (it turns USB off): mid-download the session
        waits through it past the 60 s limit; after End the reset waits until it stops, then
        the new image is trialled and confirmed."""
        # shimmer_fwu_session.c: while sensing, a receiving session does not time out, and a
        # verified one does not reset (ShimFwu_sessionTick1s).
        import serial
        b = self.bench
        img = self.newer()
        bt = serial.Serial(b.cfg.bt_classic_port, 1000000, timeout=3.0)
        t_end = None
        try:
            # mid-download: USB goes; the session waits past the 60 s limit
            self.send_no_end(img, stop_after=len(img.data) // 4)
            kept = b.status().next_offset
            bt.reset_input_buffer()
            bt.write(bytes([START_STREAMING]))
            self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "the stream did not start")
            b.say(f"USB {'went away' if b.wait_usb(False, 10.0) else 'stayed'} when the stream started")
            self.assertGreater(self.bt_stream_for(bt, b.timeouts["session_idle"] + 10.0), 0, "no stream data")
            self.assertTrue(self.bt_stop_stream(bt), "the stream did not stop")
            self.assertTrue(b.wait_usb(True, 30.0), "USB not back after the stream stopped")
            time.sleep(2.0)
            st = b.status()
            self.assertEqual(st.version, self.st0.version, "the old image must still run")
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, kept),
                             f"the session did not wait through the stream: {st.text()}")
            with b.usb() as d:
                fwu.FwuLink(d).abort()
            time.sleep(2.0)
            # right after End: the stream holds the reset until it stops
            self.send_no_end(img)
            self.end_usb()
            bt.reset_input_buffer()
            bt.write(bytes([START_STREAMING]))
            t_end = time.monotonic()
            self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "the stream did not start after End")
            self.assertGreater(self.bt_stream_for(bt, 20.0, gapless=True), 0,
                               "the stream after End stopped: the unit reset while streaming")
            self.assertTrue(self.bt_stop_stream(bt), "the stream did not stop")
        finally:
            bt.close()
        out = b.wait_settled(img.version, t_end)
        self.assert_settled(out, img.version, fwu.LAST_OK)

    @staticmethod
    def bt_stream_for(bt, seconds: float, gapless: bool = False) -> int:
        """Bytes of stream data in `seconds`; with gapless, 0 when any 2 s went silent."""
        total, end = 0, time.monotonic() + seconds
        while time.monotonic() < end:
            time.sleep(2.0)
            n = bt.in_waiting
            if gapless and n == 0:
                return 0
            total += n
            bt.reset_input_buffer()
        return total

    @staticmethod
    def bt_stop_stream(bt) -> bool:
        bt.write(bytes([STOP_STREAMING]))
        time.sleep(1.5)
        bt.reset_input_buffer()
        time.sleep(1.0)
        return bt.in_waiting == 0

    @case("fwu.g3.no_sd", how="P")
    def test_no_sd(self):
        """SD card removed, USB plugged in, a whole update: CDC enumerates; no medium; the update completes."""
        b = self.bench
        b.prompt("Unplug USB-C, take the SD card out, then plug USB-C back in.")
        self.assertTrue(b.wait_usb(True), "no CDC port without the SD card")
        b.wait_settled()
        self.assertTrue(b.ask_yes("Does Windows show the Shimmer drive as empty (no medium / insert a disk)?"),
                        "the drive does not report no medium")
        img = self.newer()
        _, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        b.prompt("Unplug USB-C, put the SD card back, then plug USB-C back in.")
        self.assertTrue(b.wait_usb(True))
        b.wait_settled()

    @case("fwu.g3.no_sd_stream", how="P", needs=("classic",))
    def test_no_sd_stream(self):
        """No SD card, USB-C in, a Bluetooth stream started and stopped: the USB CDC port comes back (DEV-1650)."""
        # Starting a stream with USB-C in tears USB down (ShimSens_startSensing); stopping it
        # brings it back in LogAndStream_restoreOwnerComms(), with or without an SD card since
        # DEV-1650 (option 1 at fw dd6fbed1). No host test reaches that code. Needs working
        # Bluetooth: run on a unit whose radio works.
        import serial
        b = self.bench
        b.prompt("Unplug USB-C, take the SD card out, then plug USB-C back in.")
        try:
            self.assertTrue(b.wait_usb(True), "no CDC port without the SD card")
            b.wait_settled()
            bt = serial.Serial(b.cfg.bt_classic_port, 1000000, timeout=2.0)
            try:
                bt.reset_input_buffer()
                bt.write(bytes([START_STREAMING]))
                self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "the stream did not start")
                gone = b.wait_usb(False, 10.0)
                b.ev.log("note", text=f"CDC port {'went away' if gone else 'stayed'} while streaming")
                time.sleep(5.0)
                bt.write(bytes([STOP_STREAMING]))
                time.sleep(1.0)
                bt.reset_input_buffer()
                time.sleep(1.0)
                self.assertEqual(bt.in_waiting, 0, "data still arriving: the stream did not stop")
            finally:
                bt.close()
            t_stop = time.monotonic()
            self.assertTrue(b.wait_usb(True, 30.0), "the USB CDC port did not come back after the stream stopped")
            out = b.wait_settled()
            b.say(f"CDC port back {time.monotonic() - t_stop:.1f} s after the stop; {out.status.text()}")
            self.assertTrue(out.confirmed, out.status.text())
        finally:
            b.prompt("Unplug USB-C, put the SD card back, then plug USB-C back in.")
            b.wait_usb(True)
            b.wait_settled()

    # --- a restart asked for by the Bluetooth side during a session -------------------------
    def _arm_reboot_and_disconnect(self, session: bool) -> None:
        """From a pin reset: Bluetooth in, reboot on disconnect armed, a session open, Bluetooth out."""
        b = self.bench
        self.pin_reset_settled()
        b.wait_healthy()
        bt = self._bt_ready()
        try:
            bt.reset_input_buffer()
            bt.write(bytes([SET_FEATURE, FEATURE_REBOOT_ON_DISCONNECT, 1]))
            self.assertEqual(bt.read(1), bytes([fwu.BT_ACK]), "reboot on disconnect was not accepted")
            if session:
                self.send_no_end(self.newer(), stop_after=64 * 1024)
        finally:
            bt.close()

    @case("fwu.g3.bt_reboot", needs=("classic",))
    def test_bt_reboot(self):
        """Reboot on disconnect (SET_FEATURE) asked for over Bluetooth during a USB update
        session: held while the session is open, done once it is aborted or times out."""
        b = self.bench
        self._arm_reboot_and_disconnect(session=False)
        took = self._wait_software_reset(b.timeouts["bt_reboot"])
        self.assertIsNotNone(took, "control: with no session open the unit did not reboot on disconnect")
        b.say(f"control: rebooted {took:.0f} s after the disconnect")
        b.wait_settled()
        for how in ("abort", "timeout"):
            with self.subTest(ended_by=how):
                self._arm_reboot_and_disconnect(session=True)
                # no USB command from here: it would keep the session alive
                self.assertIsNone(self._wait_software_reset(took + 10.0), "the unit reset in an open session")
                if how == "abort":
                    self.assertEqual(b.status().session, fwu.SESSION_RECEIVING, "the session closed by itself")
                    self._abort_answered()
                    limit = b.timeouts["bt_reboot"]
                else:
                    limit = b.timeouts["session_idle"] + b.timeouts["bt_reboot"]
                after = self._wait_software_reset(limit)
                self.assertIsNotNone(after, f"the reboot was dropped: none after the session's {how}")
                b.say(f"rebooted {after:.0f} s after the wait for the {how} began")
                b.wait_settled()

    @case("fwu.g3.bt_module_restart", needs=("classic", "test_build:fault_injection"), start_state=False)
    def test_bt_module_restart(self):
        """The Bluetooth module restarts by itself (test build) during a USB update session: the
        unit's own restart, which brings Bluetooth back, is held and then done after the session."""
        b = self.bench
        self._fault_build()

        def module_restart(session: bool) -> None:
            self.pin_reset_settled()
            b.wait_healthy()
            self._bt_ready().close()          # the module is up, so its restart is unexpected
            time.sleep(5.0)
            if session:
                self.send_no_end(self.newer(), stop_after=64 * 1024)
            b.arm_fault(fb.FAULT_BT_MODULE)

        module_restart(session=False)
        took = self._wait_software_reset(b.timeouts["bt_reboot"])
        self.assertIsNotNone(took, "control: with no session open the unit did not restart after its module did")
        b.say(f"control: restarted {took:.0f} s after the module")
        b.wait_settled()
        module_restart(session=True)
        self.assertIsNone(self._wait_software_reset(took + 10.0), "the unit reset in an open session")
        self.assertEqual(b.status().session, fwu.SESSION_RECEIVING, "the session closed by itself")
        self._abort_answered()
        self.assertIsNotNone(self._wait_software_reset(b.timeouts["bt_reboot"]),
                             "the restart was dropped: Bluetooth stays unusable until the unit restarts")
        b.wait_settled()
        self._bt_ready().close()

    @case("fwu.g3.bt_module_limit", needs=("classic", "test_build:fault_injection"), start_state=False)
    def test_bt_module_limit(self):
        """A Bluetooth module that restarts at every start, before it advertises (test build): the
        unit restarts for it twice, then carries on without Bluetooth and still answers on USB."""
        b = self.bench
        self._fault_build()
        b.wait_healthy()
        self._bt_ready().close()             # advertising has started: the count of restarts is 0
        # The firmware already running pulses the module too, as soon as the fault is armed. Let it,
        # then set the count back to 0 (it pulses once per start), so that only new starts count.
        b.arm_fault(fb.FAULT_BT_EVERY_START)
        end = time.monotonic() + 8
        while b.fault_count() == 0 and time.monotonic() < end:
            time.sleep(0.2)
        self.assertEqual(b.fault_count(), 1, "the running firmware did not pulse the module once")
        b.arm_fault(fb.FAULT_BT_EVERY_START)
        b.hard_reset()
        want = BT_REBOOT_LIMIT + 1           # one pulse per start: the first, and one per restart
        try:
            end, seen, since = time.monotonic() + 8 * b.timeouts["bt_reboot"], 0, time.monotonic()
            while time.monotonic() < end and time.monotonic() - since < 2 * b.timeouts["bt_reboot"]:
                time.sleep(5.0)
                try:
                    n = b.fault_count()
                except fwu.FwuError:
                    continue
                if n != seen:
                    b.say(f"module restarted at start {n}")
                    seen, since = n, time.monotonic()
                if n > want + 1:
                    break
            self.assertEqual(b.fault_state(), "armed", "the fault was lost: nothing was tested")
            self.assertEqual(seen, want, f"{seen} starts with a module that keeps restarting, expected {want}")
            st = b.status()
            self.assertEqual((st.version, st.running), (self.st0.version, fwu.RUNNING_CONFIRMED), st.text())
        finally:
            b.clear_fault()
            b.hard_reset()
            b.wait_usb(True)
            b.wait_settled()

    @case("fwu.g3.record_failed", needs=("test_build:fault_injection",), start_state=False)
    def test_record_failed(self):
        """An update record that will not write (test build): Start is refused, the unit restarts
        by itself although the PC polls Status every second, and the next update works."""
        b = self.bench
        self._fault_build()
        self.pin_reset_settled()
        b.wait_healthy()
        img = self.newer()
        if b.cfg.layout == fwu.LAYOUT_COPY_INSTALL:      # the first Start only makes the backup copy
            with b.usb() as d:
                fl = fwu.FwuLink(d)
                self.assert_result(fwu.start_session(fl, img), fwu.OK, "Start, so that a backup exists")
                fl.abort()
        b.arm_fault(fb.FAULT_RECORD, block=1)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            self.assert_result(fl.start(img), fwu.OK, "Start with one copy of its record not written")
            self.assertEqual(b.fault_state(), "struck", "no record was written: nothing was tested")
            fl.abort()
        b.arm_fault(fb.FAULT_RECORD, block=2)
        with b.usb() as d:
            st = fwu.FwuLink(d).start(img)
        self.assertEqual(b.fault_state(), "struck", "no record was written: nothing was tested")
        self.assert_result(st, fwu.FLASH_ERROR if b.cfg.layout == fwu.LAYOUT_AB else fwu.RECORDS_FULL,
                           "Start whose record will not write")
        self._restarts_and_updates(img)

    @case("fwu.g3.end_record_failed", needs=("test_build:fault_injection",), start_state=False)
    def test_end_record_failed(self):
        """End whose install record will not write (test build): End says so, the session is over,
        the unit restarts on the firmware it had. With one copy written, End and the update work."""
        b = self.bench
        self._fault_build()
        self.pin_reset_settled()
        code = fwu.FLASH_ERROR if b.cfg.layout == fwu.LAYOUT_AB else fwu.RECORDS_FULL
        # With the drive idle the unit may restart soon after the refusal: the answer must still
        # arrive. It was lost on unit E, option 1 fw 7a380696 (23 Dec 2026).
        for n in range(3):
            b.wait_healthy()
            self.send_no_end(self.newer())
            time.sleep(12.0)                 # the unit takes 10 s without an access as idle
            b.arm_fault(fb.FAULT_RECORD, block=2)
            with self.subTest(drive="idle", n=n + 1), b.usb() as d:
                self.assert_result(fwu.FwuLink(d).end(), code, "End whose record will not write, the drive idle")
            self.assertEqual(b.wait_struck(30), "struck", "no record was written: nothing was tested")
            self.assertTrue(b.wait_usb(False, b.timeouts["bt_reboot"]) or b.usb_present(), "no restart")
            self.assertTrue(b.wait_usb(True), "the unit did not come back")
            self.assertEqual(b.wait_settled().status.version, self.st0.version, "not the firmware it had")
        b.wait_healthy()
        img = self.newer()
        self.send_no_end(img)
        b.arm_fault(fb.FAULT_RECORD, block=2)
        drive = b.drive()
        if drive is not None:                # holds the restart for 10 s: time for the checks below
            path = drive / "FWUTEST.BIN"
            self._write_through(path, bytes(65536))
            path.unlink(missing_ok=True)
        with b.usb() as d:
            fl = fwu.FwuLink(d)
            st = fl.end()
            self.assertEqual(b.fault_state(), "struck", "no record was written: nothing was tested")
            self.assert_result(st, code, "End whose record will not write")
            self.assert_result(fl.abort(), fwu.NO_SESSION, "Abort after it: the session is over")
            self.assert_result(fl.start(img), code, "Start before the unit has restarted")
        self._restarts_and_updates(img, one_copy=True)

    def _restarts_and_updates(self, img, one_copy: bool = False) -> None:
        """After a record that did not write: a restart on the firmware it had, then an update."""
        b = self.bench
        t0 = time.monotonic()
        while b.usb_present() and time.monotonic() - t0 < b.timeouts["bt_reboot"]:
            b.try_status()
            time.sleep(1.0)
        took = time.monotonic() - t0
        self.assertFalse(b.usb_present(), f"no restart in {took:.0f} s while the PC polled Status")
        b.say(f"restarted {took:.0f} s after the refusal")
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        out = b.wait_settled()
        self.assertEqual(out.status.version, self.st0.version, out.status.text())
        rec = b.read_records()
        self.assertIsNotNone(rec.current, "no current status page after the restart")
        b.wait_healthy()
        if one_copy:
            self.send_no_end(self.newer(b.capability()))
            b.arm_fault(fb.FAULT_RECORD, block=1)
            self.end_usb()                       # one good copy is enough: End says ok
            t_end = time.monotonic()
            self.assertEqual(b.wait_struck(30), "struck", "no record was written: nothing was tested")
            out = b.wait_settled(img.version, t_end)
        else:
            _, out = self.update_usb(self.newer(b.capability()))
        self.assert_settled(out, img.version, fwu.LAST_OK)

    # --- the reset after End while the PC uses the unit's drive ----------------------------
    def _drive_or_skip(self) -> Path:
        d = self.bench.drive()
        if d is None:
            self.skipTest("the unit's drive is not there (no SD card?), or several removable drives: "
                          "set usb_drive in the bench file")
        return d

    @staticmethod
    def _write_through(path: Path, data: bytes) -> None:
        with open(path, "ab", buffering=0) as f:
            f.write(data)
            os.fsync(f.fileno())

    @case("fwu.g3.drive_busy")
    def test_drive_busy(self):
        """A file copied to the unit's drive while the update ends: the reset waits until the drive
        has been idle for 10 s and the file is whole; a PC that never stops reading holds it for
        about a minute at most."""
        b = self.bench
        drive = self._drive_or_skip()
        path = drive / "FWUTEST.BIN"
        chunk = bytes(range(256)) * 256      # 64 KB
        path.unlink(missing_ok=True)
        img = self.newer()
        self.send_no_end(img)
        n = 0
        try:
            self.end_usb()
            t_end = time.monotonic()
            while time.monotonic() - t_end < 25.0:
                self._write_through(path, chunk)
                n += 1
                time.sleep(0.5)
                self.assertTrue(b.usb_present(), "the unit reset while the PC was writing its drive")
            t_last = time.monotonic()
            self.assertTrue(b.wait_usb(False, 30.0), "no reset after the PC stopped writing")
            idle = time.monotonic() - t_last
            b.say(f"{n} blocks written; the reset came {idle:.0f} s after the last write")
            self.assertGreater(idle, 7.0, "the reset did not wait for the drive to be idle")
            out = b.wait_settled(img.version, t_end)
            self.assert_settled(out, img.version, fwu.LAST_OK)
            end = time.monotonic() + 60.0
            while not path.exists() and time.monotonic() < end:
                time.sleep(1.0)
            self.assertTrue(path.exists(), "the file is not on the drive after the update")
            self.assertEqual(path.read_bytes(), chunk * n, "the file written during the update is damaged")
            # reads only, so that the reset at the limit cannot damage the card's file system
            back = b.release_for(b.capability())
            self.send_no_end(back, allow_older=True)
            self.end_usb()
            t_end = time.monotonic()
            gone, limit = None, b.timeouts["port_gone"] + 10.0
            while time.monotonic() - t_end < limit:
                if not b.raw_read(path) and b.wait_usb(False, 3.0):
                    gone = time.monotonic() - t_end
                    break
                time.sleep(0.5)
            self.assertIsNotNone(gone, f"a PC that keeps reading the drive held the update for over {limit:.0f} s")
            b.say(f"the reset came {gone:.0f} s after End while the PC kept reading")
            self.assertGreater(gone, 30.0, "the reset did not wait for the reads: did they reach the unit?")
            out = b.wait_settled(back.version, t_end)
            self.assert_settled(out, back.version, fwu.LAST_OK)
        finally:
            end = time.monotonic() + 60.0
            while not drive.exists() and time.monotonic() < end:
                time.sleep(1.0)
            try:
                path.unlink(missing_ok=True)
            except OSError as e:
                b.say(f"could not delete {path}: {e}")

    @case("fwu.g3.bt_reconnect", needs=("classic",), layouts=(2,))
    def test_bt_reconnect(self):
        """A reboot on disconnect held by a session, and the host reconnects before it ends: the
        host keeps its link, and the reboot comes once it disconnects."""
        b = self.bench
        self._arm_reboot_and_disconnect(session=True)
        time.sleep(5.0)
        bt = self._bt_ready()
        try:
            with b.usb() as d:
                fwu.FwuLink(d).abort()
            self.assertIsNone(self._wait_software_reset(40.0), "the unit rebooted under a connected host")
            self.bt_status0(bt)
        finally:
            bt.close()
        took = self._wait_software_reset(b.timeouts["bt_reboot"])
        self.assertIsNotNone(took, "the held reboot was dropped: none after the host disconnected")
        b.say(f"rebooted {took:.0f} s after the host disconnected")
        b.wait_settled()

    @case("fwu.g3.held_reset_logging", how="P", layouts=(2,), needs=("battery",))
    def test_held_reset_logging(self):
        """A restart that must still run waits for a recording to end and does not cut it; one
        that must not cut a recording is dropped."""
        # The restart is the one for Bluetooth advertising that will not start. It is made due by
        # writing hal_FwUpdate.c's deferredReset through the ST-Link: 2 must still run, 1 is
        # dropped while sensing. A real module failure is not tested.
        b = self.bench
        root = self._drive_or_skip()
        due = b.symbol("deferredReset")
        files = lambda: {p: p.stat().st_size for p in root.rglob("*") if p.is_file()}
        for kind, runs in ((2, True), (1, False)):
            with self.subTest(kind=kind):
                self.pin_reset_settled()
                b.wait_healthy()
                had = files()
                b.prompt("Unplug USB-C, then start logging with the button.")
                self.assertTrue(b.ask_yes("Do the LEDs show that it is logging?"), "not logging: nothing was tested")
                self.assert_no_reset_since_pin("before the restart was made due")
                self.assertEqual(b.read(due, 1), b"\0", "a restart is already held")
                b.write_byte(due, kind)
                self.assertIsNone(self._wait_software_reset(30.0), "the restart cut the recording")
                if runs:
                    self.assertEqual(b.read(due, 1), bytes([kind]), "the restart is no longer held")
                b.prompt("Stop logging with the button. Leave USB-C out.")
                took = self._wait_software_reset(b.timeouts["bt_reboot"] if runs else 40.0)
                if runs:
                    self.assertIsNotNone(took, "the restart never came after the recording ended")
                    b.say(f"restarted {took:.0f} s after logging stopped")
                    time.sleep(15.0)
                    self.assertEqual(b.handoff().failed_starts, 0, "the start counts as a failed one")
                else:
                    self.assertIsNone(took, "a restart that should have been dropped came")
                b.prompt("Plug USB-C back in.")
                self.assertTrue(b.wait_usb(True), "the unit did not come back on USB")
                b.wait_settled(self.st0.version)
                end = time.monotonic() + 30.0
                while b.drive() is None and time.monotonic() < end:
                    time.sleep(1.0)
                new = {str(p): n for p, n in files().items() if p not in had or n > had[p]}
                b.ev.log("recording", kind=kind, files=new)
                self.assertTrue(any(new.values()), "no recording on the card")
                b.say(f"recorded: {new}")

    @case("fwu.g3.cdc_stall")
    def test_cdc_stall(self):
        """A PC that sends commands and stops reading the replies: no watchdog reset, and whole
        replies again once it reads."""
        b = self.bench
        self.pin_reset_settled()
        b.wait_healthy()
        ask = fwu.frame(fwu.CMD_GET, 0x01, DOCK_INFOMEM, bytes([128, 0, 0]))
        d = fwu.DockSerial(b.cfg.usb_port, timeout_s=2.0)
        waiting = []
        try:
            d.ser.write_timeout = 1.0
            end = time.monotonic() + 40.0    # four watchdog periods
            while time.monotonic() < end:
                try:
                    d.ser.write(ask)
                except (OSError, ValueError):
                    pass                     # the unit has stopped taking commands: that is the point
                waiting.append(d.ser.in_waiting)
                time.sleep(0.02)
        finally:
            d.close()
        full = waiting[-1] == waiting[-50] if len(waiting) > 50 else False
        b.say(f"{len(waiting)} commands, {waiting[-1]} bytes unread; the PC's buffer {'filled' if full else 'never filled'}")
        h = b.handoff()
        self.assertNotIn("independent watchdog", h.causes, f"a PC that stopped reading reset the unit: {h.text()}")
        self.assertTrue(b.usb_present(), "the USB port went")
        self.assertTrue(full, "the PC's buffer never filled, so the unit never had to wait: nothing was tested")
        time.sleep(3.0)
        self.assertEqual(b.status().version, self.st0.version, "no whole reply once the PC reads again")

    @case("fwu.g3.dock_and_usb", how="P", needs=("dock",))
    def test_dock_and_usb(self):
        """Docked with USB-C already in (DEV-1650): USB-C keeps the link, so the dock UART stays
        silent and the update commands are on USB only."""
        # One wired link at a time (LogAndStream_setupDock): USB-C was connected first, so
        # docking does not take the link, and the dock UART is never brought up. The earlier
        # version of this case expected the dock to keep answering its version query; with
        # DEV-1650 it answers nothing (unit C, 16 Dec 2026: COM37 silent for 15 s).
        b = self.bench
        self.assertIsNotNone(b.capability(), "no update commands on USB before docking")
        b.prompt("Put the unit in its dock (dock USB to the PC) AND keep the USB-C cable plugged into the unit.")
        try:
            heard = []
            with fwu.DockSerial(b.cfg.dock_port, dock=True) as d:
                end = time.monotonic() + 15.0      # past the few seconds docking takes to settle
                while time.monotonic() < end:
                    for what, ask in (("its version", lambda: d.request(fwu.CMD_GET, 0x01, DOCK_VER)),
                                      ("the update capability", lambda: fwu.FwuLink(d).capability())):
                        try:
                            heard.append((what, ask()))
                        except fwu.DockError:
                            pass
                    time.sleep(1.0)
            self.assertEqual(heard, [], f"the dock UART answered while USB-C owns the link: {heard[:2]}")
            b.say("dock UART silent for 15 s: USB-C keeps the link (DEV-1650)")
            self.assertIsNotNone(b.capability(), "USB lost the update commands while docked")
            st = b.status()
            self.assertEqual((st.running, st.session), (fwu.RUNNING_CONFIRMED, fwu.SESSION_IDLE),
                             f"the unit changed state when docked: {st.text()}")
            # The factory test takes the SD card and must hand it back to USB, its owner, or
            # USB loses the update commands until a replug
            d = fwu.DockSerial(b.cfg.usb_port, timeout_s=5.0)
            try:
                d.ser.write(fwu.frame(fwu.CMD_SET, DOCK_TEST, 0))
                end, line = time.monotonic() + FACTORY_LIMIT_S, ""
                while "TEST END" not in line and time.monotonic() < end:
                    line = d.ser.readline().decode("utf-8", "replace")
            finally:
                d.close()
            self.assertIn("TEST END", line, "the factory test did not end")
            time.sleep(3.0)
            self.assertIsNotNone(b.capability(), "USB lost the update commands after the factory test")
            # Only noted: on main, and so in option 1, the test hands the card to the dock
            b.say(f"the unit's drive on USB after the factory test: {b.drive() or 'gone'}")
        finally:
            b.prompt("Take the unit out of the dock (USB-C stays plugged in).")

    @case("fwu.g3.timings", start_state=False)
    def test_timings(self):
        """Every USB update of this run: transfer rate, time offline, time to confirm."""
        self._write_timings("usb")

    def _write_timings(self, link: str):
        b = self.bench
        rows = [r for r in b.timings if r["link"] == link]
        if not rows:
            self.skipTest(f"no whole update over {link} in this run")
        path = b.ev.run_dir / f"timings_{link}.csv"
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        rates = [r["rate_Bps"] for r in rows]
        b.say(f"{link}: {len(rows)} updates, {min(rates)}-{max(rates)} B/s; written to {path}")


# =====================================================================================
class G4Bluetooth(BenchCase):
    """G4 Bluetooth update (DEV-1178), over Classic. G4BluetoothBle runs the same over BLE.

    Run on an option N + Bluetooth build. USB-C stays plugged in so the bench
    can check and recover the unit; the battery and power_cut cases unplug it.
    In the order to run them: the commands and cut-off commands first, because
    every later case that drops the link depends on them."""
    LINK = "classic"

    @classmethod
    def item_name(cls, m) -> str:
        return f"{m.item}@{cls.LINK}"

    def link_needs(self) -> tuple:
        return (self.LINK,)

    def setUp(self):
        self.links = []
        super().setUp()

    def close_links(self):
        for fl in self.links:
            self.bench.bt_close(fl)
        self.links = []

    def bt(self, **kw) -> fwu.FwuBtLink:
        fl = self.bench.bt(self.LINK, **kw)
        self.links.append(fl)
        return fl

    def reopen(self) -> fwu.FwuBtLink:
        """A fresh link, the old ones closed first (a Classic COM port opens once)."""
        self.close_links()
        return self.bt()

    def bt_status(self) -> fwu.Status:
        fl = self.reopen()
        try:
            return fl.status()
        finally:
            self.bench.bt_close(fl)

    def start_state(self):
        super().start_state()
        probe = self.bt_up().probe()
        self.close_links()
        self.assertIsInstance(probe, fwu.Capability, f"no Bluetooth update on this build (probe: {probe})")

    def update_bt(self, img, allow_older=False, fl=None):
        b = self.bench
        fl = fl or self.bt()
        rep = fwu.send_image(fl, img, fb.BLOCK_BT, allow_older)
        t_end = time.monotonic()
        b.bt_no_reply[self.LINK] = b.bt_no_reply.get(self.LINK, 0) + fl.reconnects
        self.close_links()
        out = fwu.wait_outcome_bt(self.reopen, t_end, img.version, b.timeouts["settle"])
        self.close_links()
        self.record_timing(self.LINK, rep, out, retries=fl.retries, reconnects=fl.reconnects)
        b.ev.log("settled", status=out.status.text(), states=out.states)
        return rep, out

    def nack(self, fl, cmd, what) -> fwu.Status:
        r = fl.exchange(fwu.corrupt(cmd))
        self.assertEqual(r.kind, "nack", f"{what}: a corrupted command got {r.kind}")
        st = fwu.Status.parse(r.payload)
        self.assert_result(st, fwu.BAD_CHECK, what)
        return st

    def data_reply(self, fl, cmd) -> fwu.Status:
        r = fl.exchange(cmd)
        self.assertEqual(r.kind, "ack", f"data command answered {r.kind}")
        return fwu.Status.parse(r.payload)

    # --- helpers for the cases below ----------------------------------------------------
    def bt_up(self, timeout_s: float | None = None) -> fwu.FwuBtLink:
        """A link the firmware answers on. After a reset the module can take up to about 90 s,
        so this opens it again until GET_FW_VERSION is answered. Works on any firmware."""
        b = self.bench
        end = time.monotonic() + (timeout_s or b.timeouts["bt_up"])
        while True:
            self.close_links()
            try:
                fl = self.bt()
                if len(b.bt_simple(fl, GET_FW_VERSION, answer_len=7)) == 7:
                    return fl
                why = "GET_FW_VERSION: the answer was cut short"
            except (fwu.FwuError, *fwu.link_errors()) as e:
                why = str(e)
            if time.monotonic() > end:
                self.fail(f"no Bluetooth connection: {why}")
            time.sleep(3.0)

    def assert_route(self, st: fwu.Status, route: int) -> None:
        """Status byte 12: option 1 names how the last successful update came, option 2 sends 0."""
        want = route if self.bench.cfg.layout == fwu.LAYOUT_AB else fwu.ROUTE_NONE
        self.assertEqual(st.route, want, f"status byte 12: {st.text()}")

    def wait_new_version(self, img, t_end) -> fwu.Outcome:
        """The links closed, then the unit back over Bluetooth and settled on `img`."""
        self.close_links()
        out = fwu.wait_outcome_bt(self.reopen, t_end, img.version, self.bench.timeouts["settle"])
        self.close_links()
        self.assert_settled(out, img.version, fwu.LAST_OK)
        return out

    def cut(self, fl, cmd: bytes, n: int) -> str | None:
        """Send the first `n` bytes of `cmd`, drop the link and connect again (DEV-1645).

        Returns None when the ST-Link shows that the unit itself saw the disconnect and the new
        connect: only those make the firmware give the cut command up. Otherwise what was not
        seen, and the caller must not call the round good or bad. The next command is the
        caller's, and must be sent once, with exchange() or bt_simple(): a retry would hide a
        command the unit swallowed."""
        b = self.bench
        b.ev.log("cut_command", command=cmd[:1].hex(), sent=n, of=len(cmd))
        fl.port.reset_input_buffer()
        fl.port.write(cmd[:n])
        got = fl.port.read(1)
        self.assertEqual(got, b"", f"{n} of {len(cmd)} bytes of {cmd[0]:#04x} got a reply")
        b.bt_close(fl)
        dropped = b.wait_bt_connected(False, 15.0)
        time.sleep(1.0)
        fl.reconnect()
        if not dropped:
            return "the unit was not seen to notice the disconnect"
        if not b.wait_bt_connected(True, 10.0):
            return "the unit was not seen to notice the new connection"
        return None

    def after_failed_cut(self) -> fwu.FwuBtLink:
        """A cut command may still be pending in the unit: reset it before anything else is sent."""
        b = self.bench
        self.close_links()
        b.hard_reset()
        b.wait_usb(True)
        b.wait_healthy()
        return self.bt_up()

    def stream_cmd(self, fl, cmd: bytes) -> fwu.Status:
        """One update command while the unit streams: its status reply, found inside the stream
        data. The reply CRC (2 bytes) must be on."""
        fl.port.reset_input_buffer()
        fl.port.write(cmd)
        buf, end = bytearray(), time.monotonic() + self.bench.timeouts["bt_reply"]
        while time.monotonic() < end:
            buf += fl.port.read(max(1, fl.port.in_waiting))
            r = fwu.find_bt_status(buf, fl.crc_mode)
            if r is not None:
                self.assertEqual(r.kind, "ack", f"{cmd[0]:#04x} while streaming")
                return fwu.Status.parse(r.payload)
        self.fail(f"no reply to {cmd[0]:#04x} while streaming ({len(buf)} bytes came)")

    def drop_reply(self, fl, opcode: int, sent: list) -> None:
        """Lose the unit's next reply to `opcode`, once: the unit answers, the client sees nothing.
        `sent` collects the opcode of every command written."""
        real, left = fl.exchange, [1]

        def exchange(cmd):
            sent.append(cmd[0])
            r = real(cmd)
            if cmd[0] == opcode and left[0]:
                left[0] = 0
                raise fwu.BtNoReply("the test dropped this reply")
            return r
        fl.exchange = exchange
        self.addCleanup(setattr, fl, "exchange", real)

    def unplug_usb(self, why: str) -> float:
        """The operator pulls USB-C at NOW; returns when it went."""
        b = self.bench
        b.prompt(f"{why} Hold the USB-C cable. Press Enter, then unplug it at NOW and leave it out.")
        print("\n>>> NOW: unplug USB-C <<<\n", flush=True)
        self.assertTrue(b.wait_usb(False, 60.0), "USB-C was not unplugged")
        return time.monotonic()

    def plug_usb(self) -> None:
        self.bench.prompt("Plug the USB-C cable back in.")
        self.assertTrue(self.bench.wait_usb(True), "no USB after plugging USB-C back in")

    def wait_battery_reading(self, t_unplugged: float) -> None:
        """Copy-install answers 6 for the first 60 s off external power, at any charge."""
        if self.bench.cfg.layout == fwu.LAYOUT_COPY_INSTALL:
            time.sleep(max(0.0, t_unplugged + BATTERY_SETTLE_S + 5.0 - time.monotonic()))

    # --- the cases ----------------------------------------------------------------------
    @case("fwu.g4.capability")
    def test_capability(self):
        """Capability as the first command: FF EC, the layout, boot stage version, largest block 48."""
        cap = self.bt().probe()
        self.assertIsInstance(cap, fwu.Capability, f"probe: {cap}")
        self.bench.say(cap.text())
        self.assertEqual(cap.layout, self.bench.cfg.layout)
        self.assertEqual(cap.boot_version, self.bench.boot_version)
        self.assertEqual(cap.max_block, fb.BLOCK_BT)

    @case("fwu.g4.bt_regression", start_state=False)
    def test_bt_regression(self):
        """Bluetooth commands/test_bt_cmds.py on this build: passes as on main (the parser changed)."""
        if self.LINK != "classic":
            self.skipTest("test_bt_cmds.py runs over the Classic COM port")
        b = self.bench
        saved = b.read(fwu.INFOMEM_ADDR, fb.INFOMEM_SIZE)        # it resets the configuration and calibration
        script = HERE.parent / "Bluetooth commands" / "test_bt_cmds.py"
        env = {**os.environ, "PYTHONPATH": str(HERE.parent)}
        try:
            r = subprocess.run([sys.executable, str(script), b.cfg.bt_classic_port], cwd=str(HERE.parent), env=env,
                               capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=3600)
            text = r.stdout + r.stderr
            b.ev.save("test_bt_cmds.txt", text)
        finally:
            if b.read(fwu.INFOMEM_ADDR, len(saved)) != saved:
                b.say("test_bt_cmds.py changed the settings: putting them back")
                b.write_infomem(saved)
                b.wait_usb(True)
                b.wait_healthy()
        ran, skipped, ok = unittest_outcome(text)
        b.say(f"test_bt_cmds.py: {ran} tests, {skipped} skipped, exit code {r.returncode}")
        self.assertGreater(ran - skipped, 0, "test_bt_cmds.py ran no test (its port did not open?): see test_bt_cmds.txt")
        self.assertTrue(ok and r.returncode == 0, "test_bt_cmds.py failed: see test_bt_cmds.txt in the evidence")

    @case("fwu.g4.cut_command", needs=("elf",))
    def test_cut_command(self):
        """An update command cut off at each point that matters, the link dropped, connected again: the
        next command, sent once, is answered; the session and its offset are kept (DEV-1645)."""
        img = self.newer()
        fl = self.bt()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")     # copy-install: the backup is made here
        fl.abort()
        data, start, abort = fwu.bt_data(96, img.data[96:144]), fwu.bt_start(img), fwu.bt_command(fwu.BT_ABORT)
        bad = []
        for name, cmd, n, in_session in (("data", data, 1, True), ("data", data, 28, True), ("data", data, 55, True),
                                         ("abort", abort, 1, True), ("abort", abort, 2, True),
                                         ("start", start, 8, False)):
            what = f"{name} cut after {n} of {len(cmd)} bytes"
            want = (fwu.SESSION_IDLE, None)
            if in_session:
                self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")
                for off in (0, 48):
                    fl.data(off, img.data[off:off + 48])
                want = (fwu.SESSION_RECEIVING, 96)
            verdict = self.cut(fl, cmd, n)
            if verdict:
                verdict = f"inconclusive: {verdict}"
            else:
                try:
                    st = self.data_reply(fl, fwu.bt_command(fwu.BT_STATUS))
                    got = (st.session, st.next_offset if in_session else None)
                    if got != want:
                        verdict = f"the session changed: {st.text()}"
                    elif in_session:
                        st = self.data_reply(fl, data)
                        if (st.result, st.next_offset) != (fwu.OK, 144):
                            verdict = f"the whole command sent again was refused: {st.text()}"
                except (AssertionError, fwu.FwuError, *fwu.link_errors()) as e:
                    verdict = f"the command after the reconnect: {e}"
            self.bench.say(f"{what}: {verdict or 'answered at once, nothing lost'}")
            if verdict:
                bad.append(f"{what}: {verdict}")
                fl = self.after_failed_cut()
            elif in_session:
                fl.abort()
        self.assertEqual(bad, [], "a cut-off command (DEV-1645):\n  " + "\n  ".join(bad))

    @case("fwu.g4.cut_settings", needs=("elf",))
    def test_cut_settings(self):
        """A settings write (SET_INFOMEM, 132 bytes) cut off with no update open, three times: two normal
        commands, each sent once, are answered after the reconnect, and no setting changes (DEV-1645)."""
        b = self.bench
        saved = b.read(fwu.INFOMEM_ADDR, fb.INFOMEM_SIZE)
        cmd = bytes([SET_INFOMEM, 128, 0, 0]) + saved[:128]      # what is there already
        bad = []
        for n in (2, 12, 131):
            what = f"cut after {n} of {len(cmd)} bytes"
            # the control: a plain disconnect and reconnect is answered at once
            fl = self.bt_up()
            b.bt_close(fl)
            self.assertTrue(b.wait_bt_connected(False, 15.0), "control: the unit did not notice the disconnect")
            time.sleep(1.0)
            fl.reconnect()
            self.assertTrue(b.wait_bt_connected(True, 10.0), "control: the unit did not notice the connection")
            self.assertEqual(len(b.bt_simple(fl, GET_FW_VERSION, answer_len=7)), 7, "control: no whole answer")
            verdict = self.cut(fl, cmd, n)
            if verdict:
                verdict = f"inconclusive: {verdict}"
            else:
                try:
                    if len(b.bt_simple(fl, GET_FW_VERSION, answer_len=7)) != 7:
                        verdict = "GET_FW_VERSION after the reconnect: the answer was cut short"
                    self.bt_status0(fl.port)
                except (AssertionError, fwu.FwuError, *fwu.link_errors()) as e:
                    verdict = f"the commands after the reconnect: {e}"
            self.close_links()
            if verdict:
                self.after_failed_cut()
                self.close_links()
            now = b.read(fwu.INFOMEM_ADDR, len(saved))
            if now != saved:
                diff = [i for i, (x, y) in enumerate(zip(now, saved)) if x != y]
                b.ev.save(f"infomem_after_cut_{n}.bin", now)
                verdict = f"{verdict + '; ' if verdict else ''}{len(diff)} setting byte(s) changed, first at {diff[0]:#06x}"
                b.write_infomem(saved)
                b.wait_usb(True)
                b.wait_healthy()
            b.say(f"{what}: {verdict or 'answered at once, settings unchanged'}")
            if verdict:
                bad.append(f"{what}: {verdict}")
        self.assertEqual(bad, [], "a cut-off settings write (DEV-1645):\n  " + "\n  ".join(bad))

    @case("fwu.g4.parser_stall", needs=("elf",))
    def test_parser_stall(self):
        """Half a data command, then silence: no reply; after a reconnect, one status, sent once, is
        answered (I15) and the update carries on."""
        img = self.newer()
        fl = self.bt()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")
        for off in (0, 48):
            fl.data(off, img.data[off:off + 48])
        unseen = self.cut(fl, fwu.bt_data(96, img.data[96:144]), 28)
        self.assertIsNone(unseen, f"inconclusive: {unseen}")
        try:
            st = self.data_reply(fl, fwu.bt_command(fwu.BT_STATUS))     # once: a retry would hide a lost command
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 96), f"I15: {st.text()}")
            for off in (96, 144, 192):
                st = self.data_reply(fl, fwu.bt_data(off, img.data[off:off + 48]))
                self.assert_result(st, fwu.OK, f"block at {off} after the reconnect")
        except (AssertionError, fwu.FwuError):
            self.after_failed_cut()
            raise
        fl.abort()

    @case("fwu.g4.sd_sync")
    def test_sd_sync(self):
        """SD sync mode set in the config: capability gets a bare FE, never FE ED. Config restored."""
        if self.LINK != "classic":
            self.skipTest("SD sync mode is Classic only (BLE is off in it)")
        b = self.bench
        at = bytes([1, SD_SYNC_BYTE & 0xFF, SD_SYNC_BYTE >> 8])
        with b.usb() as d:
            r = d.request(fwu.CMD_GET, 0x01, DOCK_INFOMEM, at)
            self.assertEqual(r.code, fwu.CMD_RSP, "could not read the config byte")
            orig = r.data[-1]
        # Set and put back with the link open: a disconnect while the setting is on makes the
        # firmware switch Bluetooth off, and a settings write over USB does not switch it on again.
        fl = self.bt_up()
        try:
            with b.usb() as d:
                d.request(fwu.CMD_SET, 0x01, DOCK_INFOMEM, at + bytes([orig | SD_SYNC_BIT]))
            time.sleep(2.0)
            self.assertEqual(fl.probe(), "sd_sync", "capability in SD sync mode did not get a bare NACK")
            r = fl.exchange(fwu.bt_command(fwu.BT_STATUS))
            self.assertEqual(r.kind, "bare_nack", "status in SD sync mode did not get a bare NACK")
        finally:
            with b.usb() as d:
                d.request(fwu.CMD_SET, 0x01, DOCK_INFOMEM, at + bytes([orig]))
            time.sleep(2.0)
            self.close_links()
        self.assertIsInstance(self.bt_up().probe(), fwu.Capability, "not back to normal after restoring the config")

    @case("fwu.g4.no_ota_firmware", needs=("baseline",), start_state=False)
    def test_no_ota_firmware(self):
        """A release from before the boot stage: capability gets no update reply (it may answer FF 0F: the
        command's last byte, 10, is GET_CONFIG_SETUP_BYTES to it); the next normal command is answered."""
        b = self.bench
        b.flash_clean(b.cfg.baseline_hex)
        self.assertTrue(b.wait_usb(True), "the baseline release did not come up")
        fl = self.bt_up()
        self.assertIsNone(fl.probe(), "firmware without the Bluetooth update answered capability")
        b.bt_simple(fl, GET_FW_VERSION, answer_len=7)

    @case("fwu.g4.update")
    def test_update(self):
        """A whole update over Bluetooth: End OK; after reconnecting, the new version confirmed. I1-I15."""
        img = self.newer()
        rep, out = self.update_bt(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_route(out.status, fwu.ROUTE_BT)
        self.assert_invariants(self.bench.status(), changed=self.target_locs())

    @case("fwu.g4.update_back")
    def test_update_back(self):
        """Back to the previous version with 'allow older': confirmed."""
        b = self.bench
        img = self.newer()
        self.update_bt(img)
        cap = b.capability()
        self.before = b.snapshot("newer")
        rep, out = self.update_bt(b.release_for(cap), allow_older=True)
        self.assert_settled(out, b.release_version, fwu.LAST_OK)
        self.assert_invariants(b.status(), changed=self.target_locs(cap))

    @case("fwu.g4.status_route")
    def test_status_route(self):
        """The status over Bluetooth is 13 bytes on both options. Byte 12: option 1 says USB after an update
        over USB (fwu.g4.update checks Bluetooth); option 2 always 0."""
        img = self.newer()
        _, out = self.update_usb(img)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        fl = self.bt_up()
        r = fl.exchange(fwu.bt_command(fwu.BT_STATUS))
        self.assertEqual(len(r.payload), fwu.BT_STATUS_LEN)
        self.assertEqual(fl.port.read(1), b"", "bytes after the 13 of the status")
        st = fwu.Status.parse(r.payload)
        self.assertEqual((st.version, st.last_update), (img.version, fwu.LAST_OK), st.text())
        self.assert_route(st, fwu.ROUTE_USB)

    @case("fwu.g4.bad_crc")
    def test_bad_crc(self):
        """One byte of each kind of command corrupted: FE ED + result 17, nothing changes (I13), the resend works."""
        img = self.newer()
        fl = self.bt()
        for name, cmd in (("capability", fwu.bt_command(fwu.BT_CAPABILITY)), ("status", fwu.bt_command(fwu.BT_STATUS))):
            with self.subTest(name):
                self.nack(fl, cmd, name)
                self.assertEqual(fl.exchange(cmd).kind, "ack", f"{name} resent")
        with self.subTest("start"):
            st = self.nack(fl, fwu.bt_start(img), "start")
            self.assertEqual(st.session, fwu.SESSION_IDLE, "a corrupted start opened a session")
            self.assert_result(fwu.start_session(fl, img), fwu.OK, "start resent")
        with self.subTest("data"):
            st = self.nack(fl, fwu.bt_data(0, img.data[:48]), "data")
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 0), "I13: a corrupted block moved the session")
            self.assertEqual(fl.data(0, img.data[:48]).next_offset, 48, "data resent")
        with self.subTest("end"):
            st = self.nack(fl, fwu.bt_command(fwu.BT_END), "end")
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 48), "I13: a corrupted end changed the session")
        with self.subTest("abort"):
            st = self.nack(fl, fwu.bt_command(fwu.BT_ABORT), "abort")
            self.assertEqual(st.session, fwu.SESSION_RECEIVING, "I13: a corrupted abort ended the session")
            self.assertEqual(fl.abort().session, fwu.SESSION_IDLE, "abort resent")

    @case("fwu.g4.retries")
    def test_retries(self):
        """The same block corrupted 4 times: three resends, then the client aborts; the old firmware runs."""
        img = self.newer()
        fl = self.bt()
        target = fwu.bt_data(480, img.data[480:528])
        hits = {"n": 0}
        real = fl.exchange

        def exchange(cmd):
            if cmd == target and hits["n"] < 4:
                hits["n"] += 1
                cmd = fwu.corrupt(cmd)
            return real(cmd)
        fl.exchange = exchange
        with self.assertRaises(fwu.FwuError) as cm:
            fwu.send_image(fl, img, fb.BLOCK_BT)
        self.assertIn("update failed", str(cm.exception))
        self.assertEqual(hits["n"], 4, "the block was not sent once and resent three times")
        st = self.bt_status()
        self.assertEqual(st.session, fwu.SESSION_IDLE, "the abort did not end the session")
        self.assertEqual(st.version, self.st0.version)

    @case("fwu.g4.length_field")
    def test_length_field(self):
        """A middle block claiming 32, the last block with the wrong length, a block claiming 64: result 9."""
        img = self.newer()
        fl = self.bt()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")
        for off in (0, 48):
            fl.data(off, img.data[off:off + 48])
        for claim in (32, 64):
            with self.subTest(f"middle block claiming {claim}"):
                st = self.data_reply(fl, fwu.bt_data(96, img.data[96:144], length=claim))
                self.assert_result(st, fwu.BAD_LENGTH, f"length {claim}")
                self.assertEqual(st.next_offset, 96, "a refused block moved the offset")
        last_off = (len(img.data) - 1) // 48 * 48
        off = 96
        while off < last_off:
            off = fl.data(off, img.data[off:off + 48]).next_offset
        last = img.data[last_off:]
        wrong = 48 if len(last) < 48 else 32
        with self.subTest("last block, wrong length"):
            st = self.data_reply(fl, fwu.bt_data(last_off, last, length=wrong))
            self.assert_result(st, fwu.BAD_LENGTH, f"last block claiming {wrong}")
        st = fl.data(last_off, last)
        self.assert_result(st, fwu.OK, "the correct last block")
        self.assertEqual(st.next_offset, len(img.data))
        fl.abort()

    @case("fwu.g4.padding")
    def test_padding(self):
        """The last block padded with 0xA5: accepted; flash after the image's end reads 0xFF (I14)."""
        b = self.bench
        base = self.newer()
        img = base if len(base.data) % 48 else _grow(base, 16)
        fl = self.bt()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")
        off = 0
        while off < len(img.data):
            chunk = img.data[off:off + 48]
            if len(chunk) < 48:
                st = fl._status_reply(fl._command(fwu.bt_data(off, chunk, pad=0xA5)))
            else:
                st = fl.data(off, chunk)
            self.assert_result(st, fwu.OK, f"block at {off}")
            off = st.next_offset
        self.assert_result(fl.end(), fwu.OK, "end")
        t_end = time.monotonic()
        self.close_links()
        out = fwu.wait_outcome_bt(self.reopen, t_end, img.version, b.timeouts["settle"])
        self.close_links()
        self.assert_settled(out, img.version, fwu.LAST_OK)
        tail = (-len(img.data)) % 48
        rec = b.read_records()
        dl = [r for r in rec.records if r.type == fb.DL_START and r.crc == img.crc]
        self.assertTrue(dl, "no DL_START record for the image")
        locs = {dl[-1].loc} | ({1} if b.cfg.layout == fwu.LAYOUT_COPY_INSTALL else set())
        for loc in locs:
            addr = fb.LOCATIONS[b.cfg.layout][loc] + len(img.data)
            got = b.read(addr, tail)
            self.assertEqual(got, b"\xff" * tail, f"I14: padding written at {addr:#010x}: {got.hex()}")

    @case("fwu.g4.offsets")
    def test_offsets(self):
        """Wrong offset, a block repeated unchanged, repeated changed: results 8 (with the offset), 0, 10."""
        img = self.newer()
        fl = self.bt()
        fwu.start_session(fl, img)
        st = self.data_reply(fl, fwu.bt_data(48, img.data[48:96]))
        self.assert_result(st, fwu.BAD_OFFSET, "wrong offset")
        self.assertEqual(st.next_offset, 0, "the reply must carry the offset wanted")
        fl.data(0, img.data[:48])
        st = fl.data(0, img.data[:48])
        self.assert_result(st, fwu.OK, "repeated, unchanged")
        changed = bytearray(img.data[:48])
        changed[40] ^= 0xFF
        st = self.data_reply(fl, fwu.bt_data(0, bytes(changed)))
        self.assert_result(st, fwu.MISMATCH, "repeated, changed")
        st = fl.status()
        self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 48), "a changed repeat moved the session")
        fl.abort()

    @case("fwu.g4.refusals")
    def test_refusals(self):
        """The refusals over Bluetooth: data, End and Abort with no session 12, older 5, below the floor 15,
        End too early 9, wrong product and a bad image CRC 13; after End, start and Abort 1."""
        b = self.bench
        img = b.release_for(self.cap)
        newer = self.newer()
        fl = self.bt()

        def refused(name, cmd, result):
            with self.subTest(name):
                self.assert_result(self.data_reply(fl, cmd), result, name)
        for name, cmd in (("data with no session", fwu.bt_data(0, img.data[:48])),
                          ("End with no session", fwu.bt_command(fwu.BT_END)),
                          ("Abort with no session", fwu.bt_command(fwu.BT_ABORT))):
            # with no session the length field is checked against the last start's image: 48 fits
            refused(name, cmd, fwu.NO_SESSION)
        floor, v = fwu.FLOORS[self.cap.layout], img.version
        older = (v[0], v[1], v[2] - 1) if v[2] else (v[0], v[1] - 1, 255)
        if older >= floor:
            refused("older", fwu.bt_start(fwu.with_version(img, older)), fwu.OLDER)
        below = (floor[0], floor[1], floor[2] - 1) if floor[2] else (floor[0], floor[1] - 1, 255)
        refused("below the floor", fwu.bt_start(fwu.with_version(img, below), allow_older=True), fwu.BELOW_FLOOR)
        # short images, so that End comes within seconds: whole and sane apart from the fault named
        short = fwu.hangs_at_start(_shorten(newer, 0x1000))
        for name, bad in (("wrong product", fwu.with_product(short, 0x7777)), ("bad image CRC", fwu.with_bad_crc(short))):
            with self.subTest(name):
                self.assert_refused(lambda: fwu.send_image(fl, bad, fb.BLOCK_BT), fwu.BAD_IMAGE, name)
                st = fl.status()
                self.assertEqual((st.session, st.version), (fwu.SESSION_IDLE, self.st0.version), f"{name}: {st.text()}")
        self.assert_result(fwu.start_session(fl, newer), fwu.OK, "start")
        fl.data(0, newer.data[:48])
        refused("End before the whole image", fwu.bt_command(fwu.BT_END), fwu.BAD_LENGTH)
        st = fl.status()
        self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, 48), "an early End changed the session")
        fwu.send_image(fl, newer, fb.BLOCK_BT, resume=True)
        t_end = time.monotonic()
        refused("start after End", fwu.bt_start(newer), fwu.BUSY)
        refused("Abort after End", fwu.bt_command(fwu.BT_ABORT), fwu.BUSY)
        self.wait_new_version(newer, t_end)

    @case("fwu.g4.lost_replies")
    def test_lost_replies(self):
        """The replies to start, a data block and End lost on the way: after the reconnect the client reads
        the status and sends none of them twice; the new version comes up."""
        b = self.bench
        path = G3UsbUpdate._drive_or_skip(self) / "FWUTEST.BIN"
        img = self.newer()
        fl = self.bt()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")     # copy-install: the backup is made here
        fl.abort()
        path.unlink(missing_ok=True)
        G3UsbUpdate._write_through(path, bytes(4096))
        for name, op, send, want in (
                ("start", fwu.BT_START, lambda: fl.start(img), (fwu.SESSION_RECEIVING, 0)),
                ("data", fwu.BT_DATA, lambda: fl.data(0, img.data[:48]), (fwu.SESSION_RECEIVING, 48))):
            sent = []
            self.drop_reply(fl, op, sent)
            st = send()
            self.assertEqual((st.session, st.next_offset), want, f"lost reply to {name}: {st.text()}")
            self.assertEqual(sent.count(op), 1, f"{name} was sent again, though the unit had it")
            self.doCleanups()
        fwu.send_image(fl, img, fb.BLOCK_BT, resume=True, end=False)
        # The unit resets about 2 s after End, sooner than a reconnect. A PC reading the unit's
        # drive holds the reset, so the status can be read first.
        stop = threading.Event()

        def keep_reading():
            while not stop.wait(0.5):
                b.raw_read(path)
        reader = threading.Thread(target=keep_reading, daemon=True)
        b.raw_read(path)
        reader.start()
        try:
            sent = []
            self.drop_reply(fl, fwu.BT_END, sent)
            st = fl.end()
            t_end = time.monotonic()
            self.assertEqual(st.session, fwu.SESSION_VERIFIED, f"after the lost reply to End: {st.text()}")
            self.assertEqual(sent.count(fwu.BT_END), 1, "End was sent again, though the unit had it")
        finally:
            stop.set()
            reader.join(10.0)
        self.wait_new_version(img, t_end)
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            try:
                path.unlink()
                break
            except OSError:              # the drive is not back yet
                time.sleep(2.0)

    @case("fwu.g4.link_kept_open")
    def test_link_kept_open(self):
        """The host leaves the link open after End: the unit resets by itself all the same, the old link is
        dead, and a new one finds the new version confirmed."""
        b = self.bench
        img = self.newer()
        fl = self.bt()
        fwu.send_image(fl, img, fb.BLOCK_BT)
        t_end = time.monotonic()
        self.assertTrue(b.wait_usb(False, b.timeouts["port_gone"]), "no reset after End while the link stayed open")
        gone = time.monotonic() - t_end
        try:
            fl.exchange(fwu.bt_command(fwu.BT_STATUS))
            self.fail("the old link still answers after the unit reset")
        except (fwu.FwuError, *fwu.link_errors()) as e:
            b.say(f"reset {gone:.0f} s after End with the link open; the host then sees: {type(e).__name__}: {e}")
        self.wait_new_version(img, t_end)

    @case("fwu.g4.drop_resume")
    def test_drop_resume(self):
        """Link dropped mid-download, back within 60 s: same session and offset; the update completes."""
        img = self.newer()
        fl = self.bt()
        rep = fwu.send_image(fl, img, fb.BLOCK_BT, stop_after=len(img.data) // 3)
        self.close_links()
        time.sleep(5.0)
        fl = self.bt()
        st = self.data_reply(fl, fwu.bt_command(fwu.BT_STATUS))     # once: a retry would hide a lost command
        self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, rep.stopped_at), st.text())
        fwu.send_image(fl, img, fb.BLOCK_BT, resume=True)
        self.wait_new_version(img, time.monotonic())

    @case("fwu.g4.drop_expired")
    def test_drop_expired(self):
        """Link dropped, back after 70 s: no session (12 on data); a new update starts at 0 and completes."""
        img = self.newer()
        fl = self.bt()
        rep = fwu.send_image(fl, img, fb.BLOCK_BT, stop_after=len(img.data) // 4)
        self.close_links()
        time.sleep(70.0)
        fl = self.bt()
        st = fl.status()
        self.assertEqual(st.session, fwu.SESSION_IDLE, st.text())
        off = rep.stopped_at
        self.assert_result(self.data_reply(fl, fwu.bt_data(off, img.data[off:off + 48])), fwu.NO_SESSION, "data")
        rep, out = self.update_bt(img, fl=fl)
        self.assertEqual(rep.start_status.next_offset, 0)
        self.assert_settled(out, img.version, fwu.LAST_OK)

    @case("fwu.g4.one_link")
    def test_one_link(self):
        """A USB session open, then start over Bluetooth, and the other way round: result 3 on the second link."""
        b = self.bench
        if not b.usb_present():
            self.skipTest("needs USB-C plugged in")
        img = self.newer()
        fl = self.bt()
        with b.usb() as d:
            usb = fwu.FwuLink(d)
            self.assert_result(fwu.start_session(usb, img), fwu.OK, "USB start")
            self.assert_result(fl.start(img), fwu.OTHER_LINK, "Bluetooth start while USB has the session")
            self.assert_result(usb.data(0, img.data[:fb.BLOCK_USB]), fwu.OK, "USB carries on")
            usb.abort()
            self.assert_result(fwu.start_session(fl, img), fwu.OK, "Bluetooth start")
            self.assert_result(usb.start(img), fwu.OTHER_LINK, "USB start while Bluetooth has the session")
        self.assert_result(fl.data(0, img.data[:48]), fwu.OK, "Bluetooth carries on")
        fl.abort()

    @case("fwu.g4.sensing")
    def test_sensing(self):
        """A Bluetooth stream mid-download: start, data and End get 2 and the session stays. A stream
        started after End holds the reset until it stops. (Logging: fwu.g4.logging_battery.)"""
        # An SD log cannot be used here: with USB in, START_LOGGING is ACKed and starts nothing.
        img = self.newer()
        fl = self.bt()
        fl.set_crc_mode(fwu.CRC_2BYTES)          # to tell a reply from the stream data around it
        rep = fwu.send_image(fl, img, fb.BLOCK_BT, stop_after=480)
        off = rep.stopped_at
        kept = (fwu.SESSION_RECEIVING, off)
        self._stream(fl, True)
        self.assert_result(self.stream_cmd(fl, fwu.bt_start(img)), fwu.REFUSED_SENSING, "start while streaming")
        st = self.stream_cmd(fl, fwu.bt_data(off, img.data[off:off + 48]))
        self.assert_result(st, fwu.REFUSED_SENSING, "data while streaming")
        self.assertEqual((st.session, st.next_offset), kept, "the session must stay")
        self._stream(fl, False)
        fwu.send_image(fl, img, fb.BLOCK_BT, resume=True, end=False)
        # End is tried only now: option 1 checks that the image is whole before it looks at sensing
        self._stream(fl, True)
        st = self.stream_cmd(fl, fwu.bt_command(fwu.BT_END))
        self.assert_result(st, fwu.REFUSED_SENSING, "End while streaming")
        self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, len(img.data)), "the session must stay")
        self._stream(fl, False)
        self.assert_result(fl.end(), fwu.OK, "End")
        t_end = time.monotonic()
        self._stream(fl, True)
        self.assertGreater(G3UsbUpdate.bt_stream_for(fl.port, 20.0, gapless=True), 0,
                           "the stream after End stopped: the unit reset while streaming")
        st = self.stream_cmd(fl, fwu.bt_command(fwu.BT_STATUS))
        self.assertEqual((st.session, st.version), (fwu.SESSION_VERIFIED, self.st0.version), st.text())
        fl.port.write(bytes([STOP_STREAMING]))       # no check after it: the unit resets at once now
        self.wait_new_version(img, t_end)

    def _stream(self, fl, on: bool) -> None:
        if on:
            self.bench.bt_simple(fl, START_STREAMING)
        else:
            self.assertTrue(G3UsbUpdate.bt_stop_stream(fl.port), "the stream did not stop")

    @case("fwu.g4.battery", how="P", needs=("battery",))
    def test_battery(self):
        """Below 40 % on battery: result 6; the same with USB plugged in: accepted."""
        img = self.newer()
        t0 = self.unplug_usb("The battery must be BELOW 40 %.")
        try:
            self.wait_battery_reading(t0)        # copy-install: a 6 before this says nothing about the charge
            fl = self.bt_up()
            st = fwu.start_session(fl, img)
            if st.result == fwu.OK:
                fl.abort()
                self.skipTest("battery above 40 %: run this when the battery is low")
            self.assert_result(st, fwu.BATTERY, "start on a low battery")
        finally:
            self.close_links()
            self.plug_usb()
        time.sleep(3.0)
        fl = self.bt_up()
        self.assert_result(fwu.start_session(fl, img), fwu.OK, "start on USB power")
        fl.abort()

    @case("fwu.g4.update_battery", how="P", needs=("battery",))
    def test_update_battery(self):
        """A whole update with USB-C out, on a battery well above 40 %, as a customer does it. Copy-install
        refuses it (6) in the first minute after unplugging and accepts it after that."""
        b = self.bench
        img = self.newer()
        fl = self.bt_up()
        t0 = self.unplug_usb("The battery must be WELL ABOVE 40 %.")
        try:
            if b.cfg.layout == fwu.LAYOUT_COPY_INSTALL:
                st = fl.start(img)
                self.assertLess(time.monotonic() - t0, BATTERY_SETTLE_S - 5.0, "too late to check the first minute")
                self.assert_result(st, fwu.BATTERY, "start in the first minute off USB power")
                self.wait_battery_reading(t0)
            st = fwu.start_session(fl, img)
            if st.result == fwu.BATTERY:
                self.skipTest("battery below 40 %: charge it first")
            self.assert_result(st, fwu.OK, "start on battery")
            rep, out = self.update_bt(img, fl=fl)
            self.assertFalse(b.usb_present(), "USB-C came back during the update: it was not on battery")
            self.assert_settled(out, img.version, fwu.LAST_OK)
            self.assert_route(out.status, fwu.ROUTE_BT)
        finally:
            self.close_links()
            self.plug_usb()
        b.wait_settled()
        self.assert_invariants(b.status(), changed=self.target_locs())

    @case("fwu.g4.logging_battery", how="P", needs=("battery",))
    def test_logging_battery(self):
        """An SD log on battery, mid-download: data gets 2 and the session stays; the download carries on
        once the log stops. Needs an SD card and a battery above 40 %."""
        b = self.bench
        img = self.newer()
        fl = self.bt_up()
        t0 = self.unplug_usb("The SD card must be in, and the battery WELL ABOVE 40 %.")
        try:
            self.wait_battery_reading(t0)
            st = fwu.start_session(fl, img)
            if st.result == fwu.BATTERY:
                self.skipTest("battery below 40 %: charge it first")
            self.assert_result(st, fwu.OK, "start on battery")
            off = fl.data(0, img.data[:48]).next_offset
            b.bt_simple(fl, START_LOGGING)
            time.sleep(3.0)
            self.assertTrue(self.bt_status0(fl.port) & STATUS_SD_LOGGING, "no SD log started: is the card in?")
            st = self.data_reply(fl, fwu.bt_data(off, img.data[off:off + 48]))
            self.assert_result(st, fwu.REFUSED_SENSING, "data while logging")
            self.assertEqual((st.session, st.next_offset), (fwu.SESSION_RECEIVING, off), "the session must stay")
            b.bt_simple(fl, STOP_LOGGING)
            time.sleep(3.0)
            self.assert_result(fl.data(off, img.data[off:off + 48]), fwu.OK, "data after the log")
            fl.abort()
        finally:
            self.close_links()
            self.plug_usb()

    @case("fwu.g4.power_cut", how="P", needs=("power_cut",))
    def test_power_cut(self):
        """All power cut during a Bluetooth download: the old firmware runs; the next update over Bluetooth
        starts at offset 0 and completes."""
        b = self.bench
        img = self.newer()
        fl = self.bt()
        fwu.send_image(fl, img, fb.BLOCK_BT, stop_after=len(img.data) // 4)
        b.prompt(f"Now {b.cut_words}; wait 5 s. {b.restore_words}")
        self.close_links()
        self.assertTrue(b.wait_usb(True), "the unit did not come back")
        self.assert_settled(b.wait_settled(), self.st0.version)
        rep, out = self.update_bt(img, fl=self.bt_up())
        self.assertEqual(rep.start_status.next_offset, 0, "the new update did not start at offset 0")
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assert_invariants(b.status(), changed=self.target_locs())

    @case("fwu.g4.reset_mid_download")
    def test_reset_mid_download(self):
        """ST-Link reset during a Bluetooth download: old firmware runs; the next update starts at offset 0."""
        b = self.bench
        img = self.newer()
        fl = self.bt()
        fwu.send_image(fl, img, fb.BLOCK_BT, stop_after=len(img.data) // 4)
        b.hard_reset()
        fl = self.bt_up()
        st = fl.status()
        self.assertEqual((st.session, st.version), (fwu.SESSION_IDLE, self.st0.version), st.text())
        st = fwu.start_session(fl, img)
        self.assert_result(st, fwu.OK, "start after the reset")
        self.assertEqual(st.next_offset, 0, "after a reset the update must start again at 0")
        fl.abort()

    @case("fwu.g4.rollback")
    def test_rollback(self):
        """An image that hangs at start-up, over Bluetooth: old version, confirmed, last update rolled back."""
        img = fwu.hangs_at_start(self.newer())
        rep, out = self.update_bt(img)
        self.assert_settled(out, self.st0.version, fwu.LAST_ROLLED_BACK)

    @case("fwu.g4.wrong_slot", layouts=(1,))
    def test_wrong_slot(self):
        """A/B: the build for the running slot: result 16 as soon as the header block is in; the session ends."""
        img = fwu.bumped(self.bench.running_build(self.cap))
        fl = self.bt()
        st = self.assert_refused(lambda: fwu.send_image(fl, img, fb.BLOCK_BT), fwu.WRONG_SLOT, "the running slot's build")
        self.assertLessEqual(st.next_offset, fwu.HEADER_OFFSET + fwu.HEADER_SIZE + 48, "refused only after the header block")
        self.assertEqual(fl.status().session, fwu.SESSION_IDLE, "the session did not end")

    @case("fwu.g4.busy", layouts=(2,))
    def test_busy(self):
        """Copy-install: the first start over Bluetooth after a wired flash: result 1 until the backup is made."""
        b = self.bench
        b.restore_release(clear_records=True)
        img = self.newer(b.capability())
        fl = self.bt_up()
        first = fl.start(img)
        b.ev.log("busy", first=first.result)
        # cleared records and a flash from outside: no copy exists, so the first start must make one
        self.assert_result(first, fwu.BUSY, "the first start")
        rep = fwu.SendReport(img)
        self.assert_result(fwu.start_session(fl, img, report=rep), fwu.OK, "start after the backup")
        b.say(f"start accepted {rep.busy_s:.1f} s after the first one")
        fl.abort()

    @case("fwu.g4.reply_crc")
    def test_reply_crc(self):
        """SET_CRC_COMMAND off, 1 byte, 2 bytes: capability, a data block and a bad CRC each read correctly."""
        img = self.newer()
        fl = self.bt()
        for mode in (fwu.CRC_1BYTE, fwu.CRC_2BYTES, fwu.CRC_OFF):
            with self.subTest(f"reply CRC mode {mode}"):
                fl.set_crc_mode(mode)
                self.assertEqual(fl.capability().max_block, fb.BLOCK_BT)
                self.assert_result(fwu.start_session(fl, img), fwu.OK, "start")
                self.assert_result(fl.data(0, img.data[:48]), fwu.OK, "data")
                self.nack(fl, fwu.bt_data(48, img.data[48:96]), "bad CRC")
                fl.abort()

    @case("fwu.g4.update_debug", needs=("debug_build",), start_state=False)
    def test_update_debug(self):
        """One whole update over Bluetooth into the Debug build: no command lost."""
        b = self.bench
        b.flash_clean(b.cfg.debug_hex)
        self.assertTrue(b.wait_usb(True), "the Debug build did not come up")
        b.wait_settled()
        self.cap, self.st0 = b.capability(), b.status()
        img = self.newer()
        fl = self.bt_up()
        rep, out = self.update_bt(img, fl=fl)
        self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assertEqual(fl.reconnects, 0, "commands got no reply")

    @case("fwu.g4.repeat_updates")
    def test_repeat_updates(self):
        """Ten whole updates in a row (bench timeouts: bt_repeats), up and back: each confirmed, no command
        lost in any of them."""
        b = self.bench
        lost = []
        for n in range(int(b.timeouts["bt_repeats"])):
            cap = b.capability()
            img = self.newer(cap) if n % 2 == 0 else b.release_for(cap)
            fl = self.bt_up()
            rep, out = self.update_bt(img, allow_older=n % 2 == 1, fl=fl)
            lost.append(fl.reconnects)
            b.say(f"update {n + 1}: {rep.transfer_s:.0f} s, {fl.reconnects} command(s) with no reply, "
                  f"{fl.retries} retries")
            self.assert_settled(out, img.version, fwu.LAST_OK)
        self.assertEqual(sum(lost), 0, f"commands got no reply, per update: {lost}")

    @case("fwu.g4.timing", start_state=False)
    def test_timing(self):
        """Every whole Bluetooth update: transfer time, blocks per second, offline, confirm; and how
        long the replies to each command took (a host's timeout must be longer)."""
        b = self.bench
        times = b.bt_reply_times.get(self.LINK, {})
        rows = {}
        for op, name in BT_NAMES.items():
            t = sorted(times.get(op, ()))
            if t:
                rows[name] = {"replies": len(t), "typical_ms": round(t[len(t) // 2] * 1000),
                              "longest_ms": round(t[-1] * 1000)}
                b.say(f"{self.LINK}: {name}: {len(t)} replies, typical {rows[name]['typical_ms']} ms, "
                      f"longest {rows[name]['longest_ms']} ms")
        b.ev.run_dir.joinpath(f"reply_times_{self.LINK}.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
        G3UsbUpdate._write_timings(self, self.LINK)

    @case("fwu.g4.no_lost_commands", start_state=False)
    def test_no_lost_commands(self):
        """Over every whole update of this run: commands that got no reply: 0."""
        b = self.bench
        if not any(r["link"] == self.LINK for r in b.timings):
            self.skipTest(f"no whole update over {self.LINK} in this run")
        self.assertEqual(b.bt_no_reply.get(self.LINK, 0), 0, "commands got no reply")


class G4BluetoothBle(G4Bluetooth):
    """G4 Bluetooth update (DEV-1178), over BLE."""
    LINK = "ble"


def unittest_outcome(text: str) -> tuple[int, int, bool]:
    """What a unittest run printed: tests run, skipped, and whether it ended in OK. An exit code
    of 0 alone does not say that anything ran."""
    ran = re.findall(r"^Ran (\d+) tests? in ", text, re.M)
    end = re.findall(r"^(OK|FAILED)\b(.*)$", text, re.M)
    skipped = re.search(r"skipped=(\d+)", end[-1][1]) if end else None
    return int(ran[-1]) if ran else 0, int(skipped.group(1)) if skipped else 0, bool(end) and end[-1][0] == "OK"


def _shorten(img: fwu.Image, length: int) -> fwu.Image:
    """The image's first `length` bytes, length and CRC restamped. Only for images that must be
    refused; give it a start of its own (hangs_at_start) so that its reset vector is inside it."""
    buf = bytearray(img.data[:length])
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 12, len(buf))
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 16, fwu.image_crc(bytes(buf)))
    return fwu.Image(bytes(buf), f"cut to {length} bytes")


def _grow(img: fwu.Image, extra: int) -> fwu.Image:
    """The image with `extra` 0xFF bytes after its end (never run), length and CRC restamped:
    so that its last Bluetooth block is short."""
    buf = bytearray(img.data + b"\xff" * extra)
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 12, len(buf))
    struct.pack_into("<I", buf, fwu.HEADER_OFFSET + 16, fwu.image_crc(bytes(buf)))
    return fwu.Image(bytes(buf), f"{extra} bytes longer")


# =====================================================================================
class G5Recovery(BenchCase):
    """G5 recovery through ST's bootloader (DEV-1663)."""

    @case("fwu.g5.cmd_0x09")
    def test_cmd_0x09(self):
        """0x09 on USB power: ST's DFU appears; a release hex flashed there is adopted."""
        b = self.bench
        b.enter_st_bootloader(1)
        self.assertTrue(b.wait_dfu(True), "ST's DFU did not appear after 0x09")
        self.assertFalse(b.handoff().st_requested, "the boot stage did not clear the request")
        n1316 = len(b.dev1316)
        b.arm_handoff()
        b.dfu_flash(b.cfg.release_hex)
        self.assert_back_after_dfu("cmd_0x09")
        out = b.wait_settled()
        self.assert_settled(out, b.release_version)
        self.assert_reset_after_jump(n1316)
        self.assert_invariants(out.status, changed={1, 2, 3})

    @case("fwu.g5.button", how="P")
    def test_button(self):
        """3 s button hold at a reset, on USB power: ST's DFU."""
        b = self.bench
        b.prompt("Press and HOLD the button, then press Enter (keep holding).")
        b.hard_reset()
        time.sleep(4.0)
        b.prompt("Release the button.")
        self.assertTrue(b.wait_dfu(True), "ST's DFU did not appear after the button hold")
        b.arm_handoff()
        b.dfu_flash(b.cfg.release_hex)
        self.assert_back_after_dfu("button")

    def _erase_all_images(self):
        b = self.bench
        for addr in fb.LOCATIONS[b.cfg.layout].values():
            b.erase_image(addr)

    @case("fwu.g5.no_image")
    def test_no_image(self):
        """Firmware erased through the ST-Link, USB plugged in: ST's DFU; the combined hex brings it back."""
        b = self.bench
        self._erase_all_images()
        d = self.check_model(b.snapshot("erased", full=False), external_power=True)
        self.assertEqual(d.action, "st_bootloader", "model")
        b.hard_reset()
        self.assertTrue(b.wait_dfu(True), "ST's DFU did not appear with no valid image")
        b.arm_handoff()
        b.dfu_flash(b.cfg.release_hex)
        self.assert_back_after_dfu("no_image")
        out = b.wait_settled()
        self.assert_settled(out, b.release_version)

    @case("fwu.g5.boot_loop", needs=("test_build:crash_loop",), start_state=False)
    def test_boot_loop(self):
        """Confirmed firmware that crash-loops (test build), on USB power: ST's DFU after 10 starts."""
        # The start count climbs at every start that never gets healthy; at the 10th the boot
        # stage enters ST's bootloader and, by design, zeroes the count and sets the
        # entered-ST's-bootloader marker (boot_main.c enterStBootloader). So the count is
        # watched while it climbs, and afterwards the marker, with no request, shows it was
        # the limit (unit E, 16 Dec 2026: the earlier check of a count of 10 after the entry
        # could never pass). ST's ROM leaves the RTC APB clock off: read clocked.
        b = self.bench
        # Option 2 has no marker, and never goes to ST's bootloader under a debugger: there the
        # SWD stays off the unit during the loop, and the app slot's valid image shows afterwards
        # that it was the limit and not an empty slot.
        ab = b.cfg.layout == fwu.LAYOUT_AB
        b.flash_file(b.cfg.test_builds["crash_loop"])
        b.hard_reset()
        if not ab:
            b.release_debug()
        seen, end = [], time.monotonic() + (b.timeouts["boot_loop"] if ab else 0.0)
        while time.monotonic() < end and not b.dfu_present():
            try:
                h = b.handoff_clocked()[1]
                if h.valid:
                    seen.append(h.failed_starts)
            except fwu.FwuError:
                pass
        self.assertTrue(b.wait_dfu(True, 10.0 if ab else b.timeouts["boot_loop"]), "no ST's DFU after the crash loop"
                        + ("" if ab else ": is the debugger still enabled? (the limit does not act then)"))
        raw, h = b.handoff_clocked()
        b.say(f"start counts seen while looping: {sorted(set(seen))}; after: {h.text()} [{raw}]")
        self.assertTrue(h.valid, "no hand-off block after the crash loop")
        self.assertFalse(h.st_requested, "ST's bootloader was requested: not the boot-loop limit")
        self.assertEqual(h.failed_starts, 0, "the count was not zeroed on entering ST's bootloader")
        if ab:
            self.assertTrue(h.st_entered_marker, "the boot stage did not record entering ST's bootloader")
            self.assertGreaterEqual(max(seen, default=0), fb.BOOT_LOOP_LIMIT // 2,
                                    f"the start count was not seen climbing: {sorted(set(seen))}")
        else:
            app = b.read_image(1)
            self.assertTrue(app.valid, f"the app slot has no valid image, so this was not the limit: {app.text()}")

    @case("fwu.g5.battery_no_dfu", how="P", needs=("battery",))
    def test_battery_no_dfu(self):
        """0x09 then USB unplugged; the button held on battery; and no valid image on battery:
        ST's bootloader never entered. From a69a34b1 the first two are ignored, with no reset."""
        b = self.bench
        with self.subTest("0x09, then USB unplugged"):
            self.pin_reset_settled()
            delay = BSL_DELAY_S
            b.prompt(f"Hold the USB-C cable. Press Enter, and within {delay - 10} s of NOW unplug it.")
            b.enter_st_bootloader(delay)
            t_sent = time.monotonic()
            print(f"\n>>> NOW: unplug USB-C within {delay - 10} s <<<\n", flush=True)
            b.prompt("Unplugged? Press Enter.")
            self.assertLess(time.monotonic() - t_sent, delay, "USB-C was unplugged after 0x09 acted: no battery check")
            time.sleep(max(0.0, t_sent + delay + 10.0 - time.monotonic()))   # past the moment 0x09 acts
            self.assertFalse(b.in_st_rom(), "ST's bootloader entered on battery (I10)")
            self.assert_no_reset_since_pin("0x09 acted on after USB was unplugged")
            b.prompt("Plug the USB-C cable back in.")
            self.assertTrue(b.wait_usb(True), "the firmware did not come back")
            self.assertFalse(b.dfu_present(), "ST's DFU instead of the firmware")
            b.wait_settled()
        with self.subTest("button held on battery"):
            b.prompt("Unplug the USB-C cable.")
            b.prompt("Press and HOLD the button, then press Enter (keep holding).")
            b.hard_reset()
            time.sleep(5.0)
            b.prompt("Release the button.")
            time.sleep(5.0)
            self.assertFalse(b.in_st_rom(), "ST's bootloader entered on battery (I10)")
            self.assert_no_reset_since_pin("the button hold acted on, on battery")
            b.prompt("Plug the USB-C cable back in.")
            self.assertTrue(b.wait_usb(True), "the firmware did not come back")
            self.assertFalse(b.dfu_present(), "ST's DFU instead of the firmware")
            b.wait_settled()
        with self.subTest("no valid image, on battery"):
            self._erase_all_images()
            b.prompt("Unplug the USB-C cable.")
            b.hard_reset()
            time.sleep(10.0)
            self.assertFalse(b.in_st_rom(), "ST's bootloader entered on battery (I10)")
            b.prompt("Plug the USB-C cable back in (that must wake the unit).")
            self.assertTrue(b.wait_dfu(True), "no ST's DFU after plugging USB into a unit with no image")
            b.arm_handoff()
            b.dfu_flash(b.cfg.release_hex)
            self.assert_back_after_dfu("battery_no_dfu")

    @case("fwu.g5.consensys", how="P")
    def test_consensys(self):
        """0x09, then a full Consensys USB DFU update with the watchdog on: completes, no reset part-way."""
        b = self.bench
        b.prompt(f"In Consensys, update this unit's firmware over USB with {b.cfg.release_hex}. "
                 "Press Enter when Consensys has finished.")
        self.assertTrue(b.ask_yes("Did Consensys report the update as successful, with no reset or error part-way?"))
        self.assertTrue(b.wait_usb(True))
        out = b.wait_settled()
        self.assert_settled(out, b.release_version)

    @case("fwu.g5.dock_regression", how="P", needs=("dock",))
    def test_dock_regression(self):
        """Dock update (mass erase), then config restore: the unit runs; config and calibration back."""
        b = self.bench
        b.ev.save("infomem_saved.bin", b.infomem_to_write())   # the dock route erases it
        b.prompt(f"Dock the unit and run a dock firmware update in Consensys with {b.cfg.release_hex}, "
                 "then restore its configuration and calibration. Undock, plug USB-C in, press Enter.")
        self.assertTrue(b.wait_usb(True))
        out = b.wait_settled()
        self.assert_settled(out, b.release_version)
        self.assert_invariants(out.status, changed={"boot", 1, 2, 3})

    @case("fwu.g5.dev1316", start_state=False)
    def test_dev1316(self):
        """Whenever ST's bootloader missed the jump after DFU: recorded; the ST-Link reset recovers it."""
        b = self.bench
        b.ev.save("dev1316.json", json.dumps(b.dev1316, indent=2))
        b.say(f"DEV-1316 seen {len(b.dev1316)} time(s) in this run")
        self.assertTrue(all(e.get("recovered") for e in b.dev1316), "an ST-Link reset did not recover a missed jump")


# =====================================================================================
# Running

CLASSES = [G1BootStage, G3UsbUpdate, G4Bluetooth, G4BluetoothBle, G5Recovery]


def all_cases():
    """(class, method name, function) in the order written."""
    out = []
    for cls in CLASSES:
        for name, fn in cls.__dict__.items():
            if name.startswith("test_") and callable(fn):
                out.append((cls, name, fn))
        if cls is G4BluetoothBle:
            out += [(cls, name, fn) for name, fn in G4Bluetooth.__dict__.items()
                    if name.startswith("test_") and callable(fn)]
    return out


def selected(run: str, cls, fn) -> bool:
    item, how = fn.item, fn.how
    if run == "all":
        return True
    if run == "first-pass":
        return item in FIRST_PASS
    if run == "option1":
        return item in OPTION1
    if run == "option1-unattended":
        return item in OPTION1 and "P" not in how
    if run == "option1-attended":
        return item in OPTION1 and "P" in how
    if run == "option2":
        return item in OPTION2
    if run == "option2-unattended":
        return item in OPTION2 and "P" not in how
    if run == "option2-attended":
        return item in OPTION2 and "P" in how
    if run == "automated":
        return "P" not in how and "V" not in how and not item.startswith("fwu.g4.")
    if run == "attended":
        return "P" in how and not item.startswith("fwu.g4.")
    if run == "verdicts":
        return "V" in how
    if run.startswith("bluetooth"):
        base, _, part = run.rpartition("-") if run.endswith("attended") else (run, "", "")
        usb = OPTION2 if base == "bluetooth-full" else USB_REGRESSION     # layout 1 skips option 2's own four
        return (item.startswith("fwu.g4.") or item in usb) and (not part or ("P" in how) == (part == "attended"))
    raise ValueError(run)


def build_suite(run: str, patterns: list[str]) -> unittest.TestSuite:
    suite = unittest.TestSuite()
    for cls, name, fn in all_cases():
        label = cls.item_name(fn)
        if not selected(run, cls, fn):
            continue
        if patterns and not any(p in label or p in name for p in patterns):
            continue
        suite.addTest(cls(name))
    return suite


class BenchResult(unittest.TextTestResult):
    """Keeps each case's outcome by item, for the run's summary."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.rows = []
        self._t0 = {}

    def startTest(self, test):
        self._t0[test.id()] = time.monotonic()
        super().startTest(test)

    def _row(self, test, outcome, detail=""):
        fn = getattr(test, test._testMethodName)
        item = type(test).item_name(fn)
        group = item.split(".")[1]
        self.rows.append({"item": item, "how": fn.how, "outcome": outcome, "ticket": TICKETS.get(group, ""),
                          "seconds": round(time.monotonic() - self._t0.get(test.id(), time.monotonic()), 1),
                          "detail": detail.strip().splitlines()[-1] if detail else ""})

    def addSuccess(self, test):
        super().addSuccess(test)
        self._row(test, "pass")

    def addFailure(self, test, err):
        super().addFailure(test, err)
        self._row(test, "FAIL", self._exc_info_to_string(err, test))

    def addError(self, test, err):
        super().addError(test, err)
        self._row(test, "ERROR", self._exc_info_to_string(err, test))

    def addSkip(self, test, reason):
        super().addSkip(test, reason)
        self._row(test, "skip", reason)

    def addSubTest(self, test, subtest, err):
        super().addSubTest(test, subtest, err)
        if err is not None:
            self.rows.append({"item": f"{type(test).item_name(getattr(test, test._testMethodName))} "
                                      f"{subtest._subDescription()}", "how": "", "ticket": "",
                              "outcome": "FAIL", "seconds": 0,
                              "detail": self._exc_info_to_string(err, test).strip().splitlines()[-1]})


def write_summary(bench: fb.Bench, run: str, rows: list[dict]) -> str:
    lines = [f"DEV-1667 firmware update bench: run '{run}' on {bench.cfg.release_hex} (layout {bench.cfg.layout})",
             f"evidence: {bench.ev.run_dir}", ""]
    for r in rows:
        lines.append(f"  {r['outcome']:<5} {r['item']:<36} {r['how']:<4} {r['ticket']:<9} {r['seconds']:>7}s  {r['detail'][:90]}")
    counts = {k: sum(1 for r in rows if r["outcome"] == k) for k in ("pass", "FAIL", "ERROR", "skip")}
    lines += ["", "  " + ", ".join(f"{v} {k}" for k, v in counts.items())]
    if bench.out_of_service:
        lines.append(f"  UNIT OUT OF SERVICE: {bench.out_of_service}")
    if bench.erases:
        lines.append(f"  erases this run: {bench.erases}")
    text = "\n".join(lines)
    (bench.ev.run_dir / "summary.txt").write_text(text + "\n", encoding="utf-8")
    (bench.ev.run_dir / "summary.json").write_text(json.dumps(
        {"run": run, "release_hex": bench.cfg.release_hex, "layout": bench.cfg.layout, "cases": rows,
         "timings": bench.timings, "bt_no_reply": bench.bt_no_reply, "bt_reopens": bench.bt_reopens,
         "stlink_rereads": bench.stlink_rereads,
         "dev1316": bench.dev1316,
         "erases": bench.erases, "out_of_service": bench.out_of_service}, indent=2), encoding="utf-8")
    return text


def list_cases() -> str:
    out = [f"{'item':<36} {'how':<4} {'layouts':<8} needs"]
    for cls, _name, fn in all_cases():
        out.append(f"{cls.item_name(fn):<36} {fn.how:<4} {','.join(map(str, fn.layouts)):<8} "
                   f"{', '.join(fn.needs + (() if cls.LINK == 'usb' else (cls.LINK,)))}")
    return "\n".join(out)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    bench_path, argv = fb.bench_argv(argv)
    port = argv.pop(0) if argv and not argv[0].startswith("-") else None
    ap = argparse.ArgumentParser(description="DEV-1667 firmware update bench suite")
    ap.add_argument("--run", default="first-pass",
                    choices=["first-pass", "automated", "attended", "verdicts", "all",
                             "bluetooth", "bluetooth-unattended", "bluetooth-attended",
                             "bluetooth-full", "bluetooth-full-unattended", "bluetooth-full-attended",
                             "option1", "option1-unattended", "option1-attended",
                             "option2", "option2-unattended", "option2-attended"])
    ap.add_argument("-k", dest="patterns", action="append", default=[], help="keep items containing this")
    ap.add_argument("--list", action="store_true", help="list the cases and exit")
    ap.add_argument("-v", dest="verbose", action="store_true")
    a = ap.parse_args(argv)
    if a.list:
        print(list_cases())
        return 0

    cfg = fb.BenchConfig.load(bench_path)
    if port:
        cfg.usb_port = port
    problems = [f"{k} is not set" for k in ("usb_port", "release_hex") if not getattr(cfg, k)]
    if cfg.layout not in (fwu.LAYOUT_AB, fwu.LAYOUT_COPY_INSTALL):
        problems.append("layout must be 1 (A/B) or 2 (copy-install)")
    if cfg.release_hex and not Path(cfg.release_hex).is_file():
        problems.append(f"no release file at {cfg.release_hex}")
    if problems:
        print(f"{bench_path}: " + "; ".join(problems))
        return 2

    build = "_".join(Path(cfg.release_hex).parts[-3:-1]) or "build"
    ev = fb.Evidence(Path(cfg.evidence_root), f"{build}_{a.run}")
    bench = fb.Bench(cfg, ev)
    state = bench.unit_state()
    bench.say(f"unit: {state}; bench file {bench_path}; run {a.run}")
    if state == "silent":
        print("The unit answers neither on USB nor in ST's DFU: check the cable and the bench file's usb_port.")
        return 2
    BenchCase.bench = bench

    suite = build_suite(a.run, a.patterns)
    runner = unittest.TextTestRunner(verbosity=2 if a.verbose else 1, resultclass=BenchResult)
    result = runner.run(suite)
    print("\n" + write_summary(bench, a.run, result.rows))
    ev.close()
    return 0 if result.wasSuccessful() and not bench.out_of_service else 1


if __name__ == "__main__":
    sys.exit(main())
