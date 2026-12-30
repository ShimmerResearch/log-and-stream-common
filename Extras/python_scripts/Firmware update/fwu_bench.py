#!/usr/bin/env python3
"""Bench support for the Shimmer3R firmware update suite (DEV-1667).

test_fw_update.py runs the cases; this module is what they stand on. One
Shimmer3R, an ST-Link on its SWD pins, a USB-C cable and, for the Bluetooth
cases, the PC's Bluetooth. An operator plugs and unplugs when prompted.

The parts, each usable on its own:

  - Records: the status pages decoded (SHIMMER3R_FIRMWARE_UPDATE.md section 4,
    each layout's own copy). Written from the document, not from the C code,
    so it is an independent reading of what the unit wrote.
  - Replay and predict(): what the records say each slot or area holds, and
    what the boot stage must do at the next reset (section 5). A case reads
    the flash, asks the model, resets, and checks the unit did it.
  - Hand-off registers: TAMP backup registers 24-31, the reset cause, a request
    for ST's bootloader and the count of starts that never got healthy.
  - Snapshot and check_invariants(): the flash read through the ST-Link before
    and after each step, and the invariants I1-I12 checked on the pair.
  - Bench: the configuration, the ST-Link and ST's DFU (STM32_Programmer_CLI),
    the USB and Bluetooth links, operator prompts, evidence, and recovery.

Run on its own, it is the bench's small command line:

  python fwu_bench.py state   [--bench FILE]   print what the unit runs and holds
  python fwu_bench.py records [--bench FILE]   decode the status pages
  python fwu_bench.py switch HEX [--bench FILE] the option switch (test architecture 2.2)
  python fwu_bench.py recover [--bench FILE]   put the build under test back
"""

from __future__ import annotations

import argparse
import copy
import datetime as _dt
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path

# Extras/python_scripts, so that "from Shimmer_common import ..." resolves
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from Shimmer_common import shimmer_fw_update as fwu  # noqa: E402

# --- the flash, per layout ------------------------------------------------------

HOLDING_1 = 0x08200000
HOLDING_2 = 0x082FA000
INFOMEM_SIZE = 0x8000
BOOT_SIZE = 0x8000
STATUS_SIZE = 2 * fwu.PAGE_SIZE

# Locations as the records number them, and where each is in flash
LOCATIONS = {
    fwu.LAYOUT_AB: {1: fwu.SLOT_A_ADDR, 2: fwu.SLOT_B_ADDR},
    fwu.LAYOUT_COPY_INSTALL: {1: fwu.APP_ADDR, 2: HOLDING_1, 3: HOLDING_2},
}
LOCATION_NAMES = {
    fwu.LAYOUT_AB: {0: "none", 1: "slot A", 2: "slot B"},
    fwu.LAYOUT_COPY_INSTALL: {0: "none", 1: "app slot", 2: "holding area 1", 3: "holding area 2"},
}
AREA_SIZE = {
    fwu.LAYOUT_AB: {1: 2016 * 1024, 2: 2000 * 1024},
    fwu.LAYOUT_COPY_INSTALL: {1: 2016 * 1024, 2: 1000 * 1024, 3: 1000 * 1024},
}
MAX_IMAGE = {fwu.LAYOUT_AB: 2000 * 1024, fwu.LAYOUT_COPY_INSTALL: 1000 * 1024}
BLOCK_USB, BLOCK_BT = 112, fwu.BT_BLOCK
TRIAL_STARTS = 2            # a trial image gets 2 starts (section 5, step 3)
BOOT_LOOP_LIMIT = 10        # starts in a row without getting healthy, then ST's bootloader

# --- records (section 4) --------------------------------------------------------

PAGE_MAGIC = 0x31555746     # "FWU1"
RECORD_FORMAT = 2           # 2: header and records stored in pairs (1 was single entries)
ENTRY = 16
ENTRIES = fwu.PAGE_SIZE // ENTRY    # places of 16 bytes; the header and every record take two
FIRST_RECORD = 2
COMPACT_BELOW = 64          # the boot stage compacts when fewer places are left

DL_START, INSTALL, TRIAL, ATTEMPT, CONFIRM, TRIAL_FAILED, ADOPT = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
REJECT = INVALIDATE = 0x08  # layout 1 calls it REJECT, layout 2 INVALIDATE
BACKUP_START, BACKUP_DONE = 0x09, 0x0A   # layout 2 only
RESULT = 0x0B
KNOWN = 0x0C                # layout 1 only
ROUTE = 0x0D                # layout 1 from fw e2a8eac9: compaction keeps the last route. count = route

TYPE_NAMES = {
    fwu.LAYOUT_AB: {DL_START: "DL_START", INSTALL: "INSTALL", TRIAL: "TRIAL", ATTEMPT: "ATTEMPT",
                    CONFIRM: "CONFIRM", TRIAL_FAILED: "TRIAL_FAILED", ADOPT: "ADOPT", REJECT: "REJECT",
                    RESULT: "RESULT", KNOWN: "KNOWN", ROUTE: "ROUTE"},
    fwu.LAYOUT_COPY_INSTALL: {DL_START: "DL_START", INSTALL: "INSTALL", TRIAL: "TRIAL", ATTEMPT: "ATTEMPT",
                              CONFIRM: "CONFIRM", TRIAL_FAILED: "TRIAL_FAILED", ADOPT: "ADOPT",
                              INVALIDATE: "INVALIDATE", BACKUP_START: "BACKUP_START",
                              BACKUP_DONE: "BACKUP_DONE", RESULT: "RESULT"},
}
# Records that name an image the boot stage must never adopt (I4)
NAMING = {DL_START, INSTALL, TRIAL, TRIAL_FAILED, REJECT}


def record_crc(entry: bytes) -> int:
    """CRC-32 of bytes 0 to 11 (ShimFwu_crc32 with seed 0: the zlib CRC)."""
    return zlib.crc32(entry[:12]) & 0xFFFFFFFF


@dataclass(frozen=True)
class Record:
    index: int              # place of its first copy in the page, 2-510
    type: int
    fmt: int
    loc: int
    count: int
    crc: int
    length: int

    def text(self, layout: int) -> str:
        name = TYPE_NAMES.get(layout, {}).get(self.type, f"type {self.type:#04x}")
        loc = LOCATION_NAMES.get(layout, {}).get(self.loc, f"loc {self.loc}")
        return f"#{self.index:3d} {name:<12} {loc:<14} count {self.count} CRC {self.crc:#010x} len {self.length}"


@dataclass
class Page:
    addr: int
    seq: int | None                  # None: neither header copy is valid (erased, torn or foreign)
    records: list[Record] = field(default_factory=list)
    torn: list[int] = field(default_factory=list)        # pairs written with neither copy good
    half: list[int] = field(default_factory=list)        # places of single bad copies: the other is good
    first_free: int = ENTRIES        # the first pair with both copies erased; ENTRIES when full
    blank: bool = False

    @property
    def free(self) -> int:
        return ENTRIES - self.first_free


def make_entry(type_: int, loc: int = 0, count: int = 0, crc: int = 0, length: int = 0) -> bytes:
    """One record as the firmware writes it. Used by the offline tests."""
    body = struct.pack("<BBBBII", type_, RECORD_FORMAT, loc, count, crc, length)
    return body + struct.pack("<I", record_crc(body))


def make_page(seq: int | None, entries: list[bytes] = ()) -> bytes:
    """A whole 8 KB page: header (or erased), then the entries, each stored twice, then erased."""
    if seq is None:
        head = b"\xff" * ENTRY
    else:
        body = struct.pack("<IHHI", PAGE_MAGIC, RECORD_FORMAT, 0xFFFF, seq)
        head = body + struct.pack("<I", record_crc(body))
    raw = b"".join(e * 2 for e in (head, *entries))
    return raw + b"\xff" * (fwu.PAGE_SIZE - len(raw))


def damage(raw: bytes, place: int) -> bytes:
    """The page with the 16 bytes at `place` no longer checking out."""
    at = place * ENTRY
    return raw[:at] + bytes(x ^ 0x5A for x in raw[at:at + ENTRY]) + raw[at + ENTRY:]


def decode_page(addr: int, raw: bytes) -> Page:
    if len(raw) != fwu.PAGE_SIZE:
        raise ValueError(f"page at {addr:#010x}: {len(raw)} bytes, not {fwu.PAGE_SIZE}")
    blank = b"\xff" * ENTRY
    place = lambda n: raw[n * ENTRY:(n + 1) * ENTRY]
    page = Page(addr, None, blank=raw == b"\xff" * fwu.PAGE_SIZE)
    for n in (0, 1):
        magic, fmt, _res, seq, crc = struct.unpack("<IHHII", place(n))
        if magic != PAGE_MAGIC or fmt != RECORD_FORMAT or crc != record_crc(place(n)):
            page.half.append(n)
        elif page.seq is None:
            page.seq = seq
    if page.seq is None:
        page.half = []
        page.first_free = FIRST_RECORD if place(0) == place(1) == blank else ENTRIES
        return page
    for i in range(FIRST_RECORD, ENTRIES, 2):
        if place(i) == place(i + 1) == blank:
            page.first_free = i
            break
        good = []
        for n in (i, i + 1):
            t, f, loc, count, icrc, length, rcrc = struct.unpack("<BBBBIII", place(n))
            if rcrc == record_crc(place(n)) and f == RECORD_FORMAT:
                good.append(Record(i, t, f, loc, count, icrc, length))
            else:
                page.half.append(n)
        if good:
            page.records.append(good[0])
        else:
            page.half = page.half[:-2]
            page.torn.append(i)
    return page


@dataclass
class Records:
    pages: tuple[Page, Page]
    current: Page | None

    @property
    def records(self) -> list[Record]:
        return self.current.records if self.current else []

    def text(self, layout: int) -> str:
        out = []
        for p in self.pages:
            mark = " (current)" if p is self.current else ""
            if p.seq is None:
                out.append(f"page {p.addr:#010x}: {'erased' if p.blank else 'no valid header'}{mark}")
                continue
            out.append(f"page {p.addr:#010x}: sequence {p.seq}, {len(p.records)} records, "
                       f"{len(p.torn)} torn, {len(p.half)} single bad copies, {p.free} places free{mark}")
            if p is self.current:
                out += ["  " + r.text(layout) for r in p.records]
                out += [f"  #{i:3d} torn" for i in p.torn]
        return "\n".join(out)


def decode_records(raw1: bytes, raw2: bytes) -> Records:
    """Of two pages with a valid header, the higher sequence number is current."""
    p1 = decode_page(fwu.STATUS_PAGES[0], raw1)
    p2 = decode_page(fwu.STATUS_PAGES[1], raw2)
    valid = [p for p in (p1, p2) if p.seq is not None]
    return Records((p1, p2), max(valid, key=lambda p: p.seq) if valid else None)


# --- what the records say (section 4.3), and the boot decision (section 5) --------

@dataclass
class Loc:
    state: str = "empty"     # empty, downloading, ready, trial, confirmed, fallback, rejected, backup, copy, invalid
    crc: int | None = None
    length: int = 0


@dataclass
class Replay:
    layout: int
    locs: dict[int, Loc]
    confirmed_crc: int | None = None
    confirmed_loc: int | None = None
    trial_loc: int | None = None
    trial_crc: int | None = None
    attempts: int = 0
    install_loc: int | None = None
    install_crc: int | None = None
    last_result: int = fwu.LAST_NONE
    failed_trial_crc: int | None = None               # layout 2: the last image that failed its trial
    pending_route: int = fwu.ROUTE_NONE               # layout 1: the route of the image installed or on trial
    last_route: int = fwu.ROUTE_NONE                  # layout 1: how the last successful update came

    def named(self, loc: int, crc: int) -> bool:
        if self.layout == fwu.LAYOUT_COPY_INSTALL:
            # ShimFwu_namedByRecords: a failed or running trial, or an area with a whole image.
            # Not an unfinished download or backup: the boot stage never copies one in
            return crc in (self.failed_trial_crc, self.trial_crc) or any(
                self.locs[n].state in ("ready", "copy", "trial source") and self.locs[n].crc == crc for n in (2, 3))
        lo = self.locs.get(loc)
        return lo is not None and lo.state != "empty" and lo.crc == crc

    def copy_of_confirmed(self) -> int | None:
        """Layout 2: the holding area with a checked copy of the confirmed firmware."""
        for n in (2, 3):
            lo = self.locs.get(n)
            if lo and lo.state == "copy" and lo.crc == self.confirmed_crc:
                return n
        return None

    def fallback(self) -> int | None:
        """Layout 1: the slot keeping the previous firmware."""
        for n in (1, 2):
            if self.locs[n].state == "fallback":
                return n
        return None

    def text(self) -> str:
        names = LOCATION_NAMES[self.layout]
        parts = [f"{names[n]}: {lo.state}" + (f" {lo.crc:#010x}" if lo.crc is not None else "")
                 for n, lo in self.locs.items()]
        conf = f"{self.confirmed_crc:#010x}" if self.confirmed_crc is not None else "none"
        return "; ".join(parts) + f"; confirmed {conf}; last result {fwu.LAST_NAMES.get(self.last_result)}"


def _apply_ab(rp: Replay, r: Record) -> None:
    """One record, as ShimFwu_apply takes it in layout 1 (common 15e4f59)."""
    lo = rp.locs.get(r.loc)

    def confirm(loc, crc, length):
        if rp.confirmed_loc not in (None, loc):
            rp.locs[rp.confirmed_loc].state = "fallback"
        rp.locs[loc] = Loc("confirmed", crc, length)
        rp.confirmed_loc, rp.confirmed_crc = loc, crc
        rp.trial_loc = rp.trial_crc = None
        rp.attempts = 0
        if rp.install_loc == loc:
            rp.install_loc = rp.install_crc = None
        rp.last_result, rp.last_route = fwu.LAST_OK, rp.pending_route

    if r.type == ROUTE:
        rp.last_route = r.count
    elif r.type == ATTEMPT:
        if rp.trial_loc is not None:
            rp.attempts = r.count
    elif r.type == CONFIRM:
        trial = rp.locs.get(rp.trial_loc)
        if trial is not None and trial.crc == r.crc:
            confirm(rp.trial_loc, trial.crc, trial.length)
        elif trial is None and lo is not None and r.length:
            confirm(r.loc, r.crc, r.length)          # its TRIAL is unreadable: the record names the image
    elif r.type == TRIAL_FAILED:
        if rp.trial_loc is not None:
            rp.locs[rp.trial_loc].state = "rejected"
            rp.trial_loc = rp.trial_crc = None
            rp.attempts = 0
            rp.last_result = fwu.LAST_ROLLED_BACK
    elif lo is None:
        return
    elif r.type == DL_START:
        if rp.trial_loc not in (None, r.loc):
            # Start is refused on trial, so that trial was confirmed and its CONFIRM is
            # the record that could not be read
            trial = rp.locs[rp.trial_loc]
            confirm(rp.trial_loc, trial.crc, trial.length)
        rp.locs[r.loc] = Loc("downloading", r.crc, r.length)
        if rp.install_loc == r.loc:
            rp.install_loc = rp.install_crc = None
        if rp.confirmed_loc == r.loc:
            rp.confirmed_loc = rp.confirmed_crc = None
    elif r.type == INSTALL:
        rp.locs[r.loc] = Loc("ready", r.crc, r.length)
        rp.install_loc, rp.install_crc = r.loc, r.crc
        rp.pending_route = r.count                    # 1 USB, 2 Bluetooth (0 on builds before e2a8eac9)
    elif r.type == TRIAL:
        rp.locs[r.loc] = Loc("trial", r.crc, r.length)
        rp.trial_loc, rp.trial_crc, rp.attempts = r.loc, r.crc, 0
        rp.install_loc = rp.install_crc = None
        rp.pending_route = r.count
    elif r.type == ADOPT:
        if rp.confirmed_loc not in (None, r.loc):
            rp.locs[rp.confirmed_loc].state = "fallback"
        for other in rp.locs.values():                # a download not yet tried is dropped
            if other.state == "ready":
                other.state = "rejected"
        rp.locs[r.loc] = Loc("confirmed", r.crc, r.length)
        rp.confirmed_loc, rp.confirmed_crc = r.loc, r.crc
        rp.trial_loc = rp.trial_crc = rp.install_loc = rp.install_crc = None
        rp.attempts = 0
        if r.count:                                   # a new image from outside: 3 ST's DFU, 4 dock
            rp.last_result, rp.last_route = fwu.LAST_OK, r.count
    elif r.type in (REJECT, KNOWN):
        rp.locs[r.loc] = Loc("rejected" if r.type == REJECT else "fallback", r.crc, r.length)
        if r.type == REJECT and rp.install_loc == r.loc:
            rp.install_loc = rp.install_crc = None
        if rp.confirmed_loc == r.loc:
            rp.confirmed_loc = rp.confirmed_crc = None


def _apply_copy(rp: Replay, r: Record) -> None:
    """One record, as ShimFwu_apply takes it in layout 2 (common fca9b3b)."""
    lo = rp.locs.get(r.loc) if r.loc in (2, 3) else None

    def end_trial():
        rp.trial_loc = rp.trial_crc = None
        rp.attempts = 0

    def confirm(crc, length, source):
        if source not in (2, 3):                      # its TRIAL is unreadable: the area that held this image
            source = next((n for n in (2, 3) if rp.locs[n].state in ("ready", "trial source")
                           and (rp.locs[n].crc, rp.locs[n].length) == (crc, length)), None)
        for n in (2, 3):                              # the previous firmware's copy is free again
            if rp.locs[n].state == "copy":
                rp.locs[n] = Loc()
        if source is not None:
            rp.locs[source] = Loc("copy", crc, length)
        rp.locs[1] = Loc("confirmed", crc, length)
        rp.confirmed_crc, rp.confirmed_loc = crc, 1
        if rp.install_loc is not None and rp.locs[rp.install_loc].state != "ready":
            rp.install_loc = rp.install_crc = None
        end_trial()
        if rp.failed_trial_crc == crc:
            rp.failed_trial_crc = None
        rp.last_result = fwu.LAST_OK

    if r.type == ADOPT:                               # supersedes every older record
        rp.locs.update({1: Loc("confirmed", r.crc, r.length), 2: Loc(), 3: Loc()})
        rp.confirmed_crc, rp.confirmed_loc = r.crc, 1
        rp.failed_trial_crc = rp.install_loc = rp.install_crc = None
        end_trial()
    elif r.type == TRIAL:
        rp.locs[1] = Loc("trial", r.crc, r.length)
        rp.trial_loc, rp.trial_crc, rp.attempts = r.loc, r.crc, 0
        rp.install_loc = rp.install_crc = None
        if lo is not None:
            rp.locs[r.loc] = Loc("trial source", r.crc, r.length)
    elif r.type == ATTEMPT:
        if rp.trial_crc is not None:
            rp.attempts = r.count
    elif r.type == CONFIRM:
        if rp.trial_crc is not None and rp.trial_crc == r.crc:
            confirm(r.crc, rp.locs[1].length, rp.trial_loc)
            rp.failed_trial_crc = None
        elif rp.trial_crc is None and r.length:
            confirm(r.crc, r.length, None)
    elif r.type == TRIAL_FAILED and rp.trial_crc is not None:
        rp.locs[1] = Loc("rejected", rp.trial_crc, r.length)
        if rp.trial_loc in (2, 3):
            rp.locs[rp.trial_loc].state = "empty"      # its CRC stays, as in the firmware's state
        rp.failed_trial_crc = rp.trial_crc
        end_trial()
        rp.last_result = fwu.LAST_ROLLED_BACK
    elif r.type == TRIAL_FAILED and r.crc:            # its TRIAL is unreadable: never installed again
        for n in (2, 3):
            if rp.locs[n].state in ("ready", "trial source") and rp.locs[n].crc == r.crc:
                rp.locs[n].state = "empty"
                if rp.install_loc == n:
                    rp.install_loc = rp.install_crc = None
        if rp.confirmed_crc != r.crc:
            rp.failed_trial_crc = r.crc
            rp.last_result = fwu.LAST_ROLLED_BACK
    elif lo is None:
        return
    elif r.type == DL_START:
        # Start is refused on trial, so a trial still on record has ended and its record is
        # unreadable: failed if this is the area it came from, else confirmed
        if rp.trial_crc is not None and r.loc == rp.trial_loc:
            rp.failed_trial_crc = rp.trial_crc
            end_trial()
        elif rp.trial_crc is not None:
            confirm(rp.trial_crc, rp.locs[1].length, rp.trial_loc)
            rp.failed_trial_crc = None
        rp.locs[r.loc] = Loc("downloading", r.crc, r.length)
        if rp.install_loc == r.loc:
            rp.install_loc = rp.install_crc = None
        rp.last_result = fwu.LAST_NONE                # a new update: the last one's outcome no longer applies
    elif r.type == INSTALL:
        rp.locs[r.loc] = Loc("ready", r.crc, r.length)
        rp.install_loc, rp.install_crc = r.loc, r.crc
    elif r.type == INVALIDATE:
        rp.locs[r.loc] = Loc()
        if rp.install_loc == r.loc:
            rp.install_loc = rp.install_crc = None
    elif r.type == BACKUP_START:
        rp.locs[r.loc] = Loc("backup", r.crc, r.length)
    elif r.type == BACKUP_DONE and r.length and not (lo.state == "backup" and lo.crc != r.crc):
        rp.locs[r.loc] = Loc("copy", r.crc, r.length)


def _apply(rp: Replay, r: Record) -> None:
    if r.type == RESULT:
        rp.last_result = r.count
    elif rp.layout == fwu.LAYOUT_AB:
        _apply_ab(rp, r)
    else:
        _apply_copy(rp, r)


def replay(layout: int, records: list[Record]) -> Replay:
    """Replay the records in order into what each slot or area holds."""
    rp = Replay(layout, {n: Loc() for n in LOCATIONS[layout]})
    for r in records:
        _apply(rp, r)
    return rp


@dataclass(frozen=True)
class FlashImage:
    """An image as read from flash: its header, and whether its CRC holds."""
    addr: int
    valid: bool
    version: tuple[int, int, int] | None = None
    length: int = 0
    crc: int | None = None
    sha256: str = ""
    why: str = ""

    def text(self) -> str:
        if not self.valid:
            return f"{self.addr:#010x}: no valid image ({self.why})"
        return f"{self.addr:#010x}: v{fwu.version_text(self.version)}, {self.length} B, CRC {self.crc:#010x}"


@dataclass(frozen=True)
class Decision:
    action: str             # st_bootloader, trial, start, adopt, restore, stop
    loc: int | None = None
    crc: int | None = None  # the image that must run after the reset (None: nothing runs)
    why: str = ""

    def text(self) -> str:
        crc = f" {self.crc:#010x}" if self.crc is not None else ""
        return f"{self.action}{'' if self.loc is None else f' loc {self.loc}'}{crc}: {self.why}"


def predict(rp: Replay, images: dict[int, FlashImage], request_st: bool, external_power: bool,
            failed_starts: int = 0, healthy_trial_loc: int | None = None) -> Decision:
    """What the boot stage must do at the next reset (section 5 of the layout's doc), when the
    records can be written and a copy into the app slot works.

    `images` maps each record location to what is in flash there. `healthy_trial_loc`
    (layout 1, Handoff.healthy_trial_loc): the trial slot whose last start got healthy.
    Like the boot stage's loop (ShimFwu_bootRun), each step may write a record and decide again."""
    if request_st and external_power:
        return Decision("st_bootloader", why="ST's bootloader asked for, with external power")
    rp = copy.deepcopy(rp)
    crcs = {n: im.crc for n, im in images.items() if im is not None and im.valid}
    step = _step_ab if rp.layout == fwu.LAYOUT_AB else _step_copy
    for _ in range(16):
        d = step(rp, crcs, healthy_trial_loc)
        if d is None:
            continue
        if d.action in ("start", "confirm", "adopt", "restore") and "clean count" not in d.why \
                and failed_starts >= BOOT_LOOP_LIMIT and external_power:
            return Decision("st_bootloader", why=f"{failed_starts} starts in a row never got healthy")
        if d.action == "nothing":
            return Decision("st_bootloader" if external_power else "stop", why="nothing valid to start")
        return d
    raise fwu.FwuError(f"the boot model does not settle: {rp.text()}")


def _write(rp: Replay, rtype: int, loc: int, crc: int | None = None, count: int = 0, length: int = 1) -> None:
    _apply(rp, Record(0, rtype, 1, loc, count, crc or 0, length))


def _step_ab(rp: Replay, crcs: dict[int, int], healthy: int | None) -> Decision | None:
    """One decision of layout 1 (ShimFwu_decide), or None after a record it writes first."""
    def holds(loc):
        return loc in crcs and rp.named(loc, crcs[loc])

    if rp.install_loc is not None:
        loc = rp.install_loc
        if loc != rp.confirmed_loc and holds(loc):
            return Decision("trial", loc, crcs[loc], "install pending: first start on trial")
        _write(rp, REJECT, loc, rp.locs[loc].crc)
        return None
    if rp.trial_loc is not None:
        loc = rp.trial_loc
        if rp.attempts and healthy == loc and holds(loc):
            _write(rp, CONFIRM, loc, rp.locs[loc].crc)
            if any(n in crcs and not holds(n) for n in (1, 2)):
                return None
            return Decision("confirm", loc, crcs[loc], "its last start got healthy: CONFIRM written, started")
        if holds(loc) and rp.attempts < TRIAL_STARTS:
            return Decision("trial", loc, crcs[loc], f"trial on, {rp.attempts} start(s) so far")
        _write(rp, TRIAL_FAILED, loc, rp.locs[loc].crc)
        return None
    new = [n for n in (1, 2) if n in crcs and not holds(n)]
    if len(new) == 2:
        _write(rp, KNOWN, 2, crcs[2])
        return None
    if new:
        return Decision("adopt", new[0], crcs[new[0]], "a valid image no record names, with a clean count")
    if rp.confirmed_loc is not None and holds(rp.confirmed_loc):
        return Decision("start", rp.confirmed_loc, crcs[rp.confirmed_loc], "the confirmed firmware")
    for state, why in (("fallback", "the confirmed firmware is damaged: the fallback"),
                       ("rejected", "only a rejected image is left")):
        for loc in (1, 2):
            if rp.locs[loc].state == state and holds(loc):
                return Decision("adopt", loc, crcs[loc], why)
    return Decision("nothing")


def _step_copy(rp: Replay, crcs: dict[int, int], _healthy: int | None) -> Decision | None:
    """One decision of layout 2 (ShimFwu_decide and the copies), or None after a record."""
    app = crcs.get(1)
    confirmed = app is not None and app == rp.confirmed_crc
    kept = rp.copy_of_confirmed()

    if app is not None and not confirmed and not rp.named(1, app):
        # before a pending install: an image flashed after End overrides it
        return Decision("adopt", 1, app, "a valid image no record names, with a clean count")
    if rp.install_loc is not None:
        loc, want = rp.install_loc, rp.locs[rp.install_loc].crc
        if confirmed and kept in (None, loc):
            _write(rp, INVALIDATE, loc)               # nothing to fall back on: refused
            return None
        if kept not in (None, loc) and crcs.get(kept) != rp.confirmed_crc:
            _write(rp, INVALIDATE, kept)              # the copy does not read back whole
            return None
        if app != want and crcs.get(loc) != want:
            _write(rp, INVALIDATE, loc)               # nor does the download
            return None
        return Decision("trial", 1, want, "install pending: copied in, first start on trial")
    if rp.trial_crc is not None:
        if app == rp.trial_crc and rp.attempts < TRIAL_STARTS:
            return Decision("trial", 1, app, f"trial on, {rp.attempts} start(s) so far")
        _write(rp, TRIAL_FAILED, 1, rp.trial_crc)
        return None
    if confirmed:
        return Decision("start", 1, app, "the confirmed firmware")
    rejected = app is not None and (app == rp.failed_trial_crc or any(
        rp.locs[n].state in ("downloading", "backup") and rp.locs[n].crc == app for n in (2, 3)))
    if kept is None and app is not None and not rejected:
        return Decision("adopt", 1, app, "named but no longer confirmed: taken back")
    if kept is None:                                  # an area that still names a copy
        kept = next((n for n in (2, 3) if rp.locs[n].crc != app and (
            rp.locs[n].state == "copy"
            or (rp.locs[n].state == "backup" and rp.locs[n].crc == rp.confirmed_crc))), None)
    if kept is not None:
        if crcs.get(kept) == rp.locs[kept].crc:
            return Decision("restore", kept, crcs[kept], "restore the firmware from its copy")
        _write(rp, INVALIDATE, kept)
        # a copy that reads back wrong: no other restore at this reset
        if app is not None and not rejected:
            return Decision("adopt", 1, app, "named but no longer confirmed: taken back")
        if app is None:
            return Decision("nothing")
    if app is not None:
        return Decision("adopt", 1, app, "last resort: the only valid image")
    return Decision("nothing")


# --- hand-off registers (section 6) ----------------------------------------------

HANDOFF_ADDR = 0x46007D60       # TAMP_BKP24R
HANDOFF_SIZE = 32
HANDOFF_MAGIC = 0x46484453      # "SDHF"
REQUEST_ST_BOOTLOADER = 0xB0071D0F
VTOR_ADDR = 0xE000ED08
DHCSR_ADDR = 0xE000EDF0        # write key 0xA05F in the top half; C_DEBUGEN bit 0
RCC_CSR_ADDR = 0x46020CF4       # reset flags (RM0456)
RCC_AHB2ENR1_ADDR = 0x46020C8C  # GPIOH clock bit 7; OTG_HS and USB PHY clocks bits 14-15
RCC_AHB3ENR_ADDR = 0x46020C94   # PWREN bit 2
RCC_APB3ENR_ADDR = 0x46020CA8   # RTCAPBEN bit 21 (TAMP backup registers readable)
PWR_DBPR_ADDR = 0x46020828      # DBP bit 0 (backup domain writable)
FLASH_OPTR_SWAP_BANK = 1 << 20
# The fault_injection test build: the suite writes the fault here; once it has struck the firmware
# turns the top byte into 0xED. 0 means a backup-domain reset lost it, not that it struck.
FAULT_ADDR = 0x46007D40         # TAMP_BKP16R: 0xEC<mode:4><block:8><delay:12>, delay in 4 loop passes
FAULT_ECC_COUNT_ADDR = 0x46007D44   # TAMP_BKP17R: settings reads that failed, or module pulses
FAULT_READ, FAULT_RESET, FAULT_BT_MODULE, FAULT_RECORD, FAULT_BT_EVERY_START, FAULT_RECORD_CUT = 1, 2, 3, 4, 5, 6
FAULT_ARMED, FAULT_STRUCK = 0xEC, 0xED
HANDOFF_ARMED = 0xA5A5A5A5      # word 7 of the hand-off block, set by the suite before a DFU Go
OTG_BASE = 0x42040000           # USB_OTG_HS (non-secure alias)
INFOMEM_FIRMWARE_REWRITE_MAX = 16   # bytes the firmware may rewrite at a first start (switch check)
FLASH_OPTR_ADDR = 0x40022040    # option bytes: nSWBOOT0 bit 26, nBOOT0 bit 27
GPIOH_IDR_ADDR = 0x42021C10     # PH3 = BOOT0 (the dock's RTS)
GPIOA_IDR_ADDR = 0x42020010     # PA9 = USB VBUS, PA1 = dock detect
ST_ROM = (0x0BF90000, 0x0BFA0000)   # STM32U5 system memory: ST's bootloader

# RCC_CSR reset flags the boot stage copies (RM0456, RCC_CSR bits 25-31)
RESET_FLAGS = {25: "option bytes", 26: "pin", 27: "brown-out", 28: "software",
               29: "independent watchdog", 30: "window watchdog", 31: "low power"}
IWDG_FLAG, SOFTWARE_FLAG, PIN_FLAG, BOR_FLAG = 1 << 29, 1 << 28, 1 << 26, 1 << 27


@dataclass(frozen=True)
class Handoff:
    valid: bool
    reset_cause: int = 0
    request: int = 0
    failed_starts: int = 0
    # word 5, outside the check, option 1: what the boot stage last started. ENTERED_ST_BOOTLOADER
    # from fw e2a8eac9; from ca6929e9 also STARTED_TRIAL | slot, and 0 for any other start
    entered_st: int = 0

    @property
    def causes(self) -> list[str]:
        return [name for bit, name in RESET_FLAGS.items() if self.reset_cause & (1 << bit)]

    @property
    def st_requested(self) -> bool:
        return self.valid and self.request == REQUEST_ST_BOOTLOADER

    @property
    def st_entered_marker(self) -> bool:
        return self.entered_st == ENTERED_ST_BOOTLOADER

    @property
    def healthy_trial_loc(self) -> int | None:
        """The trial slot started last, if the firmware has cleared the start count since."""
        if self.valid and self.failed_starts == 0 and self.entered_st & 0xFFFF0000 == STARTED_TRIAL:
            return self.entered_st & 0xFF
        return None

    def text(self) -> str:
        if not self.valid:
            return "hand-off block not valid (defaults: no request, count 0)"
        return (f"reset cause {', '.join(self.causes) or 'none'} ({self.reset_cause:#010x}); "
                f"ST's bootloader {'requested' if self.st_requested else 'not requested'}; "
                f"{self.failed_starts} start(s) not yet healthy"
                + ("; entered-ST's-bootloader marker set" if self.st_entered_marker else ""))


ENTERED_ST_BOOTLOADER = 0x57B1E7E5
STARTED_TRIAL = 0x7A1A0000      # | the slot, 1 A or 2 B (option 1 from fw ca6929e9)


def decode_handoff(raw: bytes) -> Handoff:
    magic, cause, req, failed, check, entered = struct.unpack_from("<6I", raw)
    if magic != HANDOFF_MAGIC or check != (~(magic ^ cause ^ req ^ failed)) & 0xFFFFFFFF:
        return Handoff(False)
    return Handoff(True, cause, req, failed, entered)


# --- snapshots and invariants (test architecture section 5) -----------------------

@dataclass
class Snapshot:
    tag: str
    layout: int
    pages: tuple[bytes, bytes]
    images: dict[int, FlashImage]          # by record location
    boot_sha: str = ""
    infomem: bytes = b""
    handoff: Handoff = Handoff(False)
    taken: float = 0.0

    @property
    def records(self) -> Records:
        return decode_records(*self.pages)

    @property
    def replay(self) -> Replay:
        return replay(self.layout, self.records.records)

    def text(self) -> str:
        lines = [f"snapshot {self.tag}:"]
        lines += ["  " + LOCATION_NAMES[self.layout][n] + ": " + im.text() for n, im in self.images.items()]
        lines.append("  hand-off: " + self.handoff.text())
        lines.append("  " + self.replay.text())
        return "\n".join(lines)


def image_from_bytes(addr: int, head: bytes, read_rest, link_addr: int | None = None) -> FlashImage:
    """`head` is the first 0x420 bytes at addr; read_rest(length) returns the whole image.
    `link_addr` is where the image must be linked to run: addr itself when not given. Layout 2's
    holding areas keep images linked for the app slot."""
    magic, _hv, _prod, ma, mi, pa, length, crc, link, _r = struct.unpack_from(fwu.HEADER_FMT, head, fwu.HEADER_OFFSET)
    if magic != fwu.HEADER_MAGIC:
        return FlashImage(addr, False, why="no header" if head[:8] == b"\xff" * 8 else f"magic {magic:#010x}")
    if link != (addr if link_addr is None else link_addr) or length % fwu.WRITE_UNIT or length < fwu.HEADER_OFFSET + fwu.HEADER_SIZE or length > 2016 * 1024:
        return FlashImage(addr, False, (ma, mi, pa), length, crc, why=f"header: link {link:#010x}, length {length}")
    data = read_rest(length)
    ok = fwu.image_crc(data) == crc
    return FlashImage(addr, ok, (ma, mi, pa), length, crc, hashlib.sha256(data).hexdigest(),
                      "" if ok else "CRC fails")


def settings_faults(page: bytes) -> list[str]:
    """What in the 512-byte settings page no working configuration holds: the marks of a page
    read or left partly blank (SHIMMER3_CONFIGURATION_INFOMEM.md). Empty when it is usable."""
    bad = []
    ticks = struct.unpack_from("<H", page, 0)[0]
    if ticks in (0, 0xFFFF):
        bad.append(f"sampling rate ticks {ticks:#06x} ({'none' if not ticks else '0.5 Hz'})")
    if page[3:6] == b"\xff" * 3:
        bad.append("every sensor bit set")
    if page[217] & 0x08:
        bad.append("Bluetooth disabled")
    if page[187:199] == b"\xff" * 12:
        bad.append("the unit's name blank")
    if page[224:230] == b"\xff" * 6:
        bad.append("the MAC address blank")
    return bad


def check_invariants(before: Snapshot, after: Snapshot, status: fwu.Status | None = None,
                     changed: set = frozenset(), unit_state: str = "running") -> list[str]:
    """The invariants the flash and the status reply can show. Returns what failed.

    `changed` names what this step may change: "infomem", "boot", or record
    locations (1, 2, 3) whose image may be rewritten."""
    bad = []
    lay = after.layout
    rec = after.records
    rp = after.replay

    # I1 the unit ends running a confirmed image, in ST's bootloader, or waiting on battery
    if unit_state == "running":
        if status is None:
            bad.append("I1: the unit runs but gave no status")
        elif status.running != fwu.RUNNING_CONFIRMED or status.session != fwu.SESSION_IDLE:
            bad.append(f"I1: unit not settled on a confirmed image: {status.text()}")
    elif unit_state not in ("st_bootloader", "stop"):
        bad.append(f"I1: unit in no allowed state ({unit_state})")

    # I2 infomem, I3 the boot stage
    if "infomem" not in changed and before.infomem and after.infomem and before.infomem != after.infomem:
        diff = [i for i, (a, b) in enumerate(zip(before.infomem, after.infomem)) if a != b]
        bad.append(f"I2: infomem changed at {len(diff)} byte(s), first at offset {diff[0]:#x}")
    if "boot" not in changed and before.boot_sha and after.boot_sha and before.boot_sha != after.boot_sha:
        bad.append("I3: the boot stage changed")

    if lay == fwu.LAYOUT_COPY_INSTALL:
        # what "named" means changes as the records go (an unfinished download does not name
        # its image, a finished one does), so each ADOPT is judged by the records before it
        for i, r in enumerate(rec.records):
            was = replay(lay, rec.records[:i])
            # A named image may be taken back when the record that confirmed it is lost, or as the
            # last resort; never one on trial, failed or waiting while a checked copy remains
            untried = r.crc in (was.failed_trial_crc, was.trial_crc) or any(
                was.locs[n].state == "ready" and was.locs[n].crc == r.crc for n in (2, 3))
            if r.type == ADOPT and untried and (was.copy_of_confirmed() or was.failed_trial_crc != r.crc):
                bad.append(f"I4: record #{r.index} adopts CRC {r.crc:#010x}, which the records before it name")

    # I4 nothing a record names is adopted; I5 no trial image starts more than twice
    named: dict[int, int] = {}
    starts = 0
    for r in rec.records:
        if r.type in NAMING:
            named[r.crc] = r.index
        elif r.type == CONFIRM:
            named.pop(r.crc, None)
        elif r.type == ADOPT and r.crc in named and lay == fwu.LAYOUT_AB:
            bad.append(f"I4: record #{r.index} adopts CRC {r.crc:#010x}, named by record #{named[r.crc]}")
        if r.type == TRIAL:
            starts = 0
        elif r.type == ATTEMPT:
            starts += 1
            if r.count > TRIAL_STARTS or starts > TRIAL_STARTS:
                bad.append(f"I5: record #{r.index}: trial start {max(r.count, starts)} (at most {TRIAL_STARTS})")
        elif r.type in (CONFIRM, TRIAL_FAILED):
            starts = 0

    # I6 the previous confirmed image stays intact until a new one is confirmed
    brp = before.replay
    if brp.confirmed_crc is not None and rp.confirmed_crc == brp.confirmed_crc:
        loc = brp.confirmed_loc if lay == fwu.LAYOUT_AB else 1
        b, a = before.images.get(loc), after.images.get(loc)
        if b and b.valid and (a is None or a.sha256 != b.sha256) and loc not in changed:
            bad.append(f"I6: the confirmed image at {LOCATION_NAMES[lay][loc]} changed before a new one was confirmed")

    # I7 the pages decode, at most one torn entry, at the end of the current page
    if rec.current is None and any(not p.blank for p in rec.pages):
        bad.append("I7: neither status page has a valid header, and they are not both erased")
    if rec.current is not None:
        torn = rec.current.torn
        last_written = rec.current.first_free - 2
        if len(torn) > 1:
            bad.append(f"I7: {len(torn)} torn entries in the current page: {torn}")
        elif torn and torn[0] != last_written:
            bad.append(f"I7: torn entry #{torn[0]} is not the last written (#{last_written})")

    # I8 the status reply agrees with the flash
    if status is not None and rec.current is not None:
        last = (fwu.LAST_PENDING if lay == fwu.LAYOUT_COPY_INSTALL and rp.install_loc is not None
                else rp.last_result)
        if status.last_update != last:
            bad.append(f"I8: status says last update {fwu.LAST_NAMES.get(status.last_update)}, "
                       f"records say {fwu.LAST_NAMES.get(last)}")
        if status.route is not None and lay == fwu.LAYOUT_AB and status.route != rp.last_route:
            bad.append(f"I8: status says the last route was {fwu.ROUTE_NAMES.get(status.route)}, "
                       f"records say {fwu.ROUTE_NAMES.get(rp.last_route)}")
        if status.running == fwu.RUNNING_CONFIRMED and rp.confirmed_crc is not None:
            running = [im for im in after.images.values() if im.valid and im.crc == rp.confirmed_crc]
            if not running:
                bad.append(f"I8: status says confirmed, but no valid image has the confirmed CRC {rp.confirmed_crc:#010x}")
            elif status.version != running[0].version:
                bad.append(f"I8: status says v{fwu.version_text(status.version)}, "
                           f"the confirmed image is v{fwu.version_text(running[0].version)}")

    # I12 the update writes only its target
    for loc, b in before.images.items():
        a = after.images.get(loc)
        if loc in changed or a is None:
            continue
        if (b.valid, b.sha256) != (a.valid, a.sha256):
            bad.append(f"I12: {LOCATION_NAMES[lay][loc]} changed: {b.text()} -> {a.text()}")
    return bad


def elf_symbol(elf: bytes, name: str) -> int:
    """The address of a symbol in a 32-bit little-endian ELF. Refuses a name found twice."""
    if elf[:6] != b"\x7fELF\x01\x01":
        raise fwu.FwuError("not a 32-bit little-endian ELF")
    shoff, = struct.unpack_from("<I", elf, 32)
    size, count = struct.unpack_from("<HH", elf, 46)
    sections = [struct.unpack_from("<10I", elf, shoff + i * size) for i in range(count)]
    found = set()
    for sec in sections:
        if sec[1] != 2:                      # SHT_SYMTAB
            continue
        strings = sections[sec[6]][4]
        for at in range(sec[4], sec[4] + sec[5], 16):
            st_name, value, _size, _info, _other, shndx = struct.unpack_from("<IIIBBH", elf, at)
            begin = strings + st_name
            if shndx and elf[begin:elf.index(b"\0", begin)] == name.encode():
                found.add(value)
    if len(found) != 1:
        raise fwu.FwuError(f"{name}: found {len(found)} times in the ELF")
    return found.pop()


# --- the bench --------------------------------------------------------------------

DEFAULT_BENCH_FILE = Path(r"C:\hil\fwu-bench.json")
CLI_DEFAULT = Path(r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe")


@dataclass
class BenchConfig:
    """The bench file: JSON, kept out of the repository (fwu_bench.example.json shows one)."""
    usb_port: str = ""
    release_hex: str = ""                 # the combined hex of the build under test
    layout: int = 0                       # the layout that build has: 1 A/B, 2 copy-install
    stlink_cli: str = str(CLI_DEFAULT)
    stlink_serial: str | None = None
    dfu_port: str = "USB1"
    evidence_root: str = r"C:\hil\fwu-runs"
    infomem_master: str | None = None     # C:\hil\fwu-images\unit\<unit>_infomem.bin
    baseline_hex: str | None = None       # a release from before the boot stage (migration)
    debug_hex: str | None = None          # a Debug combined hex of the same build (wdg_debug)
    bt_classic_port: str | None = None    # the paired Classic SPP COM port
    ble_mac: str | None = None            # the unit's MAC, for BLE through bleak
    dock_port: str | None = None          # the dock's COM port (dock cases)
    usb_drive: str | None = None          # the unit's drive, e.g. "E:"; else the only removable one
    attended: bool = False                # an operator is present: run the P cases
    battery: str = "removable"            # none (USB-C out cuts the power) | wired | removable
    answer_file: str | None = None        # prompts also take their answer from this file
    test_builds: dict = field(default_factory=dict)   # hang_after_start, never_confirms, crash_loop -> hex
    timeouts: dict = field(default_factory=dict)      # overrides of Bench.TIMEOUTS

    @classmethod
    def load(cls, path: Path) -> "BenchConfig":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        known = {f for f in cls.__dataclass_fields__}
        unknown = set(raw) - known - {"comment", "_comment"}
        if unknown:
            raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
        return cls(**{k: v for k, v in raw.items() if k in known})


def bench_argv(argv: list[str]) -> tuple[Path, list[str]]:
    """Take --bench FILE out of argv; else FWU_BENCH, else C:\\hil\\fwu-bench.json."""
    out, path, i = [], None, 0
    while i < len(argv):
        a = argv[i]
        if a == "--bench" and i + 1 < len(argv):
            path = argv[i + 1]
            i += 2
            continue
        if a.startswith("--bench="):
            path = a.split("=", 1)[1]
        else:
            out.append(a)
        i += 1
    return Path(path or os.environ.get("FWU_BENCH") or DEFAULT_BENCH_FILE), out


class UnitOutOfService(Exception):
    """Recovery failed: the run stops rather than mark later cases failed (section 10)."""


class Evidence:
    """One folder per run, one per case: every command and reply, every prompt,
    the flash before and after, all with times (test architecture section 8)."""

    def __init__(self, root: Path, run_name: str):
        stamp = _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.run_dir = Path(root) / f"{run_name}_{stamp}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.case_dir = self.run_dir
        self._log = None
        self.open_case("_run")

    def open_case(self, name: str) -> Path:
        if self._log:
            self._log.close()
        self.case_dir = self.run_dir / name
        self.case_dir.mkdir(parents=True, exist_ok=True)
        self._log = open(self.case_dir / "events.jsonl", "a", encoding="utf-8")
        return self.case_dir

    def log(self, event: str, **data) -> None:
        rec = {"t": round(time.time(), 3), "event": event, **data}
        self._log.write(json.dumps(rec, default=str) + "\n")
        self._log.flush()

    def save(self, name: str, data: bytes | str) -> Path:
        p = self.case_dir / name
        if isinstance(data, str):
            p.write_text(data, encoding="utf-8")
        else:
            p.write_bytes(data)
        return p

    def close(self) -> None:
        if self._log:
            self._log.close()
            self._log = None


class LoggedDock:
    """A DockSerial whose every frame goes into the evidence."""

    def __init__(self, dock, ev: Evidence, link: str = "usb"):
        self.d, self.ev, self.link = dock, ev, link

    def request(self, cmd, comp, prop, data=b""):
        self.ev.log("tx", link=self.link, frame=fwu.frame(cmd, comp, prop, data).hex())
        r = self.d.request(cmd, comp, prop, data)
        self.ev.log("rx", link=self.link, code=r.name, comp=r.comp, prop=r.prop, data=r.data.hex())
        return r

    def close(self):
        self.d.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class LoggedPort:
    """A serial-like Bluetooth port whose writes, and the bytes read after each,
    go into the evidence."""

    def __init__(self, port, ev: Evidence, link: str):
        self.p, self.ev, self.link = port, ev, link
        self._rx = bytearray()

    def _flush_rx(self):
        if self._rx:
            self.ev.log("rx", link=self.link, bytes=bytes(self._rx).hex())
            self._rx.clear()

    def write(self, b):
        self._flush_rx()
        self.ev.log("tx", link=self.link, bytes=bytes(b).hex())
        return self.p.write(b)

    def read(self, n=1):
        b = self.p.read(n)
        self._rx += b
        return b

    @property
    def in_waiting(self) -> int:
        return self.p.in_waiting

    def reset_input_buffer(self):
        self.p.reset_input_buffer()

    def close(self):
        self._flush_rx()
        self.p.close()


class Bench:
    """The unit and everything wired to it."""

    TIMEOUTS = {
        "port_gone": 80.0,          # after End, the CDC port goes: about 2 s, or up to about 62 s
                                    # while the PC uses the unit's drive (both options, 22 Dec 2026)
        "bt_reboot": 90.0,          # a held restart: 10 s settle, then the drive idle for 10 s
        "settle": 300.0,            # End to a settled confirmed image (two 65 s starts in a rollback)
        "back": 90.0,               # a reset to the CDC port back
        "dfu": 30.0,                # ST's DFU to appear
        "session_idle": 60.0,       # a session with no command ends
        "bt_reply": 3.0,            # Bluetooth: no reply in this long counts as none
        "bt_open": 20.0,            # to go on trying a Bluetooth port that will not open
        "bt_up": 120.0,             # a reset to the Bluetooth module answering (up to about 90 s)
        "bt_repeats": 10,           # fwu.g4.repeat_updates: updates in a row (a count)
        "boot_loop": 900.0,         # 10 crash-looping starts to ST's bootloader
    }

    def __init__(self, cfg: BenchConfig, ev: Evidence | None = None, quiet: bool = False):
        self.cfg = cfg
        self.cli = Path(cfg.stlink_cli)
        self.timeouts = {**self.TIMEOUTS, **cfg.timeouts}
        self.ev = ev
        self.quiet = quiet
        self.timings: list[dict] = []          # every whole update, for the timing cases
        self.bt_no_reply: dict[str, int] = {}  # Bluetooth commands that got no reply, per link
        self.stlink_rereads = 0                # ST-Link reads that failed; each is tried up to 3 times
        self.bt_reopens: dict[str, int] = {}   # times a Bluetooth port had to be opened again, per link
        self.bt_reply_times: dict[str, dict[int, list[float]]] = {}    # per link and opcode, seconds
        self.dev1316: list[dict] = []          # ST's bootloader missed the jump after DFU
        self.erases: dict[str, int] = {}       # pages erased, per region (flash wear, section 10)
        self.out_of_service = ""
        self._release_mem = None

    # --- what the bench has -----------------------------------------------------
    def has(self, need: str) -> bool:
        c = self.cfg
        return {
            "baseline": bool(c.baseline_hex), "debug_build": bool(c.debug_hex),
            "classic": bool(c.bt_classic_port), "ble": bool(c.ble_mac), "dock": bool(c.dock_port),
            "infomem_master": bool(c.infomem_master), "attended": c.attended,
            "elf": self._elf().suffix == ".elf" and self._elf().is_file(),   # to read the firmware's variables
            "battery": c.battery != "none",                      # the unit runs with USB-C out
            "power_cut": c.battery in ("none", "removable"),     # the operator can cut all power
        }.get(need, need.startswith("test_build:") and bool(c.test_builds.get(need.split(":", 1)[1])))

    def bench_fault(self, classic: bool) -> str | None:
        """What is wrong with the bench itself, not the unit, before a case starts: the PC's
        Bluetooth off, or the ST-Link's cable off the unit. Both happened mid-run in Dec 2026."""
        port = self.cfg.bt_classic_port
        if classic and not fwu.port_present(port):
            return f"{port} does not exist in Windows: the PC's Bluetooth is off, or the pairing is gone"
        try:
            self.read(0x0BFA0700, 12)                            # the unit's ID, only for the contact
        except fwu.FwuError as e:
            if "0.00V" in str(e):
                return "the ST-Link reads 0.00 V from the unit: its cable is off"
        return None

    def say(self, text: str) -> None:
        if not self.quiet:
            text = text.encode("ascii", "replace").decode()      # the CLI's progress bar breaks a cp1252 log
            print(f"[{_dt.datetime.now():%H:%M:%S}] {text}", flush=True)
        if self.ev:
            self.ev.log("note", text=text)

    def prompt(self, text: str, ask: str = "press Enter when done") -> str:
        """An operator step: timestamped in the evidence, before and after."""
        if not self.cfg.attended:
            raise RuntimeError("an operator step on an unattended run")
        if self.ev:
            self.ev.log("prompt", text=text)
        print("\n" + "=" * 72 + f"\nOPERATOR [{_dt.datetime.now():%H:%M:%S}]: {text}\n" + "=" * 72, flush=True)
        answer = self._answer(ask).strip()
        if self.ev:
            self.ev.log("prompt_done", text=text, answer=answer)
        return answer

    def _answer(self, ask: str) -> str:
        """The operator's answer: a line typed here, or, with answer_file set, the text of
        that file (written by whoever relays the operator, e.g. from a chat). A stale file
        from an earlier prompt is removed first."""
        if not self.cfg.answer_file:
            return input(f"  ({ask}) > ")
        path = Path(self.cfg.answer_file)
        path.unlink(missing_ok=True)
        print(f"  ({ask}; or write the answer to {path}) > ", end="", flush=True)
        try:
            import msvcrt
        except ImportError:
            msvcrt = None
        typed = ""
        while True:
            if path.exists():
                time.sleep(0.2)              # let the writer finish
                text = path.read_text(encoding="utf-8-sig").strip()
                path.unlink(missing_ok=True)
                print(f"{text}  [from {path.name}]", flush=True)
                return text
            while msvcrt is not None and msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in "\r\n":
                    print(flush=True)
                    return typed
                if ch == "\x03":
                    raise KeyboardInterrupt
                typed = typed[:-1] if ch == "\b" else typed + ch
                print(ch if ch != "\b" else "\b \b", end="", flush=True)
            time.sleep(0.1)

    @property
    def cut_words(self) -> str:
        """What the operator does to cut all power."""
        return "unplug USB-C" if self.cfg.battery == "none" else "unplug USB-C AND pull the battery"

    @property
    def restore_words(self) -> str:
        return "Plug USB-C back in." if self.cfg.battery == "none" else "Refit the battery, then plug USB-C back in."

    def ask_yes(self, question: str) -> bool:
        return self.prompt(question, "y/n").lower().startswith("y")

    # --- release file -------------------------------------------------------------
    @property
    def release_mem(self) -> dict[int, int]:
        if self._release_mem is None:
            self._release_mem = fwu.read_hex(self.cfg.release_hex)
        return self._release_mem

    def release_for(self, cap: fwu.Capability) -> fwu.Image:
        return fwu.release_image(self.cfg.release_hex, cap)

    def running_build(self, cap: fwu.Capability) -> fwu.Image:
        """The release's build for the slot the unit runs from (A/B), or the app (copy-install)."""
        addr = fwu.APP_ADDR if cap.layout == fwu.LAYOUT_COPY_INSTALL else \
            (fwu.SLOT_A_ADDR if cap.running_slot == 1 else fwu.SLOT_B_ADDR)
        return fwu.image_at(self.release_mem, addr)

    @property
    def release_version(self) -> tuple[int, int, int]:
        return fwu.image_at(self.release_mem, fwu.APP_ADDR).version

    @property
    def boot_version(self) -> int:
        return struct.unpack_from("<I", bytes(self.release_mem.get(fwu.BOOT_MARKER_ADDR + 4 + i, 0xFF)
                                             for i in range(4)))[0]

    # --- the USB link -------------------------------------------------------------
    def usb(self, port: str | None = None, timeout_s: float = 2.0):
        d = fwu.DockSerial(port or self.cfg.usb_port, timeout_s)
        return LoggedDock(d, self.ev, "usb" if port is None else port) if self.ev else d

    def usb_present(self) -> bool:
        return fwu.port_present(self.cfg.usb_port)

    def wait_usb(self, present: bool = True, timeout_s: float | None = None) -> bool:
        return fwu.wait_port(self.cfg.usb_port, present, timeout_s or self.timeouts["back"])

    def capability(self) -> fwu.Capability | None:
        with self.usb() as d:
            return fwu.FwuLink(d).capability()

    def status(self) -> fwu.Status:
        with self.usb() as d:
            return fwu.FwuLink(d).status()

    def try_status(self) -> fwu.Status | None:
        try:
            return self.status() if self.usb_present() else None
        except (fwu.FwuError, fwu.DockError, OSError):
            return None

    def enter_st_bootloader(self, seconds: int = 1, port: str | None = None) -> fwu.Reply:
        """Dock command 0x09 (UART_PROP_ENTER_BOOTLOADER) over USB."""
        with self.usb(port) as d:
            return d.request(fwu.CMD_SET, 0x01, 0x09, bytes([seconds]))

    def wait_settled(self, want_version=None, end_time: float | None = None) -> fwu.Outcome:
        out = fwu.wait_outcome(self.cfg.usb_port, end_time or time.monotonic(), want_version,
                               timeout_s=self.timeouts["settle"], gone_timeout_s=0.1)
        if self.ev:
            self.ev.log("settled", status=out.status.text(), states=out.states)
        return out

    # --- the unit's USB drive ---------------------------------------------------------
    def drive(self) -> Path | None:
        """The unit's SD card as Windows shows it: the bench file's usb_drive, or the only
        removable drive with a medium. None when there is none, or more than one."""
        if self.cfg.usb_drive:
            p = Path(self.cfg.usb_drive.rstrip("\\/") + "\\")
            return p if p.exists() else None
        if os.name != "nt":
            return None
        import ctypes
        k = ctypes.windll.kernel32
        found = [Path(f"{c}:\\") for c in "DEFGHIJKLMNOPQRSTUVWXYZ" if k.GetDriveTypeW(f"{c}:\\") == 2]
        found = [p for p in found if p.exists()]
        return found[0] if len(found) == 1 else None

    def raw_read(self, path: Path) -> bool:
        """Read a file's first 4 KB past Windows' cache, so each call reaches the unit.
        False when the drive has gone."""
        import ctypes
        from ctypes import wintypes
        k = ctypes.WinDLL("kernel32", use_last_error=True)
        k.CreateFileW.restype = wintypes.HANDLE
        k.VirtualAlloc.restype = ctypes.c_void_p
        k.VirtualAlloc.argtypes = [ctypes.c_void_p, ctypes.c_size_t, wintypes.DWORD, wintypes.DWORD]
        k.ReadFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p, ctypes.c_void_p]
        k.CloseHandle.argtypes = [wintypes.HANDLE]
        if getattr(self, "_raw_buf", None) is None:
            self._raw_buf = k.VirtualAlloc(None, 4096, 0x3000, 0x04)     # page-aligned, as unbuffered reads need
        # GENERIC_READ, shared, OPEN_EXISTING, FILE_FLAG_NO_BUFFERING: read only, nothing is locked
        h = k.CreateFileW(str(path), 0x80000000, 0x3, None, 3, 0x20000000, None)
        if h in (None, wintypes.HANDLE(-1).value):
            return False
        got = wintypes.DWORD(0)
        try:
            return bool(k.ReadFile(h, self._raw_buf, 4096, ctypes.byref(got), None)) and got.value > 0
        finally:
            k.CloseHandle(h)

    # --- the Bluetooth link ---------------------------------------------------------
    def _open_bt_port(self, link: str):
        if link == "classic":
            import serial
            # write_timeout: a write to a link the unit has just dropped must fail, not block for ever
            return serial.Serial(self.cfg.bt_classic_port, 1000000, timeout=self.timeouts["bt_reply"], write_timeout=5.0)
        if link == "ble":
            rig = Path(__file__).resolve().parents[3] / "Test" / "hil"
            if str(rig) not in sys.path:
                sys.path.insert(0, str(rig))
            from rig import ble
            return ble.BleSerial(self.cfg.ble_mac, timeout=self.timeouts["bt_reply"])
        raise ValueError(link)

    def _open_bt_retry(self, link: str):
        """Open the port, again while it will not open: a Classic port reopened about 3 s after
        its close failed every second time (unit E, Dec 2026), and opened at the next try."""
        end = time.monotonic() + self.timeouts["bt_open"]
        while True:
            try:
                return self._open_bt_port(link)
            except fwu.link_errors() as e:
                self.bt_reopens[link] = self.bt_reopens.get(link, 0) + 1
                if self.ev:
                    self.ev.log("bt_open_failed", link=link, error=str(e))
                if time.monotonic() > end:
                    raise
                time.sleep(2.0)

    def bt(self, link: str, **kw) -> fwu.FwuBtLink:
        """A connected FwuBtLink that reconnects by closing and reopening the link."""
        holder = {}

        def open_port():
            if holder.get("port") is not None:
                try:
                    holder["port"].close()
                except Exception:   # noqa: BLE001 - the link may be gone already
                    pass
                time.sleep(1.0)
            p = self._open_bt_retry(link)
            if self.ev:
                p = LoggedPort(p, self.ev, link)
                self.ev.log("bt_connect", link=link)
            holder["port"] = p
            return p

        fl = fwu.FwuBtLink(open_port(), reconnect=open_port, **kw)
        fl.link_name = link
        fl.reply_times = self.bt_reply_times.setdefault(link, {})
        return fl

    def bt_close(self, fl: fwu.FwuBtLink) -> None:
        try:
            fl.port.close()
        except Exception:   # noqa: BLE001
            pass

    def bt_open_until_up(self, link: str, deadline_s: float = 120.0) -> fwu.FwuBtLink:
        end = time.monotonic() + deadline_s
        while True:
            fl = None
            try:
                fl = self.bt(link)
                fl.status()
                return fl
            except Exception as e:   # noqa: BLE001 - pyserial, bleak and the client raise their own
                if fl is not None:
                    self.bt_close(fl)
                if time.monotonic() > end:
                    raise fwu.FwuError(f"{link}: unit not back in {deadline_s:.0f} s ({e})")
                time.sleep(3.0)

    def bt_simple(self, fl: fwu.FwuBtLink, opcode: int, arg: bytes = b"", answer_len: int = 0) -> bytes:
        """A one-byte Bluetooth command (start/stop logging, firmware version):
        the ACK, then `answer_len` bytes of response."""
        fl.port.reset_input_buffer()
        fl.port.write(bytes([opcode]) + arg)
        ack = fl.port.read(1)
        if ack != bytes([fwu.BT_ACK]):
            raise fwu.FwuError(f"command {opcode:#04x} answered {ack.hex() or 'nothing'}")
        rest = fl.port.read(answer_len + fl.crc_mode) if answer_len or fl.crc_mode else b""
        return rest

    # --- the ST-Link ----------------------------------------------------------------
    def _cli(self, args: list[str], timeout_s: float = 120) -> str:
        if self.ev:
            self.ev.log("stlink", args=" ".join(args))
        return fwu.run_cli(self.cli, args, timeout_s)

    def _swd(self) -> list[str]:
        return fwu.swd_conn(self.cfg.stlink_serial)

    def _swd_under_reset(self) -> list[str]:
        """Connect with NRST held, so the core is stopped while the flash is written. A hot-plug
        write races the running code: after an erase it faults or is reset part-way, and the
        a69a34b1 Debug combined hex failed every time with 'failed to download Sector[0]'."""
        sn = [f"sn={self.cfg.stlink_serial}"] if self.cfg.stlink_serial else []
        return ["-c", "port=SWD", "mode=UR", "reset=HWrst", *sn]

    def read(self, addr: int, length: int) -> bytes:
        """Flash or registers through the ST-Link, without stopping the unit."""
        if length <= 256:
            return fwu.swd_read(self.cli, addr, length, self.cfg.stlink_serial)
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "read.bin"
            for left in (2, 1, 0):
                try:
                    self._cli([*self._swd(), "-u", f"{addr:#010x}", str(length), str(out)], timeout_s=300)
                    break
                except fwu.FwuError as e:       # "Data read failed", once in about 2,900 reads (unit E, Dec 2026)
                    self.stlink_rereads += 1
                    if self.ev:
                        self.ev.log("stlink_read_failed", addr=f"{addr:#010x}", tries_left=left, error=str(e)[-200:])
                    if not left:
                        raise
                    time.sleep(1.0)
            data = out.read_bytes()
        if len(data) != length:
            raise fwu.FwuError(f"read {len(data)} of {length} bytes at {addr:#010x}")
        return data

    def _elf(self) -> Path:
        return Path(str(self.cfg.release_hex).replace("_combined.hex", ".elf"))

    def bt_connected(self) -> bool:
        """Whether the firmware itself sees a Bluetooth connection (shimmerStatus.btConnected),
        read through the ST-Link. Only for the build under test: the address is from its ELF."""
        at = self.symbol("shimmerStatus") + 1                # STATTypeDef: byte 1, bit 0
        for left in (2, 1, 0):
            try:
                return bool(self.read(at & ~3, 4)[at & 3] & 1)
            except fwu.FwuError:                             # one failed read must not cost a case
                if not left:
                    raise
                time.sleep(0.5)

    def wait_bt_connected(self, want: bool, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while self.bt_connected() != want:
            if time.monotonic() > end:
                return False
            time.sleep(0.5)
        return True

    def symbol(self, name: str) -> int:
        """The address of a byte variable of the build under test, from the ELF beside its hex."""
        elf = self._elf()
        if elf.suffix != ".elf" or not elf.exists():
            raise fwu.FwuError(f"no ELF beside {self.cfg.release_hex}: {name} cannot be found")
        return elf_symbol(elf.read_bytes(), name)

    def write_byte(self, addr: int, value: int) -> None:
        """One byte of RAM, without stopping the unit."""
        self._cli([*self._swd(), "-w8", f"{addr:#010x}", f"{value:#04x}"])

    def hard_reset(self) -> None:
        self._cli([*self._swd(), "-hardRst"])
        if self.ev:
            self.ev.log("reset", how="ST-Link hardware reset")

    def release_debug(self) -> None:
        """Clear the core's debug enable, which a CLI connection sets and only a power-on reset
        clears. Option 2's boot stage never enters ST's bootloader at the start limit under a
        debugger."""
        try:
            self._cli([*self._swd(), "-w32", f"{DHCSR_ADDR:#010x}", "0xa05f0000"])
        except fwu.FwuError:
            pass                             # the CLI may lose the core as it clears it

    def halt(self) -> None:
        self._cli([*self._swd(), "-halt"])

    def run(self) -> None:
        self._cli([*self._swd(), "-run"])

    def flash_file(self, path: str | Path, addr: int | None = None) -> None:
        args = [*self._swd_under_reset(), "-w", str(path)] + ([f"{addr:#010x}"] if addr is not None else []) + ["-v"]
        self._cli(args, timeout_s=600)

    def erase_pages(self, addrs: list[int], region: str = "") -> None:
        self._cli([*self._swd(), "-e", *[str(fwu.page_number(a)) for a in addrs]])
        self.erases[region or "pages"] = self.erases.get(region or "pages", 0) + len(addrs)

    def erase_image(self, addr: int) -> None:
        """Erase the first page of an image: its vector table and header go."""
        self.erase_pages([addr], f"image {addr:#010x}")
        if self.read(addr + fwu.HEADER_OFFSET, 16) != b"\xff" * 16:
            raise fwu.FwuError(f"image at {addr:#010x} still has a header after erasing its first page")

    def erase_records(self) -> None:
        fwu.erase_update_state(self.cli, self.cfg.stlink_serial)
        self.erases["status pages"] = self.erases.get("status pages", 0) + 2

    def write_page(self, addr: int, data: bytes) -> None:
        """Rewrite one status page and reset, with the core held in reset meanwhile (the CLI
        erases the page it writes).

        The blank end of the page is left out: a place written with FFs reads as erased, but the
        chip refuses the firmware's next write there (seen on unit E, 23 Dec 2026)."""
        if addr not in fwu.STATUS_PAGES or len(data) != fwu.PAGE_SIZE:
            raise ValueError(f"not a whole status page: {addr:#010x}, {len(data)} bytes")
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "page.bin"
            used = -(-len(data.rstrip(b"\xff")) // ENTRY) * ENTRY
            p.write_bytes(data[:used])
            self._cli([*self._swd_under_reset(), "-w", str(p), f"{addr:#010x}", "-v", "-hardRst"], timeout_s=300)
        self.erases["status pages"] = self.erases.get("status pages", 0) + 1

    def mass_erase(self) -> None:
        self._cli([*self._swd(), "-e", "all"], timeout_s=300)
        self.erases["mass"] = self.erases.get("mass", 0) + 1

    def vtor(self) -> int:
        return struct.unpack("<I", self.read(VTOR_ADDR, 4))[0]

    def in_st_rom(self) -> bool:
        try:
            v = self.vtor()
        except fwu.FwuError:
            return False
        return ST_ROM[0] <= v < ST_ROM[1]

    def handoff_clocked(self) -> tuple[str, Handoff]:
        """The hand-off block with the RTC APB clock on (firmware without the boot stage, or
        ST's ROM, may leave it off: a read then gives 0x40000003 in every word)."""
        v = struct.unpack("<I", self.read(RCC_APB3ENR_ADDR, 4))[0]
        if not v & (1 << 21):
            try:
                self._cli([*self._swd(), "-w32", f"{RCC_APB3ENR_ADDR:#010x}", f"{v | (1 << 21):#010x}"])
            except fwu.FwuError:
                pass                         # the CLI reports an error on -w32 to RCC, but writes
        raw = self.read(HANDOFF_ADDR, HANDOFF_SIZE)
        return raw.hex(), decode_handoff(raw)

    def probe_reset_loop(self, samples: int = 6, gap_s: float = 1.5) -> tuple[bool, str]:
        """Is a unit that shows no USB caught in a boot-stage reset loop? (DEV-699 review
        finding 1: an NMI per flash double-ECC error that resets at every boot.) Samples the
        PC (halting briefly) and the hand-off block. A loop: most PCs in the boot stage
        (below slot A), the hand-off cause a software reset, and failedStarts not rising,
        since only a slot's start counts one."""
        pcs, causes, counts = [], [], []
        for _ in range(samples):
            try:
                out = self._cli([*self._swd(), "-halt", "-coreReg"])
                self.run()
                m = [ln.split("=")[1].strip() for ln in out.splitlines() if ln.strip().startswith("PC")]
                pcs.append(int(m[0], 16) if m else None)
                _, h = self.handoff_clocked()
                causes.append(h.reset_cause if h.valid else None)
                counts.append(h.failed_starts if h.valid else None)
            except (fwu.FwuError, ValueError, IndexError):
                pcs.append(None)
            time.sleep(gap_s)
        in_boot = sum(1 for p in pcs if p is not None and fwu.BOOT_ADDR <= p < fwu.SLOT_A_ADDR)
        seen = [c for c in counts if c is not None]
        loop = (in_boot * 2 > len(pcs)
                and any(c is not None and c & SOFTWARE_FLAG for c in causes)
                and bool(seen) and max(seen) == min(seen))
        text = ("PCs " + " ".join("?" if p is None else f"{p:#010x}" for p in pcs)
                + f"; {in_boot}/{len(pcs)} in the boot stage; hand-off causes "
                + " ".join("?" if c is None else f"{c:#010x}" for c in causes)
                + f"; failedStarts {counts}")
        verdict = ("boot-stage reset loop" if loop else "not a boot-stage reset loop") + f" ({text})"
        self.say(verdict)
        if self.ev:
            self.ev.log("reset_loop_probe", loop=loop, pcs=pcs, causes=causes, failed_starts=counts)
        return loop, verdict

    def wait_healthy(self, timeout_s: float = 120.0) -> bool:
        """Until the hand-off says no start is pending (failedStarts 0: the firmware has been
        healthy for 10 s, about 42 s after a reset on unit C). Resets faster than that count
        towards the boot-loop limit (10), which then sends the unit to ST's bootloader in the
        middle of a later case."""
        end = time.monotonic() + timeout_s
        h = None
        while True:
            try:
                _, h = self.handoff_clocked()
                if h.valid and h.failed_starts == 0:
                    return True
            except fwu.FwuError:
                pass
            if time.monotonic() > end:
                self.say(f"not healthy within {timeout_s:.0f} s (hand-off: {h.text() if h else 'unread'})")
                return False
            time.sleep(3.0)

    def _set_bits(self, addr: int, mask: int) -> None:
        v = struct.unpack("<I", self.read(addr, 4))[0]
        if v & mask != mask:
            try:
                self._cli([*self._swd(), "-w32", f"{addr:#010x}", f"{v | mask:#010x}"])
            except fwu.FwuError:
                pass                         # the CLI reports an error on -w32 to RCC/PWR, but writes

    def _backup_registers_on(self) -> None:
        self._set_bits(RCC_AHB3ENR_ADDR, 1 << 2)       # PWREN
        self._set_bits(RCC_APB3ENR_ADDR, 1 << 21)      # RTCAPBEN
        self._set_bits(PWR_DBPR_ADDR, 1 << 0)          # DBP: backup registers writable

    def arm_fault(self, mode: int, block: int = 0, delay: int = 0) -> None:
        """Set the fault_injection build's next fault. It outlives a reset, not a power cut."""
        word = 0xEC000000 | mode << 20 | block << 12 | delay
        self._backup_registers_on()
        for addr, val in ((FAULT_ECC_COUNT_ADDR, 0), (FAULT_ADDR, word)):
            try:
                self._cli([*self._swd(), "-w32", f"{addr:#010x}", f"{val:#010x}"])
            except fwu.FwuError:
                pass
        now = self.fault_word()             # mode 3 may have struck already
        if now != word and now != word | 0x01000000:
            raise fwu.FwuError(f"the fault {word:#010x} was not taken by the backup register")
        if self.ev:
            self.ev.log("fault_armed", mode=mode, block=block, delay=delay)

    def clear_fault(self) -> None:
        self._backup_registers_on()
        try:
            self._cli([*self._swd(), "-w32", f"{FAULT_ADDR:#010x}", "0x00000000"])
        except fwu.FwuError:
            pass

    def fault_word(self) -> int:
        self._backup_registers_on()
        return struct.unpack("<I", self.read(FAULT_ADDR, 4))[0]

    def fault_state(self) -> str:
        """"armed", "struck", or "lost" (the backup register no longer holds the fault)."""
        return {FAULT_ARMED: "armed", FAULT_STRUCK: "struck"}.get(self.fault_word() >> 24, "lost")

    def wait_struck(self, timeout_s: float) -> str:
        """The fault's state once it has struck, or at the timeout. A read just as the unit restarts
        gives zeros (the backup registers' clock is off) or fails, so "lost" is not taken at once."""
        end = time.monotonic() + timeout_s
        state = "not read"
        while state != "struck" and time.monotonic() < end:
            time.sleep(1.0)
            try:
                state = self.fault_state()
            except fwu.FwuError as e:
                state = f"not read: {e}"
        return state

    def fault_count(self) -> int:
        self._backup_registers_on()
        return struct.unpack("<I", self.read(FAULT_ECC_COUNT_ADDR, 4))[0]

    def write_infomem(self, data: bytes) -> None:
        """Write infomem back and reset (the CLI erases the pages it writes)."""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "infomem.bin"
            p.write_bytes(data)
            self._cli([*self._swd_under_reset(), "-w", str(p), f"{fwu.INFOMEM_ADDR:#010x}", "-v", "-hardRst"],
                      timeout_s=300)

    def arm_handoff(self) -> str:
        """In ST's DFU, before the write and Go: mark the hand-off block so the next read
        tells who ran after the Go. resetCause = 0 (re-sealed), word 7 = ARMED; the marker
        (word 5) is kept for the route. Afterwards: word 7 not ARMED = the backup registers
        were cleared; the block exactly as armed = the boot stage never ran; cause set and
        marker set = it ran and entered ST's bootloader again; otherwise it started a slot."""
        self._set_bits(RCC_AHB3ENR_ADDR, 1 << 2)       # PWREN
        self._set_bits(RCC_APB3ENR_ADDR, 1 << 21)      # RTCAPBEN
        self._set_bits(PWR_DBPR_ADDR, 1 << 0)          # DBP: backup registers writable
        magic, _cause, req, failed = struct.unpack("<4I", self.read(HANDOFF_ADDR, 16))
        # word 5 (the entered-ST's-bootloader marker) is left alone: the boot stage reads it
        # to report route 3 for an image adopted after ST's bootloader; clearing it made the
        # route read as the dock (4). "Did not run" is told by the whole block being as armed.
        writes = {HANDOFF_ADDR + 4: 0,
                  HANDOFF_ADDR + 16: (~(magic ^ 0 ^ req ^ failed)) & 0xFFFFFFFF,
                  HANDOFF_ADDR + 28: HANDOFF_ARMED}
        for addr, val in writes.items():
            try:
                self._cli([*self._swd(), "-w32", f"{addr:#010x}", f"{val:#010x}"])
            except fwu.FwuError:
                pass
        raw = self.read(HANDOFF_ADDR, HANDOFF_SIZE)
        armed = struct.unpack_from("<8I", raw)
        ok = armed[1] == 0 and armed[7] == HANDOFF_ARMED
        self._armed_raw = raw.hex()
        text = f"hand-off armed before the Go: {raw.hex()} ({'ok' if ok else 'NOT as written'})"
        self.say(text)
        if self.ev:
            self.ev.log("handoff_armed", raw=raw.hex(), ok=ok)
        return text

    def handoff_verdict(self) -> str:
        """Read an armed hand-off block (RTC APB clock on) and say who ran after the Go."""
        raw, h = self.handoff_clocked()
        w = struct.unpack_from("<8I", bytes.fromhex(raw))
        armed = getattr(self, "_armed_raw", None)
        if w[7] != HANDOFF_ARMED:
            who = "the backup registers were cleared (word 7 no longer armed)"
        elif armed is not None and raw == armed:
            who = "the boot stage did NOT run after the Go (the block is exactly as armed)"
        elif w[1] == 0 and w[5] != ENTERED_ST_BOOTLOADER:
            # a boot stage without the reset-first runs after the Go with no reset flag set,
            # so it writes cause 0; the start count or the check word still changes
            who = ("the boot stage ran after the Go without a reset first (cause 0) and started "
                   f"a slot (failedStarts {w[3]})")
        elif w[1] != 0 and w[5] == ENTERED_ST_BOOTLOADER:
            who = "the boot stage ran after the Go and entered ST's bootloader again"
        elif w[1] != 0:
            who = "the boot stage ran after the Go and started a slot"
        else:
            who = "unexpected: cause 0 with the marker set"
        text = f"hand-off after the Go: {raw} -> {who}; {h.text()}"
        self.say(text)
        if self.ev:
            self.ev.log("handoff_verdict", raw=raw, verdict=who)
        return text

    def capture_stuck(self, tag: str) -> str:
        """Where a unit is when it does not come back: VTOR, RCC_CSR, the hand-off block,
        USB and ST's DFU, and the flash. Read without stopping the core, before any recovery."""
        lines = [f"capture {tag}"]

        def word(addr: int) -> str:
            return f"{struct.unpack('<I', self.read(addr, 4))[0]:#010x}"

        def pc() -> str:
            # halt, read the core registers, let it run again: PC 0x0BF9xxxx = ST's ROM,
            # 0x0800xxxx below slot A = the boot stage, 0x08008000+ = slot A
            out = self._cli([*self._swd(), "-halt", "-coreReg"])
            self.run()
            return " ".join(ln.strip() for ln in out.splitlines()
                            if ln.strip().startswith(("PC", "SP", "LR", "xPSR", "R0 ", "R1 ", "R2 ", "R3 ")))

        def set_bit(addr: int, bit: int) -> str:
            """Turn a clock on over SWD (the ROM may leave it off), so the next read is real."""
            v = struct.unpack("<I", self.read(addr, 4))[0]
            if not v & (1 << bit):
                try:
                    self._cli([*self._swd(), "-w32", f"{addr:#010x}", f"{v | (1 << bit):#010x}"])
                except fwu.FwuError:
                    pass                     # the CLI reports an error on -w32 to RCC, but writes
            return word(addr)

        for name, fn in (("VTOR", lambda: f"{self.vtor():#010x}"),
                         ("RCC_CSR", lambda: word(RCC_CSR_ADDR)),
                         ("FLASH_OPTR (nBOOT0 bit 27, nSWBOOT0 bit 26)", lambda: word(FLASH_OPTR_ADDR)),
                         ("RCC_AHB2ENR1 (GPIOH bit 7, OTG bits 14-15)", lambda: word(RCC_AHB2ENR1_ADDR)),
                         # left on by the boot stage before it enters the ROM (BootHw_init), off after
                         # a hardware boot into the ROM: read before anything is changed
                         ("RCC_AHB3ENR (PWREN bit 2)", lambda: word(RCC_AHB3ENR_ADDR)),
                         ("RCC_APB3ENR (RTCAPBEN bit 21)", lambda: word(RCC_APB3ENR_ADDR)),
                         ("PWR_DBPR (DBP bit 0)", lambda: word(PWR_DBPR_ADDR)),
                         ("GPIOA_IDR (bit 9 VBUS, bit 1 dock detect)", lambda: word(GPIOA_IDR_ADDR)),
                         ("GPIOH_IDR as found (bit 3 = BOOT0)", lambda: word(GPIOH_IDR_ADDR)),
                         ("hand-off raw as found", lambda: self.read(HANDOFF_ADDR, HANDOFF_SIZE).hex()),
                         # DEV-1316: ST's ROM that lost the Go has stopped its USB (DCTL.SDIS
                         # set, GAHBCFG 0); a fresh ROM entry enumerates. Compare with a
                         # designed ROM landing (the boot-loop limit) before reading anything in
                         ("OTG_GAHBCFG", lambda: word(OTG_BASE + 0x008)),
                         ("OTG_GUSBCFG", lambda: word(OTG_BASE + 0x00C)),
                         ("OTG_GINTSTS", lambda: word(OTG_BASE + 0x014)),
                         ("OTG_DCFG", lambda: word(OTG_BASE + 0x800)),
                         ("OTG_DCTL (SDIS bit 1)", lambda: word(OTG_BASE + 0x804)),
                         ("OTG_DSTS", lambda: word(OTG_BASE + 0x808)),
                         ("core (halted briefly)", pc),
                         # then the clocks on, and the two reads again
                         ("RCC_APB3ENR after RTCAPBEN on", lambda: set_bit(RCC_APB3ENR_ADDR, 21)),
                         ("hand-off with RTCAPB on", lambda: self.handoff().text()),
                         ("hand-off raw with RTCAPB on", lambda: self.read(HANDOFF_ADDR, HANDOFF_SIZE).hex()),
                         ("RCC_AHB2ENR1 after GPIOH on", lambda: set_bit(RCC_AHB2ENR1_ADDR, 7)),
                         ("GPIOH_IDR with its clock on (bit 3 = BOOT0)", lambda: word(GPIOH_IDR_ADDR)),
                         ("dock port", lambda: f"{self.cfg.dock_port or 'none in the bench file'}; "
                                               "the suite opens it only in the dock cases"),
                         ("Consensys running", lambda: str(any(
                             n in subprocess.run(["tasklist"], capture_output=True, text=True).stdout
                             for n in ("javaw.exe", "ShimmerBLEGrpc")))),
                         ("USB CDC port", lambda: str(self.usb_present())),
                         ("ST's DFU", lambda: str(self.dfu_present()))):
            try:
                lines.append(f"  {name}: {fn()}")
            except Exception as e:   # noqa: BLE001 - capture what can be read
                lines.append(f"  {name}: unreadable ({e})")
        try:
            snap = self.snapshot(tag, full=False)
            lines.append("  " + snap.text().replace("\n", "\n  "))
        except Exception as e:   # noqa: BLE001
            lines.append(f"  snapshot: unreadable ({e})")
        text = "\n".join(lines)
        self.say(text)
        if self.ev:
            self.ev.save(f"capture_{tag}.txt", text + "\n")
        return text

    def handoff(self) -> Handoff:
        return decode_handoff(self.read(HANDOFF_ADDR, HANDOFF_SIZE))

    def read_records(self) -> Records:
        return decode_records(self.read(fwu.STATUS_PAGES[0], fwu.PAGE_SIZE),
                              self.read(fwu.STATUS_PAGES[1], fwu.PAGE_SIZE))

    def read_image(self, loc: int) -> FlashImage:
        addr = LOCATIONS[self.cfg.layout][loc]
        head = self.read(addr, fwu.HEADER_OFFSET + fwu.HEADER_SIZE)
        link = fwu.APP_ADDR if self.cfg.layout == fwu.LAYOUT_COPY_INSTALL else addr
        return image_from_bytes(addr, head, lambda n: self.read(addr, n), link)

    def snapshot(self, tag: str, full: bool = True) -> Snapshot:
        """The flash as the cases judge it. `full` adds the boot stage and infomem."""
        lay = self.cfg.layout
        pages = (self.read(fwu.STATUS_PAGES[0], fwu.PAGE_SIZE), self.read(fwu.STATUS_PAGES[1], fwu.PAGE_SIZE))
        images = {loc: self.read_image(loc) for loc in LOCATIONS[lay]}
        snap = Snapshot(tag, lay, pages, images, handoff=self.handoff(), taken=time.time())
        if full:
            snap.boot_sha = hashlib.sha256(self.read(fwu.BOOT_ADDR, BOOT_SIZE)).hexdigest()
            snap.infomem = self.read(fwu.INFOMEM_ADDR, INFOMEM_SIZE)
        if self.ev:
            self.ev.save(f"status_pages_{tag}.bin", pages[0] + pages[1])
            self.ev.save(f"snapshot_{tag}.txt", snap.text() + "\n\n" + snap.records.text(lay))
            if snap.infomem:
                self.ev.save(f"infomem_{tag}.bin", snap.infomem)    # so an I2 failure can be diffed
        return snap

    # --- ST's DFU -------------------------------------------------------------------
    def dfu_present(self) -> bool:
        try:
            out = fwu.run_cli(self.cli, ["-l", "usb"], timeout_s=30)
        except fwu.FwuError:
            return False
        return f"Device Index           : {self.cfg.dfu_port}" in out or self.cfg.dfu_port in out

    def wait_dfu(self, present: bool = True, timeout_s: float | None = None) -> bool:
        end = time.monotonic() + (timeout_s or self.timeouts["dfu"])
        while time.monotonic() < end:
            if self.dfu_present() == present:
                return True
            time.sleep(1.0)
        return False

    def dfu_flash(self, hex_path: str | Path) -> None:
        """Flash a file through ST's DFU and leave it (Go). Whether the unit came back is the
        caller's to judge. DEV-1316's lost jump leaves NO USB presence (ST's ROM stops its USB
        for the leave), so ST's DFU still listed afterwards is not DEV-1316, and is no longer
        reset away here: the case sees it (BenchCase.assert_back_after_dfu)."""
        self._cli(["-c", f"port={self.cfg.dfu_port}", "-w", str(hex_path), "-v", "-s"], timeout_s=600)
        self.wait_usb(True, 20.0)

    # --- known states, switch and recovery (test architecture 2.2 and 10) -------------
    def infomem_to_write(self, infomem: bytes | None = None) -> bytes:
        """What a clean flash writes back: the infomem given (or read now), or the bench
        file's master copy when that is blank (a unit erased by hand)."""
        saved = infomem if infomem is not None else self.read(fwu.INFOMEM_ADDR, INFOMEM_SIZE)
        if self.cfg.infomem_master and saved == b"\xff" * INFOMEM_SIZE:
            saved = Path(self.cfg.infomem_master).read_bytes()
        return saved

    def flash_clean(self, hex_path: str | Path, infomem: bytes | None = None) -> None:
        """Save infomem, mass-erase, flash the file, write infomem back, reset."""
        saved = self.infomem_to_write(infomem)
        if self.ev:
            self.ev.save("infomem_saved.bin", saved)
        # One CLI session for erase, image, infomem and reset. As separate calls, the image
        # just flashed ran between them, its watchdog fired while the next call held the core,
        # and infomem read back wrong (unit C, fw e2a8eac9, 10 Dec 2026). The CLI verifies each
        # write (-v); infomem is not read back afterwards, because the firmware may rewrite it
        # from the SD card's sdlog.cfg at its first start.
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "infomem.bin"
            p.write_bytes(saved)
            self._cli([*self._swd_under_reset(), "-e", "all", "-w", str(hex_path), "-v",
                       "-w", str(p), f"{fwu.INFOMEM_ADDR:#010x}", "-v", "-hardRst"], timeout_s=900)
        self.erases["mass"] = self.erases.get("mass", 0) + 1
        if self.ev:
            self.ev.log("reset", how="ST-Link hardware reset, end of the clean flash")

    def switch_to(self, hex_path: str | Path, layout: int) -> list[str]:
        """The switch procedure. Returns what its checks found wrong (empty: good)."""
        sha = hashlib.sha256(Path(hex_path).read_bytes()).hexdigest()
        self.say(f"switch to {hex_path} (layout {layout}, SHA-256 {sha[:16]}...)")
        saved = self.infomem_to_write()
        self.flash_clean(hex_path, saved)
        bad = []
        pages = (self.read(fwu.STATUS_PAGES[0], 64), self.read(fwu.STATUS_PAGES[1], 64))
        if not self.wait_usb(True):
            return ["the unit did not come back on USB after the switch"]
        time.sleep(2.0)
        out = self.wait_settled()
        cap = self.capability()
        if cap is None or cap.layout != layout:
            bad.append(f"capability names layout {cap.layout if cap else 'none'}, expected {layout}")
        # A clean flash is a new image from outside. Builds that report the route record it
        # as succeeded by route 4 (no ST's-bootloader marker: SWD and the dock look alike);
        # older builds and option 2 leave the last update at none.
        fresh = (fwu.LAST_NONE, None) if out.status.route is None else (fwu.LAST_OK, fwu.ROUTE_DOCK)
        if (out.status.last_update, out.status.route) != fresh:
            bad.append(f"after a clean flash: {out.status.text()}; expected last update "
                       f"{fwu.LAST_NAMES[fresh[0]]}" + ("" if fresh[1] is None else ", route the dock"))
        now = self.read(fwu.INFOMEM_ADDR, INFOMEM_SIZE)
        changed = [i for i in range(INFOMEM_SIZE) if now[i] != saved[i]]
        if len(changed) > INFOMEM_FIRMWARE_REWRITE_MAX:
            bad.append(f"infomem not as saved: {len(changed)} bytes differ, first at {changed[0]:#06x}")
        elif changed:
            # the firmware rewrites a few fields at its first start: the Bluetooth baud default
            # when it is 0 (byte 30), and the SD card's sdlog.cfg settings. Noted, not a fault
            self.say("infomem: the firmware rewrote " + ", ".join(f"{i:#06x}" for i in changed)
                     + " at its first start")
        if self.read(fwu.BOOT_MARKER_ADDR, 4) != struct.pack("<I", fwu.BOOT_MARKER):
            bad.append("no boot stage marker")
        if any(p != b"\xff" * 64 for p in pages):
            bad.append("status pages not blank before the first start")
        if self.ev:
            self.ev.log("switch", to=str(hex_path), sha256=sha, problems=bad)
        return bad

    def restore_release(self, clear_records: bool = False) -> fwu.Outcome:
        """Put the build under test back through the ST-Link and wait for it."""
        self.say("restore the build under test through the ST-Link")
        if clear_records:
            self.erase_records()
        self.flash_file(self.cfg.release_hex)
        self.hard_reset()
        if not self.wait_usb(True):
            raise fwu.FwuError("not back on USB after flashing the release")
        return self.wait_settled()

    def unit_state(self) -> str:
        if self.try_status() is not None:
            return "running"
        if self.dfu_present():
            return "st_bootloader"
        return "silent"

    def in_known_state(self, want_version=None) -> bool:
        st = self.try_status()
        if (st is None or st.running != fwu.RUNNING_CONFIRMED or st.session != fwu.SESSION_IDLE
                or st.version != (want_version or self.release_version)):
            return False
        return want_version is not None or self.runs_release()

    def runs_release(self) -> bool:
        """The running image is the release file's, by CRC: the Debug build has its version."""
        try:
            cap = self.capability()
            if cap is None:
                return False
            addr = (fwu.APP_ADDR if cap.layout == fwu.LAYOUT_COPY_INSTALL
                    else {1: fwu.SLOT_A_ADDR, 2: fwu.SLOT_B_ADDR}[cap.running_slot])
            crc = struct.unpack("<I", self.read(addr + fwu.HEADER_OFFSET + 16, 4))[0]
        except (fwu.FwuError, fwu.DockError, OSError, KeyError) as e:
            self.say(f"cannot check the running image's CRC: {e}")
            return False
        return crc == fwu.image_at(self.release_mem, addr).crc

    def recover(self) -> None:
        """After a case that left the unit outside I1: the release through the
        ST-Link; failing that, a full clean flash. Failing that, out of service."""
        try:
            self.restore_release()
            if self.in_known_state():
                return
        except (fwu.FwuError, fwu.DockError, OSError) as e:
            self.say(f"recovery by flashing the release failed: {e}")
        try:
            self.flash_clean(self.cfg.release_hex)
            if self.wait_usb(True):
                self.wait_settled()
            if self.in_known_state():
                return
        except (fwu.FwuError, fwu.DockError, OSError) as e:
            self.say(f"recovery by a clean flash failed: {e}")
        self.out_of_service = "the unit did not come back after a clean flash of the release"
        raise UnitOutOfService(self.out_of_service)


# --- the bench command line ---------------------------------------------------------

def _main(argv: list[str]) -> int:
    path, rest = bench_argv(argv)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("command", choices=["state", "records", "switch", "recover"])
    ap.add_argument("hex", nargs="?")
    ap.add_argument("--layout", type=int, help="switch: the layout the hex has")
    a = ap.parse_args(rest)
    cfg = BenchConfig.load(path)
    b = Bench(cfg)
    if a.command == "records":
        print(b.read_records().text(cfg.layout))
    elif a.command == "state":
        snap = b.snapshot("now", full=False)
        print(snap.text())
        st = b.try_status()
        print("status:", st.text() if st else f"none ({b.unit_state()})")
        rp = snap.replay
        print("next reset:", predict(rp, snap.images, snap.handoff.st_requested, b.usb_present(),
                                     snap.handoff.failed_starts, snap.handoff.healthy_trial_loc).text())
    elif a.command == "switch":
        if not a.hex or not a.layout:
            ap.error("switch needs HEX and --layout")
        bad = b.switch_to(a.hex, a.layout)
        print("switch OK" if not bad else "switch problems:\n  " + "\n  ".join(bad))
        return 1 if bad else 0
    elif a.command == "recover":
        b.recover()
        print("unit back on", fwu.version_text(b.release_version))
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
