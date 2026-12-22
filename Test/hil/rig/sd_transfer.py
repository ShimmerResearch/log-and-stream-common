"""SD file transfer over Bluetooth, Shimmer3R only: the directory listing.

docs/SHIMMER3R_SD_FILE_TRANSFER.md. A listing is the lightest command that
puts the card under the transfer's hold: the access check takes the hold, and
the Bluetooth disconnect gives it back (§2.1). The rig uses it to make a
transfer happen before something else uses the card. Reading files is the
on-device script's (Extras/python_scripts/Bluetooth commands/test_sd_transfer.py).

The reply is read with link CRC off, as a BtLink starts.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

from .bt import BtError, BtLink

SD_LIST_DIR, SD_LIST_DIR_RSP = 0xCC, 0xC1
LIST_MAX_ENTRIES = 16               # SD_FT_LIST_MAX_ENTRIES (§6)
MAX_PATH_LEN = 96                   # SD_FT_MAX_PATH_LEN (§6)
ATTR_DIR = 0x01                     # SD_FT_ATTR_DIR
FLAG_HAS_MORE = 0x01
STATUS_OK = 0x00
# The access check's own refusals (§2). Any other non-zero status is FatFs's FRESULT.
STATUS_NAMES = {0xF0: "SD unavailable", 0xF1: "busy", 0xF2: "bad arguments"}
# A card found off is brought up before the reply (§2.1): a few hundred
# milliseconds, longer while a large card mounts.
REPLY_TIMEOUT_S = 8.0

_HEAD = struct.Struct("<BHHBB")     # status, startIdx, entriesLen, nEntries, flags (Appendix A)
_ENTRY = struct.Struct("<BIHHB")    # attr, fsize, fdate, ftime, nameLen; then the name


@dataclass
class Entry:
    name: str
    size: int
    is_dir: bool


@dataclass
class Listing:
    status: int
    entries: list[Entry] = field(default_factory=list)
    has_more: bool = False

    @property
    def ok(self) -> bool:
        return self.status == STATUS_OK

    def status_text(self) -> str:
        name = STATUS_NAMES.get(self.status) or ("OK" if self.ok else "FatFs FRESULT")
        return f"{self.status:#04x} ({name})"


def parse_entries(body: bytes, count: int) -> list[Entry]:
    """The entries of a SD_LIST_DIR_RESPONSE, which must fill `body` exactly."""
    out, at = [], 0
    for _ in range(count):
        if at + _ENTRY.size > len(body):
            raise BtError(f"listing entry {len(out)} runs past the {len(body)} bytes the reply declared")
        attr, size, _date, _time, name_len = _ENTRY.unpack_from(body, at)
        at += _ENTRY.size
        if at + name_len > len(body):
            raise BtError(f"listing entry {len(out)}'s name runs past the {len(body)} bytes the reply declared")
        out.append(Entry(body[at:at + name_len].decode("latin-1"), size, bool(attr & ATTR_DIR)))
        at += name_len
    if at != len(body):
        raise BtError(f"listing declared {len(body)} bytes of entries, {count} entries used {at}")
    return out


def list_dir(link: BtLink, path: str = "data", start: int = 0, max_entries: int = LIST_MAX_ENTRIES,
             timeout_s: float = REPLY_TIMEOUT_S) -> Listing:
    """SD_LIST_DIR_COMMAND for `path`, from entry `start`: one reply of at most
    `max_entries` entries. A refused listing comes back as a Listing whose
    status says why, not as an error."""
    p = path.encode("ascii")
    if not 0 < len(p) <= MAX_PATH_LEN:
        raise ValueError(f"path of {len(p)} bytes: 1 to {MAX_PATH_LEN}")
    if link.crc_mode:
        raise ValueError("list_dir reads the reply with link CRC off")
    old = link.ser.timeout
    link.ser.timeout = timeout_s
    try:
        link.command(SD_LIST_DIR, struct.pack("<HBB", start, max_entries, len(p)) + p, rsp=SD_LIST_DIR_RSP)
        status, _start, n_bytes, count, flags = _HEAD.unpack(link._read(_HEAD.size))
        body = link._read(n_bytes) if n_bytes else b""
    finally:
        link.ser.timeout = old
    return Listing(status, parse_entries(body, count), bool(flags & FLAG_HAS_MORE))
