"""Shimmer3R firmware update over USB (DEV-699): client, release files and test images.

The update commands are dock component 0x0C on the USB-C CDC port
(docs/SHIMMER3R_FIRMWARE_UPDATE.md section 7). Two flash layouts answer the
same commands, and this module drives either:

  layout 1  A/B slots: the firmware runs in place from slot A (0x08008000) or
            slot B (0x08200000). The release's combined hex holds a build for
            each; the host sends the build for the slot the unit is NOT running
            from, which the capability reply names (byte 10).
  layout 2  copy-install: the firmware always runs at 0x08008000. The host sends
            that image; the unit stores it in a holding area and the boot stage
            copies it in. The first Start after a flash from outside answers
            BUSY while the firmware backs itself up.

Everything else - the header, the commands, the status reply, the result
codes, the host's sequence - is the same for both, so one test drives both and
asserts only where they differ.

Four parts:
  - DockSerial and FwuLink: the dock protocol frames on the unit's COM port, and
    the update commands over them. The SETs answer with the status reply, not a
    bare ACK, and a 344 KB image is about 3,000 blocks, so this has its own frame
    exchange rather than ShimmerUart.send_uart(), which waits 0.1 s per command.
  - Image / release_image(): reading the image a host sends out of a release
    hex, and the header and CRC rule (section 3).
  - Test images: valid images that fail in a chosen way at a chosen point - a
    corrupt CRC, a wrong product or link address, another version, or code that
    hangs or resets itself at start-up - made from a real build by patching its
    header and restamping the CRC. No special firmware build is needed for them.
  - SWD helpers: reading the update records and erasing them through an ST-Link
    (STM32_Programmer_CLI), without stopping the unit.

Standard library and pyserial. pyserial is imported only when a port is opened,
so the image and test-image code runs without it.
"""

from __future__ import annotations

import re
import struct
import subprocess
import time
import zlib
from dataclasses import dataclass
from pathlib import Path

from Shimmer_common import shimmer_crc

# --- protocol constants (shimmer_fwu_session.h, SHIMMER3R_FIRMWARE_UPDATE.md §7) --

COMP_FW_UPDATE = 0x0C
PROP_CAPABILITY, PROP_START, PROP_DATA, PROP_END, PROP_ABORT, PROP_STATUS = 0x00, 0x01, 0x02, 0x03, 0x04, 0x06

PROTOCOL_VERSION = 1
LAYOUT_AB = 1
LAYOUT_COPY_INSTALL = 2
LAYOUT_NAMES = {LAYOUT_AB: "A/B slots", LAYOUT_COPY_INSTALL: "copy-install"}

FLAG_ALLOW_OLDER = 0x01

RESULTS = {
    0: "ok", 1: "busy", 2: "refused while logging or streaming", 3: "another link has a session",
    4: "too large", 5: "older than the running firmware", 6: "battery below the limit",
    7: "running firmware is on trial", 8: "bad offset", 9: "bad length", 10: "repeated block differs",
    11: "flash error", 12: "no session", 13: "bad image", 14: "records full", 15: "below the floor",
}
OK, BUSY, REFUSED_SENSING, OTHER_LINK, TOO_LARGE, OLDER, BATTERY, ON_TRIAL = range(8)
BAD_OFFSET, BAD_LENGTH, MISMATCH, FLASH_ERROR, NO_SESSION, BAD_IMAGE, RECORDS_FULL, BELOW_FLOOR = range(8, 16)

SESSION_NAMES = {0: "idle", 1: "making the backup copy", 2: "receiving", 3: "install recorded"}
SESSION_IDLE, SESSION_BACKUP, SESSION_RECEIVING, SESSION_VERIFIED = 0, 1, 2, 3
LAST_NAMES = {0: "none", 1: "succeeded", 2: "failed and rolled back", 3: "refused or abandoned"}
LAST_NONE, LAST_OK, LAST_ROLLED_BACK, LAST_ABANDONED = 0, 1, 2, 3
RUNNING_NAMES = {0: "confirmed", 1: "on trial", 2: "unknown"}
RUNNING_CONFIRMED, RUNNING_TRIAL, RUNNING_UNKNOWN = 0, 1, 2

# The floor, as shimmer_fwu_session.h has it today (a placeholder until the first
# boot-stage release). A test reads the real one off a refusal, not from here.
FLOOR = (1, 1, 28)

# --- flash layout (shimmer_fwu_layout.h, both layouts) ---------------------------

BOOT_ADDR = 0x08000000
BOOT_MARKER_ADDR = 0x08000040          # "BOOT" then the boot stage version
BOOT_MARKER = 0x544F4F42
SLOT_A_ADDR = APP_ADDR = 0x08008000
SLOT_B_ADDR = 0x08200000
STATUS_PAGES = (0x083F4000, 0x083F6000)
PAGE_SIZE = 0x2000
INFOMEM_ADDR = 0x083F8000

HEADER_OFFSET = 0x400
HEADER_SIZE = 32
HEADER_MAGIC = 0x46523353              # "S3RF"
PRODUCT_SHIMMER3R = 1
HEADER_FMT = "<IHHHBBIII8s"            # magic, hdr ver, product, major, minor, patch, length, crc, link, reserved
WRITE_UNIT = 16                        # flash is written 16 bytes at a time

# The reset handler of a "hangs at start-up" image: b . (a branch to itself)
STUB_HANG = struct.pack("<H", 0xE7FE) * 8
# ...and of a "resets itself at start-up" image: write SYSRESETREQ to AIRCR.
#   +0  4801  ldr r0, [pc, #4]   ; Align(+4, 4) + 4 = +8
#   +2  4902  ldr r1, [pc, #8]   ; Align(+6, 4) + 8 = +12
#   +4  6001  str r1, [r0]
#   +6  e7fe  b .
#   +8  0xE000ED0C  (SCB->AIRCR)
#   +12 0x05FA0004  (VECTKEY | SYSRESETREQ)
STUB_RESET = struct.pack("<HHHHII", 0x4801, 0x4902, 0x6001, 0xE7FE, 0xE000ED0C, 0x05FA0004)


class FwuError(Exception):
    """A command the unit refused, or a reply that is not what the protocol says."""

    def __init__(self, msg: str, status: "Status | None" = None):
        super().__init__(msg)
        self.status = status


# --- replies -------------------------------------------------------------------

@dataclass(frozen=True)
class Capability:
    protocol: int
    layout: int
    boot_version: int
    max_image: int
    max_block: int
    running_slot: int       # A/B: 1 = A, 2 = B. Copy-install: 0.

    @classmethod
    def parse(cls, b: bytes) -> "Capability":
        if len(b) != 12:
            raise FwuError(f"capability reply is {len(b)} bytes, expected 12: {b.hex()}")
        proto, layout, boot, max_image, max_block, slot = struct.unpack("<BBHIHB", b[:11])
        return cls(proto, layout, boot, max_image, max_block, slot)

    @property
    def layout_name(self) -> str:
        return LAYOUT_NAMES.get(self.layout, f"layout {self.layout}")

    @property
    def target_addr(self) -> int:
        """Where the image the unit wants next runs: the other slot, or the app slot."""
        if self.layout == LAYOUT_COPY_INSTALL:
            return APP_ADDR
        if self.layout == LAYOUT_AB:
            if self.running_slot == 1:
                return SLOT_B_ADDR
            if self.running_slot == 2:
                return SLOT_A_ADDR
            raise FwuError(f"A/B unit names running slot {self.running_slot}")
        raise FwuError(f"unknown layout {self.layout}")

    def text(self) -> str:
        slot = f", running slot {'AB'[self.running_slot - 1]}" if self.layout == LAYOUT_AB and self.running_slot in (1, 2) else ""
        return (f"protocol {self.protocol}, {self.layout_name}, boot stage v{self.boot_version}, "
                f"largest image {self.max_image} B, largest block {self.max_block} B{slot}")


@dataclass(frozen=True)
class Status:
    session: int
    result: int
    next_offset: int
    last_update: int
    running: int
    version: tuple[int, int, int]

    @classmethod
    def parse(cls, b: bytes) -> "Status":
        if len(b) != 12:
            raise FwuError(f"status reply is {len(b)} bytes, expected 12: {b.hex()}")
        session, result, offset, last, running, major, minor, patch = struct.unpack("<BBIBBHBB", b)
        return cls(session, result, offset, last, running, (major, minor, patch))

    @property
    def ok(self) -> bool:
        return self.result == OK

    def text(self) -> str:
        return (f"session {SESSION_NAMES.get(self.session, self.session)}, "
                f"last command {RESULTS.get(self.result, self.result)}, next offset {self.next_offset}, "
                f"last update {LAST_NAMES.get(self.last_update, self.last_update)}, "
                f"running {RUNNING_NAMES.get(self.running, self.running)} v{version_text(self.version)}")


def version_text(v: tuple[int, int, int]) -> str:
    return f"{v[0]}.{v[1]:02d}.{v[2]:03d}"


def parse_version(text: str) -> tuple[int, int, int]:
    m = re.fullmatch(r"[vV]?(\d+)\.(\d+)\.(\d+)", text.strip())
    if not m:
        raise ValueError(f"not a version: {text!r} (want 1.01.031)")
    return int(m[1]), int(m[2]), int(m[3])


# --- the dock protocol on the COM port ------------------------------------------
# docs/SHIMMER3_DOCK_PROTOCOL.md: [$] [cmd] [len] [component] [property] [data] [crc lo] [crc hi]

START = 0x24
CMD_SET, CMD_RSP, CMD_GET = 0x01, 0x02, 0x03
ACK, BAD_CMD, BAD_ARG, BAD_CRC = 0xFF, 0xFC, 0xFD, 0xFE
CODE_NAMES = {CMD_RSP: "RSP", ACK: "ACK", BAD_CMD: "BAD_CMD", BAD_ARG: "BAD_ARG", BAD_CRC: "BAD_CRC"}


class DockError(Exception):
    """A frame that is cut short, fails its CRC or is not a frame at all."""


def crc16(buf: bytes) -> int:
    return shimmer_crc.calc_crc(len(buf), list(buf))


def frame(cmd: int, comp: int, prop: int, data: bytes = b"") -> bytes:
    body = bytes([START, cmd, 2 + len(data), comp, prop]) + bytes(data)
    return body + struct.pack("<H", crc16(body))


@dataclass
class Reply:
    """One frame from the unit: a response with its component, property and
    value, or a bare ACK or error code."""
    code: int
    comp: int = 0
    prop: int = 0
    data: bytes = b""

    @property
    def name(self) -> str:
        return CODE_NAMES.get(self.code, f"{self.code:#04x}")


def parse_reply(read) -> Reply | None:
    """Read one frame with `read(n)` (returns up to n bytes). None if nothing
    starts arriving; DockError if a frame starts and then goes wrong."""
    first = read(1)
    if not first:
        return None

    def exact(n):
        b = read(n)
        if len(b) != n:
            raise DockError(f"timed out: wanted {n} bytes, got {len(b)} ({b.hex()})")
        return b

    head = first + exact(1)
    if head[0] != START:
        raise DockError(f"expected '$', got {head.hex()}")
    code = head[1]
    if code in (ACK, BAD_CMD, BAD_ARG, BAD_CRC):
        if struct.unpack("<H", exact(2))[0] != crc16(head):
            raise DockError("CRC mismatch on ACK/NACK")
        return Reply(code)
    if code != CMD_RSP:
        raise DockError(f"unexpected response code {code:#x}")
    n = exact(1)[0]
    rest = exact(n + 2)
    body, crc = head + bytes([n]) + rest[:n], rest[n:]
    if struct.unpack("<H", crc)[0] != crc16(body):
        raise DockError("CRC mismatch on response")
    if n < 2:
        raise DockError(f"response LEN {n} leaves no component and property")
    return Reply(code, rest[0], rest[1], bytes(rest[2:n]))


class DockSerial:
    """The unit's dock protocol on its USB-C COM port: one frame out, one back."""

    def __init__(self, port: str, timeout_s: float = 2.0):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=timeout_s)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def request(self, cmd: int, comp: int, prop: int, data: bytes = b"") -> Reply:
        self.ser.reset_input_buffer()
        # One write per frame: the firmware's parser resets after a 100 ms gap.
        self.ser.write(frame(cmd, comp, prop, data))
        r = parse_reply(self.ser.read)
        if r is None:
            raise DockError(f"no reply to comp {comp:#x} prop {prop:#x}")
        return r


def port_present(port: str) -> bool:
    """Whether this COM port is listed now. Windows keeps a unit's COM number
    across a reset, so the port name is enough to find it again."""
    from serial.tools import list_ports
    return any(p.device.upper() == port.upper() for p in list_ports.comports())


def wait_port(port: str, present: bool, timeout_s: float) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if port_present(port) == present:
            return True
        time.sleep(0.5)
    return False


# --- the commands --------------------------------------------------------------

class FwuLink:
    """The update commands over a DockSerial, or anything with its request()."""

    def __init__(self, docklink):
        self.d = docklink

    def _get(self, prop: int) -> bytes | None:
        r = self.d.request(CMD_GET, COMP_FW_UPDATE, prop)
        if r.code == BAD_CMD:
            return None
        if r.code != CMD_RSP or (r.comp, r.prop) != (COMP_FW_UPDATE, prop):
            raise FwuError(f"GET {prop:#x}: unexpected reply {r.name} {r.comp:#x}/{r.prop:#x} {r.data.hex()}")
        return r.data

    def _set(self, prop: int, data: bytes = b"") -> Status:
        r = self.d.request(CMD_SET, COMP_FW_UPDATE, prop, data)
        if r.code != CMD_RSP or (r.comp, r.prop) != (COMP_FW_UPDATE, prop):
            raise FwuError(f"SET {prop:#x}: unexpected reply {r.name} {r.comp:#x}/{r.prop:#x} {r.data.hex()}")
        return Status.parse(r.data)

    def capability(self) -> Capability | None:
        """None when the unit answers BAD_CMD: firmware from before the boot stage."""
        b = self._get(PROP_CAPABILITY)
        return None if b is None else Capability.parse(b)

    def status(self) -> Status:
        b = self._get(PROP_STATUS)
        if b is None:
            raise FwuError("status answered BAD_CMD: no boot stage, or not over USB")
        return Status.parse(b)

    def start_raw(self, length: int, version: tuple[int, int, int], crc: int, flags: int = 0) -> Status:
        return self._set(PROP_START, struct.pack("<IHBBIB", length, version[0], version[1], version[2], crc, flags))

    def start(self, image: "Image", allow_older: bool = False) -> Status:
        return self.start_raw(image.length, image.version, image.crc, FLAG_ALLOW_OLDER if allow_older else 0)

    def data(self, offset: int, chunk: bytes) -> Status:
        return self._set(PROP_DATA, struct.pack("<I", offset) + chunk)

    def end(self) -> Status:
        return self._set(PROP_END)

    def abort(self) -> Status:
        return self._set(PROP_ABORT)


# --- images --------------------------------------------------------------------

def read_hex(path: Path | str) -> dict[int, int]:
    """Intel HEX -> {address: byte}. Types 00, 01, 02, 04 and the start records."""
    out: dict[int, int] = {}
    base = 0
    for n, line in enumerate(Path(path).read_text(encoding="ascii").splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if line[0] != ":":
            raise ValueError(f"{path}:{n}: not an Intel HEX record")
        raw = bytes.fromhex(line[1:])
        if (sum(raw) & 0xFF) != 0:
            raise ValueError(f"{path}:{n}: checksum")
        count, addr, rtype, payload = raw[0], (raw[1] << 8) | raw[2], raw[3], raw[4:4 + raw[0]]
        if rtype == 0x00:
            for i, b in enumerate(payload):
                out[base + addr + i] = b
        elif rtype == 0x01:
            break
        elif rtype == 0x02:
            base = int.from_bytes(payload, "big") << 4
        elif rtype == 0x04:
            base = int.from_bytes(payload, "big") << 16
    return out


def write_hex(path: Path | str, blocks: list[tuple[int, bytes]]) -> Path:
    """Write (address, bytes) blocks as Intel HEX, 16 bytes a record."""
    lines = []

    def rec(addr16: int, rtype: int, payload: bytes) -> None:
        body = bytes([len(payload), addr16 >> 8, addr16 & 0xFF, rtype]) + payload
        lines.append(":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper())

    for start, data in blocks:
        upper = None
        for off in range(0, len(data), 16):
            a = start + off
            if a >> 16 != upper:
                upper = a >> 16
                rec(0, 0x04, struct.pack(">H", upper))
            rec(a & 0xFFFF, 0x00, data[off:off + 16])
    rec(0, 0x01, b"")
    path = Path(path)
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return path


def image_crc(data: bytes) -> int:
    """Section 3: CRC-32 (zlib) over the image, the header's CRC field counted as FF."""
    buf = bytearray(data)
    buf[HEADER_OFFSET + 16:HEADER_OFFSET + 20] = b"\xff\xff\xff\xff"
    return zlib.crc32(bytes(buf)) & 0xFFFFFFFF


@dataclass(frozen=True)
class Image:
    """One firmware image as a host sends it: the bytes from its vector table on."""
    data: bytes
    note: str = ""

    def _hdr(self):
        return struct.unpack_from(HEADER_FMT, self.data, HEADER_OFFSET)

    @property
    def magic(self) -> int:
        return self._hdr()[0]

    @property
    def product(self) -> int:
        return self._hdr()[2]

    @property
    def version(self) -> tuple[int, int, int]:
        h = self._hdr()
        return h[3], h[4], h[5]

    @property
    def length(self) -> int:
        """The length the header gives (what Start declares). Normally len(data)."""
        return self._hdr()[6]

    @property
    def crc(self) -> int:
        return self._hdr()[7]

    @property
    def link(self) -> int:
        return self._hdr()[8]

    @property
    def crc_ok(self) -> bool:
        return image_crc(self.data) == self.crc

    def describe(self) -> str:
        extra = f" [{self.note}]" if self.note else ""
        return (f"v{version_text(self.version)} for {self.link:#010x}, {len(self.data)} B, "
                f"CRC {self.crc:#010x}{'' if self.crc_ok else ' (wrong)'}{extra}")

    def blocks(self, size: int, start: int = 0):
        if size % WRITE_UNIT or size <= 0:
            raise ValueError(f"block size {size} is not a positive multiple of {WRITE_UNIT}")
        for off in range(start, len(self.data), size):
            yield off, self.data[off:off + size]

    def to_hex(self, path: Path | str) -> Path:
        return write_hex(path, [(self.link, self.data)])


def image_at(memory: dict[int, int], addr: int) -> Image:
    """The image whose vector table is at addr, its length taken from its own header."""
    hdr = bytes(memory.get(addr + HEADER_OFFSET + i, 0xFF) for i in range(HEADER_SIZE))
    magic, _, _, _, _, _, length, _, link, _ = struct.unpack(HEADER_FMT, hdr)
    if magic != HEADER_MAGIC:
        raise FwuError(f"no image header at {addr + HEADER_OFFSET:#010x} (magic {magic:#010x}): "
                       "a release from before the boot stage, or the wrong file")
    if link != addr:
        raise FwuError(f"the image at {addr:#010x} says it is linked for {link:#010x}")
    if length % WRITE_UNIT or length < HEADER_OFFSET + HEADER_SIZE:
        raise FwuError(f"the image at {addr:#010x} gives length {length}")
    data = bytes(memory.get(addr + i, 0xFF) for i in range(length))
    return Image(data)


def release_image(hex_path: Path | str, cap: Capability) -> Image:
    """The image to send to a unit with this capability, out of a release file.

    Takes either release file: the combined hex, or copy-install's _update.hex.
    A/B: the build for the slot the unit is not running from."""
    img = image_at(read_hex(hex_path), cap.target_addr)
    if not img.crc_ok:
        raise FwuError(f"{hex_path}: the image at {cap.target_addr:#010x} fails its own CRC - not stamped?")
    return img


def file_kind(hex_path: Path | str) -> dict:
    """What a host checks before flashing a file through ST's DFU or the dock (§7.4)."""
    mem = read_hex(hex_path)
    word = lambda a: int.from_bytes(bytes(mem.get(a + i, 0xFF) for i in range(4)), "little")
    return {
        "boot_stage": word(BOOT_MARKER_ADDR) == BOOT_MARKER,
        "slot_a_image": word(SLOT_A_ADDR + HEADER_OFFSET) == HEADER_MAGIC,
        "slot_b_image": word(SLOT_B_ADDR + HEADER_OFFSET) == HEADER_MAGIC,
        "lowest": min(mem) if mem else None,
        "highest": max(mem) if mem else None,
    }


# --- test images: valid images that fail in a chosen way -------------------------

def _restamp(buf: bytearray) -> bytes:
    struct.pack_into("<I", buf, HEADER_OFFSET + 16, image_crc(bytes(buf)))
    return bytes(buf)


def _set_field(img: Image, offset: int, fmt: str, value) -> bytearray:
    buf = bytearray(img.data)
    struct.pack_into(fmt, buf, HEADER_OFFSET + offset, value)
    return buf


def with_version(img: Image, version: tuple[int, int, int]) -> Image:
    """The same code under another version in its header, CRC restamped.

    The status reply reports the running image's header version, so a test can
    see which of two otherwise identical images runs. The dock's VER property
    reports the version compiled in, which does not change."""
    buf = bytearray(img.data)
    struct.pack_into("<HBB", buf, HEADER_OFFSET + 8, *version)
    return Image(_restamp(buf), f"version patched to {version_text(version)}")


def bumped(img: Image, by: int = 1) -> Image:
    """A newer version than img: the patch number moved on by `by` (wraps into minor)."""
    major, minor, patch = img.version
    patch += by
    minor, patch = minor + patch // 256, patch % 256
    return with_version(img, (major, minor, patch))


def with_bad_crc(img: Image) -> Image:
    """One byte past the header flipped; the header's CRC left as it was."""
    buf = bytearray(img.data)
    i = HEADER_OFFSET + HEADER_SIZE + 0x40
    buf[i] ^= 0x01
    return Image(bytes(buf), "one byte flipped, CRC not restamped")


def with_product(img: Image, product: int) -> Image:
    return Image(_restamp(_set_field(img, 6, "<H", product)), f"product {product}")


def with_link(img: Image, link: int) -> Image:
    return Image(_restamp(_set_field(img, 20, "<I", link)), f"link address {link:#010x}")


def with_magic(img: Image, magic: int) -> Image:
    return Image(_restamp(_set_field(img, 0, "<I", magic)), f"magic {magic:#010x}")


def with_stub(img: Image, stub: bytes, note: str) -> Image:
    """The image with `stub` appended and its reset vector pointed at it.

    The boot stage accepts it - header, CRC, stack pointer and a reset vector
    inside the image all check out - and starts it; the stub then hangs or
    resets the chip before the firmware runs a line. Length and CRC restamped."""
    if len(stub) % WRITE_UNIT:
        raise ValueError("stub must be a multiple of 16 bytes")
    at = img.link + len(img.data)
    buf = bytearray(img.data + stub)
    struct.pack_into("<I", buf, 4, at | 1)                    # reset vector, Thumb
    struct.pack_into("<I", buf, HEADER_OFFSET + 12, len(buf))  # length
    return Image(_restamp(buf), note)


def hangs_at_start(img: Image) -> Image:
    return with_stub(img, STUB_HANG, "hangs at its reset handler")


def resets_at_start(img: Image) -> Image:
    return with_stub(img, STUB_RESET, "resets itself at its reset handler")


TEST_IMAGES = {
    "good": lambda i: i,
    "newer": bumped,
    "bad-crc": with_bad_crc,
    "wrong-product": lambda i: with_product(i, 0x7777),
    "wrong-link": lambda i: with_link(i, i.link + 0x1000),
    "bad-magic": lambda i: with_magic(i, 0x12345678),
    "hang": lambda i: hangs_at_start(bumped(i)),
    "self-reset": lambda i: resets_at_start(bumped(i)),
}


# --- sending an image ----------------------------------------------------------

@dataclass
class SendReport:
    image: Image
    start_status: Status | None = None
    end_status: Status | None = None
    busy_s: float = 0.0          # copy-install: how long Start answered BUSY (the backup copy)
    transfer_s: float = 0.0
    bytes_sent: int = 0
    blocks: int = 0
    stopped_at: int | None = None

    @property
    def rate_bps(self) -> float:
        return self.bytes_sent / self.transfer_s if self.transfer_s else 0.0


def start_session(fl: FwuLink, img: Image, allow_older: bool = False, busy_timeout_s: float = 180.0,
                  report: SendReport | None = None) -> Status:
    """Start, again and again while the unit answers BUSY (copy-install's backup copy)."""
    t0 = time.monotonic()
    while True:
        st = fl.start(img, allow_older)
        if st.result != BUSY:
            break
        if time.monotonic() - t0 > busy_timeout_s:
            raise FwuError(f"Start still BUSY after {busy_timeout_s:.0f} s", st)
        time.sleep(1.0)
    if report is not None:
        report.busy_s = time.monotonic() - t0 if st.ok else report.busy_s
        report.start_status = st
    return st


def send_image(fl: FwuLink, img: Image, block: int, allow_older: bool = False, stop_after: int | None = None,
               resume: bool = False, end: bool = True, progress=None) -> SendReport:
    """Start (unless resuming), send every block from the unit's next offset, then End.

    Raises FwuError on any refusal, with the status attached. stop_after leaves
    the session open once at least that many bytes of the image are in flash,
    for the tests that cut the link or the power mid-download."""
    rep = SendReport(img)
    if resume:
        st = fl.status()
        if st.session != SESSION_RECEIVING:
            raise FwuError(f"nothing to resume: {st.text()}", st)
    else:
        st = start_session(fl, img, allow_older, report=rep)
        if not st.ok:
            raise FwuError(f"Start refused: {st.text()}", st)
    offset = st.next_offset
    t0 = time.monotonic()
    while offset < len(img.data):
        chunk = img.data[offset:offset + block]
        st = fl.data(offset, chunk)
        if not st.ok:
            raise FwuError(f"Data at {offset} refused: {st.text()}", st)
        rep.bytes_sent += len(chunk)
        rep.blocks += 1
        offset = st.next_offset
        if progress:
            progress(offset, len(img.data))
        if stop_after is not None and offset >= stop_after:
            rep.stopped_at = offset
            rep.transfer_s = time.monotonic() - t0
            return rep
    rep.transfer_s = time.monotonic() - t0
    if end:
        st = fl.end()
        rep.end_status = st
        if not st.ok:
            raise FwuError(f"End refused: {st.text()}", st)
    return rep


# --- after End: waiting for the unit to come back --------------------------------

@dataclass
class Outcome:
    status: Status
    offline_s: float           # from End to the CDC port back
    settle_s: float            # from End to the final state
    states: list               # (seconds after End, Status.text()) at each poll that changed

    @property
    def confirmed(self) -> bool:
        return self.status.running == RUNNING_CONFIRMED and self.status.session == SESSION_IDLE


def wait_outcome(port: str, end_time: float, want_version: tuple[int, int, int] | None = None,
                 timeout_s: float = 300.0, gone_timeout_s: float = 20.0, open_dock=DockSerial) -> Outcome:
    """Wait through the reset after End until the unit settles: a confirmed
    firmware that is either the new one (want_version) or not.

    The unit's COM port drops about 2 s after End; the boot stage installs or
    switches; the new firmware comes up on trial and confirms after 10 s of its
    main loop. A rollback takes a watchdog period per failed start (65 s with
    the boot stage's first timeout) before the old firmware comes back. Close
    the port before calling: this opens it afresh at each poll."""
    wait_port(port, False, gone_timeout_s)  # a reset quick enough to miss: the polling below still tells
    states, last = [], None
    back = None
    while True:
        left = end_time + timeout_s - time.monotonic()
        if left <= 0:
            raise FwuError(f"no settled answer {timeout_s:.0f} s after End; last: {last}")
        if not wait_port(port, True, min(left, 30.0)):
            continue
        if back is None:
            back = time.monotonic() - end_time
        try:
            with open_dock(port) as d:
                st = FwuLink(d).status()
        except (DockError, OSError):
            time.sleep(1.0)
            continue
        if st.text() != last:
            last = st.text()
            states.append((round(time.monotonic() - end_time, 1), last))
        settled = st.running == RUNNING_CONFIRMED and st.session == SESSION_IDLE
        if settled and (want_version is None or st.version == want_version or st.last_update != LAST_OK):
            return Outcome(st, back, time.monotonic() - end_time, states)
        time.sleep(2.0)


# --- SWD helpers: reading flash and erasing the update state ----------------------

def run_cli(cli: Path, args: list[str], timeout_s: float = 60) -> str:
    """Run STM32_Programmer_CLI and return its output. Its exit status is not
    reliable across versions, so its own error text decides."""
    r = subprocess.run([str(cli), *args], capture_output=True, text=True,
                       encoding="utf-8", errors="replace", timeout=timeout_s)
    out = r.stdout + r.stderr
    if r.returncode != 0 or "Error" in out:
        tail = "\n".join(out.strip().splitlines()[-15:])
        raise FwuError(f"STM32_Programmer_CLI {' '.join(args)} failed:\n{tail}")
    return out


def swd_conn(stlink_serial: str | None) -> list[str]:
    conn = ["-c", "port=SWD", "mode=HOTPLUG"]
    if stlink_serial:
        conn.append(f"sn={stlink_serial}")
    return conn


def swd_read(cli: Path, addr: int, length: int, stlink_serial: str | None = None) -> bytes:
    """Read flash through the ST-Link without stopping or resetting the unit."""
    out = run_cli(cli, [*swd_conn(stlink_serial), "-r32", f"{addr:#010x}", str(length)])
    words = []
    for line in out.splitlines():
        m = re.match(r"\s*0x([0-9A-Fa-f]{8})\s*:\s*((?:[0-9A-Fa-f]{8}\s*)+)$", line)
        if m:
            words += [int(w, 16) for w in m[2].split()]
    data = b"".join(struct.pack("<I", w) for w in words)[:length]
    if len(data) != length:
        raise FwuError(f"read {len(data)} of {length} bytes at {addr:#010x}")
    return data


def dump_update_state(cli: Path, out_dir: Path, stlink_serial: str | None = None, tag: str = "") -> list[Path]:
    """Save both status pages, raw, for the record of a failing test."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for n, addr in enumerate(STATUS_PAGES, 1):
        p = out_dir / f"status_page{n}{('_' + tag) if tag else ''}.bin"
        p.write_bytes(swd_read(cli, addr, PAGE_SIZE, stlink_serial))
        paths.append(p)
    return paths


def page_number(addr: int) -> int:
    """STM32_Programmer_CLI's sector number for an 8 KB page: bank 1 is 0-255,
    bank 2 256-511. Checked by erase_update_state, which reads the pages back."""
    return (addr - 0x08000000) // PAGE_SIZE


def erase_update_state(cli: Path, stlink_serial: str | None = None) -> None:
    """Erase both status pages, leaving every image and infomem alone, then read
    them back: a unit with an image and no records - as from the factory."""
    pages = [str(page_number(a)) for a in STATUS_PAGES]
    run_cli(cli, [*swd_conn(stlink_serial), "-e", *pages])
    for addr in STATUS_PAGES:
        head = swd_read(cli, addr, 64, stlink_serial)
        if head != b"\xff" * 64:
            raise FwuError(f"status page at {addr:#010x} not blank after erasing sector "
                           f"{page_number(addr)}: check the CLI's sector numbering")
