"""Flash a Shimmer3R (STM32U5A5) in a dock slot through ST's ROM UART bootloader.

The route Consensys takes for a Shimmer3R in any dock (AbstractDock picks
BootStm32 for HW_ID SHIMMER_3R; ConsensysApi .../bsl/bootstm32/). It needs no
working firmware, no USB-C cable and no ST-Link: the ROM bootloader answers
however broken the application is. A unit left with a half-written image,
which no longer boots and so cannot be sent to DFU, flashes this way.

Physical layer: the dock's bootloader channel at 8E1 (single dock: FT2232
channel A; Base6: FT4232 channel C, with the slot selected and its BSL lines
unmasked). The baud rate is free, since the bootloader measures it from the
0x7F sync byte; 115200 is what has been checked on the bench. Consensys uses
460800.

  RTS  drives BOOT0: RTS False = BOOT0 high (bootloader), True = low (application)
  DTR  drives NRST:  DTR True  = reset held, False = released

The levels are for production boards, whose option bytes hold nBOOT0 = 0. The
early prototypes SR48-6-0, SR48-7-2 and SR47-7-2 hold nBOOT0 = 1 and need RTS
the other way round (Consensys's BootSerialPort.NBOOT0).

Protocol: ST AN3155 (USART protocol used in the STM32 bootloader). Each command
is the command byte and its complement, answered ACK 0x79 or NACK 0x1F;
addresses go big-endian with an XOR checksum. The STM32U5's bootloader is
protocol v3.1, product ID 0x481 (AN2606).

What program() does, as Consensys does it:
  1. read infomem out (0x083F8000, 32 KB of internal flash: the unit's
     configuration and calibration), unless the image itself writes there;
  2. mass erase;
  3. write the image in 256-byte blocks, padded with 0xFF to the 16-byte
     quad-word the STM32U5 programs in;
  4. read every block back and compare (the protocol has no CRC command);
  5. write infomem back and read it back;
  6. reset into the application through the pins.

The mass erase also clears the firmware-update records (the status pages,
SHIMMER3R_FIRMWARE_UPDATE.md), as a dock flash is meant to: the boot stage
then adopts the image as a new one from outside.

A failure leaves the unit in the bootloader with part of an image, which is
safe: the next program() starts again from the erase.

Checked on the bench, 8 Dec 2026, at 115200:
  single dock   LogAndStream v1.01.030 (338,408 bytes): erased, written and
                read back in 183 s, 3 min 9 s with the version check
  Base6 slot 6  LogAndStream v1.01.026 (344,508 bytes): 176 s, 3 min 12 s
                with the slot select and the version check
The Base6's channel C drives a Shimmer3R's BOOT0 and NRST with the same
levels as the single dock's channel A.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import serial

from . import dock

ACK, NACK, SYNC = 0x79, 0x1F, 0x7F
GET, GET_ID, READ_MEMORY, GO, WRITE_MEMORY, ERASE, EXTENDED_ERASE = \
    0x00, 0x02, 0x11, 0x21, 0x31, 0x43, 0x44
BLOCK = 256                     # most bytes one READ_MEMORY or WRITE_MEMORY moves
QUAD_WORD = 16                  # the STM32U5 programs flash 16 bytes at a time
STM32U5_PID = 0x481             # STM32U59x/5Ax (AN2606)
FLASH_START, FLASH_END = 0x08000000, 0x08400000   # 4 MB on the STM32U5A5VJ
INFOMEM_START, INFOMEM_SIZE = 0x083F8000, 0x8000  # configuration and calibration (internal flash)
APP_START = FLASH_START
ERASE_TIMEOUT_S = 60.0          # a 4 MB mass erase; Consensys allows 20 tries of its wait
BOOT_WAIT_S = 2.0               # after the reset, before the first dock command


class BslError(Exception):
    pass


def _xor(data: bytes) -> int:
    x = 0
    for b in data:
        x ^= b
    return x


def read_intel_hex(path: Path) -> list[tuple[int, bytes]]:
    """[(address, data)] from an Intel HEX image, one entry per contiguous run.

    Data records only: the start-address records (03, 05) are ignored, since
    the unit is started by a reset, which takes the vector table at
    FLASH_START."""
    mem: dict[int, int] = {}
    upper = 0
    for n, line in enumerate(Path(path).read_text(encoding="ascii").splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise BslError(f"{path}:{n}: not an Intel HEX record")
        raw = bytes.fromhex(line[1:])
        if len(raw) < 5 or len(raw) != raw[0] + 5 or sum(raw) & 0xFF:
            raise BslError(f"{path}:{n}: bad record length or checksum")
        addr, rtype, payload = int.from_bytes(raw[1:3], "big"), raw[3], raw[4:4 + raw[0]]
        if rtype == 0x00:
            for i, b in enumerate(payload):
                mem[upper + addr + i] = b
        elif rtype == 0x01:
            break
        elif rtype == 0x02:
            upper = int.from_bytes(payload, "big") << 4
        elif rtype == 0x04:
            upper = int.from_bytes(payload, "big") << 16
        elif rtype in (0x03, 0x05):
            pass
        else:
            raise BslError(f"{path}:{n}: unknown record type {rtype:#04x}")
    if not mem:
        raise BslError(f"{path}: no data records")
    segs: list[tuple[int, bytearray]] = []
    for a in sorted(mem):
        if segs and segs[-1][0] + len(segs[-1][1]) == a:
            segs[-1][1].append(mem[a])
        else:
            segs.append((a, bytearray([mem[a]])))
    return [(a, bytes(d)) for a, d in segs]


def blocks(segs: list[tuple[int, bytes]]) -> list[tuple[int, bytes]]:
    """The writes for an image: each run widened to whole quad-words (0xFF fill,
    which is what erased flash reads), runs that then touch merged, and the
    result cut into BLOCK-byte writes on BLOCK boundaries."""
    merged: list[tuple[int, bytearray]] = []
    for addr, data in sorted(segs):
        start = addr - addr % QUAD_WORD
        end = -(-(addr + len(data)) // QUAD_WORD) * QUAD_WORD
        if merged and start <= merged[-1][0] + len(merged[-1][1]):
            m_start, buf = merged[-1]
            buf.extend(b"\xff" * (end - m_start - len(buf)))
        else:
            m_start, buf = start, bytearray(b"\xff" * (end - start))
            merged.append((m_start, buf))
        buf[addr - m_start:addr - m_start + len(data)] = data
    out = []
    for start, buf in merged:
        a = start
        while a < start + len(buf):
            stop = min((a // BLOCK + 1) * BLOCK, start + len(buf))
            out.append((a, bytes(buf[a - start:stop - start])))
            a = stop
    return out


class Bsl:
    def __init__(self, port: str, baud: int = 115200, timeout_s: float = 2.0):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.bytesize = 8
        self.ser.parity = serial.PARITY_EVEN
        self.ser.stopbits = 1
        self.ser.timeout = timeout_s
        # Set before opening, so the open itself does not pulse BOOT0 or NRST.
        self.ser.rts = True
        self.ser.dtr = False
        self.ser.open()
        self.version: int | None = None
        self.commands: bytes = b""

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # --- pins (BootSerialPort.enterBslMode / exitBslMode) ---------------------

    def invoke(self):
        """Reset into the ROM bootloader and sync with it."""
        self.ser.rts = False        # BOOT0 high
        time.sleep(1.0)
        self.ser.dtr = True         # NRST low
        time.sleep(1.0)
        self.ser.dtr = False        # NRST released: the ROM bootloader starts
        time.sleep(1.0)
        self.ser.reset_input_buffer()
        self.sync()

    def exit_to_app(self):
        """Reset into the application: BOOT0 low, then an NRST pulse."""
        self.ser.rts = True
        time.sleep(0.05)
        self.ser.dtr = True
        time.sleep(0.05)
        self.ser.dtr = False
        time.sleep(0.1)

    # --- framing --------------------------------------------------------------

    def _ack(self, what: str, timeout_s: float | None = None):
        was = self.ser.timeout
        if timeout_s is not None:
            self.ser.timeout = timeout_s
        try:
            a = self.ser.read(1)
        finally:
            if timeout_s is not None:
                self.ser.timeout = was
        if not a:
            raise BslError(f"{what}: no answer")
        if a[0] == NACK:
            raise BslError(f"{what}: NACK")
        if a[0] != ACK:
            raise BslError(f"{what}: got {a[0]:#04x}, expected ACK")

    def _cmd(self, c: int):
        self.ser.write(bytes([c, c ^ 0xFF]))
        self._ack(f"command {c:#04x}")

    def _address(self, addr: int, what: str):
        a = addr.to_bytes(4, "big")
        self.ser.write(a + bytes([_xor(a)]))
        self._ack(f"{what} address {addr:#010x}")

    def _read_exact(self, n: int, what: str) -> bytes:
        r = self.ser.read(n)
        if len(r) != n:
            raise BslError(f"{what}: {len(r)} of {n} bytes")
        return r

    # --- commands -------------------------------------------------------------

    def sync(self, tries: int = 3):
        """Send 0x7F until the bootloader answers. A NACK means it already synced
        (a second 0x7F is not a command it knows), which will do as well."""
        last = b""
        for _ in range(tries):
            self.ser.write(bytes([SYNC]))
            last = self.ser.read(1)
            if last and last[0] in (ACK, NACK):
                return
        raise BslError("no answer to the bootloader sync (0x7F): the unit is not in ST's bootloader "
                       f"(last reply {last.hex() or 'none'}). Is it in the dock, and is this the "
                       "dock's bootloader channel?")

    def get(self) -> tuple[int, bytes]:
        """(bootloader protocol version, the commands it supports)."""
        self._cmd(GET)
        n = self._read_exact(1, "GET")[0]
        body = self._read_exact(n + 1, "GET")
        self._ack("GET")
        self.version, self.commands = body[0], body[1:]
        return self.version, self.commands

    def get_id(self) -> int:
        self._cmd(GET_ID)
        n = self._read_exact(1, "GET_ID")[0]
        pid = int.from_bytes(self._read_exact(n + 1, "GET_ID"), "big")
        self._ack("GET_ID")
        return pid

    def read(self, addr: int, n: int) -> bytes:
        if not 1 <= n <= BLOCK:
            raise ValueError(n)
        self._cmd(READ_MEMORY)
        self._address(addr, "READ_MEMORY")
        self.ser.write(bytes([n - 1, (n - 1) ^ 0xFF]))
        self._ack(f"READ_MEMORY length at {addr:#010x}")
        return self._read_exact(n, f"READ_MEMORY at {addr:#010x}")

    def write(self, addr: int, data: bytes):
        if not 1 <= len(data) <= BLOCK or len(data) % 4:
            raise ValueError(len(data))
        self._cmd(WRITE_MEMORY)
        self._address(addr, "WRITE_MEMORY")
        body = bytes([len(data) - 1]) + data
        self.ser.write(body + bytes([_xor(body)]))
        self._ack(f"WRITE_MEMORY at {addr:#010x}")

    def mass_erase(self):
        if EXTENDED_ERASE in self.commands or not self.commands:
            self._cmd(EXTENDED_ERASE)
            self.ser.write(b"\xff\xff\x00")
        elif ERASE in self.commands:
            self._cmd(ERASE)
            self.ser.write(b"\xff\x00")
        else:
            raise BslError(f"the bootloader offers no erase command ({self.commands.hex()})")
        self._ack("mass erase", ERASE_TIMEOUT_S)

    def go(self, addr: int = APP_START):
        self._cmd(GO)
        self._address(addr, "GO")


def _overlaps(segs, start: int, size: int) -> bool:
    return any(a < start + size and start < a + len(d) for a, d in segs)


def program(port: str, image: Path, baud: int = 115200, expect_pid: int | None = STM32U5_PID,
            log=print) -> dict:
    """Keep infomem, mass-erase, write and read back `image`, put infomem back, then reset
    into it."""
    segs = read_intel_hex(image)
    for addr, data in segs:
        if addr < FLASH_START or addr + len(data) > FLASH_END:
            raise BslError(f"{image}: data at {addr:#010x}-{addr + len(data):#010x} is outside "
                           f"internal flash ({FLASH_START:#010x}-{FLASH_END:#010x})")
    writes = blocks(segs)
    total = sum(len(d) for _, d in segs)
    t0 = time.monotonic()
    with Bsl(port, baud) as b:
        b.invoke()
        ver, _ = b.get()
        pid = b.get_id()
        if expect_pid is not None and pid != expect_pid:
            raise BslError(f"bootloader reports product ID {pid:#05x}, expected {expect_pid:#05x} "
                           "(not a Shimmer3R's STM32U5)")
        keep = None
        if not _overlaps(segs, INFOMEM_START, INFOMEM_SIZE):
            log(f"reading infomem ({INFOMEM_SIZE} bytes at {INFOMEM_START:#010x})")
            keep = b"".join(b.read(INFOMEM_START + o, BLOCK) for o in range(0, INFOMEM_SIZE, BLOCK))
            if keep == b"\xff" * INFOMEM_SIZE:
                keep = None
                log("infomem is blank: nothing to put back")
        t_keep = time.monotonic()
        log(f"ST bootloader v{ver >> 4}.{ver & 0xF}, product ID {pid:#05x}: mass erase")
        b.mass_erase()
        t_erase = time.monotonic()
        log(f"writing {total} bytes in {len(writes)} blocks")
        for addr, data in writes:
            b.write(addr, data)
        t_write = time.monotonic()
        for addr, data in writes:
            got = b.read(addr, len(data))
            if got != data:
                off = next(i for i, (x, y) in enumerate(zip(got, data)) if x != y)
                raise BslError(f"verify failed at {addr + off:#010x}: flash {got[off]:#04x}, "
                               f"image {data[off]:#04x}")
        t_verify = time.monotonic()
        if keep is not None:
            log("writing infomem back")
            for o in range(0, INFOMEM_SIZE, BLOCK):
                chunk = keep[o:o + BLOCK]
                if chunk != b"\xff" * BLOCK:
                    b.write(INFOMEM_START + o, chunk)
            for o in range(0, INFOMEM_SIZE, BLOCK):
                if b.read(INFOMEM_START + o, BLOCK) != keep[o:o + BLOCK]:
                    raise BslError(f"infomem did not read back as written at {INFOMEM_START + o:#010x}")
        t_info = time.monotonic()
        b.exit_to_app()
    return {"bytes": total, "blocks": len(writes), "bsl_version": f"{ver >> 4}.{ver & 0xF}",
            "pid": f"{pid:#05x}", "infomem_kept": keep is not None,
            "infomem_s": round((t_keep - t0) + (t_info - t_verify), 1), "erase_s": round(t_erase - t_keep, 1),
            "write_s": round(t_write - t_erase, 1), "verify_s": round(t_verify - t_write, 1),
            "seconds": round(time.monotonic() - t0, 1)}


def _confirm(uart_port: str, expect_version: str | None, log) -> dock.Version:
    time.sleep(BOOT_WAIT_S)
    with dock.open_when_ready(uart_port, attempts=30, delay_s=0.5) as d:
        v = d.version()
    if expect_version and v.text != expect_version.lstrip("vV"):
        raise BslError(f"flashed and verified, but the unit reports v{v.text}, expected v{expect_version}")
    log(f"unit now reports v{v.text}")
    return v


def single_dock_ports(ftdi_serial: str) -> tuple[str, str]:
    """(bootloader port, dock UART port) of a single dock, from its FT2232's serial
    without the channel letter: channel A is the bootloader, B the UART."""
    from .base6 import port_for
    from .config import RigError
    bsl, uart = port_for(f"{ftdi_serial}A"), port_for(f"{ftdi_serial}B")
    if not bsl or not uart:
        raise RigError(f"single dock {ftdi_serial}: channel {'A' if not bsl else 'B'} not present")
    return bsl, uart


def flash_dock(bsl_port: str, uart_port: str, image: Path, expect_version: str | None = None,
               baud: int = 115200, log=print) -> dict:
    """Flash the Shimmer3R in a single dock and confirm the version it then reports
    over the dock UART."""
    result = program(bsl_port, Path(image), baud, log=log)
    log(f"programmed and verified {result['bytes']} bytes in {result['seconds']} s "
        f"(erase {result['erase_s']} s, write {result['write_s']} s, verify {result['verify_s']} s)")
    v = _confirm(uart_port, expect_version, log)
    return {**result, "after": v.text}


def flash_base6_slot(base6, slot: int, image: Path, expect_version: str | None = None,
                     baud: int = 115200, log=print) -> dict:
    """Flash the Shimmer3R in a Base6 slot and confirm the version it then reports
    over the slot's dock UART. The slot's BSL lines are masked again whatever
    happens, so the next open of channel C cannot reset the unit."""
    base6.select(slot)
    base6.shimmer_bsl_lines(True)
    try:
        result = program(base6.bsl_port, Path(image), baud, log=log)
    finally:
        base6.shimmer_bsl_lines(False)
    log(f"slot {slot}: programmed and verified {result['bytes']} bytes in {result['seconds']} s "
        f"(erase {result['erase_s']} s, write {result['write_s']} s, verify {result['verify_s']} s)")
    v = _confirm(base6.uart_port, expect_version, log)
    return {**result, "after": v.text}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(
        prog="python -m rig.s3r_uart_bsl",
        description="Flash a Shimmer3R in a dock through ST's UART bootloader. "
                    "Close Consensys first: it holds the dock's ports.")
    where = p.add_mutually_exclusive_group(required=True)
    where.add_argument("--dock", metavar="FTDI_SERIAL",
                       help="single dock, by its FT2232 serial without the channel letter")
    where.add_argument("--base6", metavar="FTDI_SERIAL",
                       help="Base6, by its FT4232 serial without the channel letter (needs --slot)")
    p.add_argument("--slot", type=int, help="Base6 slot, 1-6")
    p.add_argument("--expect", metavar="VERSION", help="version the unit must report afterwards")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("image", type=Path, help="Intel HEX image")
    a = p.parse_args(argv)
    if a.dock:
        bsl, uart = single_dock_ports(a.dock)
        flash_dock(bsl, uart, a.image, a.expect, a.baud)
    else:
        if not a.slot:
            p.error("--base6 needs --slot")
        from .base6 import Base6
        with Base6(a.base6) as b6:
            flash_base6_slot(b6, a.slot, a.image, a.expect, a.baud)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
