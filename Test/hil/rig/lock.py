"""One test run on a bench PC at a time, whichever checkout or harness starts it.

A run switches hub ports, selects Base6 slots, flashes, holds COM ports and
uses the PC's one Bluetooth adapter. Two at once - a release run and someone's
experiment, two checkouts of this repository, or this harness and the
Verisense one in verisense-firmware - cut each other's power and fight for
ports, and both report what looks like firmware faults. Two runs here that
opened the same COM port did exactly that in November 2026, and both reports
were invalid.

So the lock belongs to the PC, not to a checkout: one file, by default
%PROGRAMDATA%\\shimmer-hil\\bench.lock ($HIL_BENCH_LOCK overrides it). The
Verisense harness takes the same file (verisense-firmware
Test/hil/rig/lock.py), so a run of either keeps the other out. Change the
file's location or format in both.

The file's first byte is the lock: an OS lock on that byte, held for the whole
run. The OS drops it when the process ends however it ends, so a crashed run
never leaves the bench locked. After it comes one line naming the holder,
which another run can read while the byte is locked, to say who is in the way.

run_rc.py takes the lock before it downloads or flashes anything, and its
pytest inherits it (inherited()): run_rc.py passes the pytest process a token
in $HIL_BENCH_LOCK_HELD, which must match the token in the holder's line.
pytest run on its own takes the lock itself. A script that drives the bench
directly (an experiment) takes it the same way:

    with BenchLock().acquire("experiment: <what>"):
        ...

held_ports() is the other half: a port of the bench's that another program
already holds (Consensys, a serial terminal, a harness that takes no lock)
makes the run refuse to start rather than produce a report of timeouts.
"""

from __future__ import annotations

import datetime as dt
import os
import secrets
import sys
import time
from pathlib import Path

LOCK_ENV = "HIL_BENCH_LOCK"        # the lock file's path, if not the default
HELD_ENV = "HIL_BENCH_LOCK_HELD"   # set by run_rc.py for its pytest: the holder's token


class BenchBusy(Exception):
    pass


def bench_lock_path() -> Path:
    """The PC's lock file: $HIL_BENCH_LOCK, else one under %PROGRAMDATA%."""
    if os.environ.get(LOCK_ENV):
        return Path(os.environ[LOCK_ENV])
    if sys.platform == "win32":
        return Path(os.environ.get("PROGRAMDATA") or r"C:\ProgramData") / "shimmer-hil" / "bench.lock"
    return Path("/tmp/shimmer-hil/bench.lock")  # pragma: no cover - the benches are Windows


def _lock_byte(f) -> None:
    f.seek(0)
    if sys.platform == "win32":
        import msvcrt
        msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
    else:
        # flock, not lockf: a POSIX record lock never conflicts with another
        # lock taken by the same process, and flock does not stop anyone
        # reading the holder's line. (The benches are Windows; CI is not.)
        import fcntl
        fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)


def _unlock_byte(f) -> None:
    f.seek(0)
    if sys.platform == "win32":
        import msvcrt
        msvcrt.locking(f.fileno(), msvcrt.LK_UNLCK, 1)
    else:
        import fcntl
        fcntl.flock(f.fileno(), fcntl.LOCK_UN)


def read_holder(path: Path) -> str:
    """The holder's line, readable while its byte is locked; "" if none."""
    try:
        with open(path, "rb") as f:
            f.seek(1)
            return f.read(400).decode("utf-8", "replace").strip()
    except OSError:
        return ""


def shown(holder: str) -> str:
    """The holder's line without its token, for messages."""
    return " ".join(w for w in holder.split() if not w.startswith("token="))


class BenchLock:
    def __init__(self, path: Path | None = None):
        self.path = Path(path) if path else bench_lock_path()
        self.token = secrets.token_hex(8)
        self._f = None

    def acquire(self, who: str = "") -> "BenchLock":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        f = open(self.path, "a+b")
        try:
            if os.fstat(f.fileno()).st_size == 0:
                f.write(b"L")
                f.flush()
            _lock_byte(f)
        except OSError:
            f.close()
            holder = shown(read_holder(self.path)) or "another run"
            raise BenchBusy(f"the bench is in use by {holder} (lock {self.path})") from None
        since = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        line = f"pid {os.getpid()} {who} since {since} token={self.token}".replace("  ", " ")
        f.seek(1)
        f.truncate()
        f.write(line.encode("utf-8"))
        f.flush()
        self._f = f
        return self

    @property
    def held(self) -> bool:
        return self._f is not None

    def child_env(self) -> dict:
        """The environment for a child process that runs under this lock (run_rc.py's pytest)."""
        return {**os.environ, HELD_ENV: self.token}

    def release(self) -> None:
        if self._f is None:
            return
        try:
            _unlock_byte(self._f)
        except OSError:
            pass
        self._f.close()
        self._f = None

    def __enter__(self):
        if not self.held:
            self.acquire()
        return self

    def __exit__(self, *exc):
        self.release()


def inherited(path: Path | None = None) -> str | None:
    """The holder's line if this process runs under a lock its parent holds:
    $HIL_BENCH_LOCK_HELD names the token in the holder's line, and the lock is
    held. None otherwise, and then the process must take the lock itself."""
    token = os.environ.get(HELD_ENV)
    if not token:
        return None
    path = Path(path) if path else bench_lock_path()
    holder = read_holder(path)
    if f"token={token}" not in holder.split():
        return None
    probe = BenchLock(path)
    try:
        probe.acquire("probe")
    except BenchBusy:
        return shown(holder)            # still held, by the run that gave us the token
    probe.release()                     # nobody holds it: the token is stale
    return None


def bench_ports(rig, units) -> list[tuple[str, str]]:
    """(what, COM port) for each port of the bench the run will open, among
    those present now: each Shimmer3R's USB CDC port, and the Base6's slot
    multiplexer (channel B) and dock UART (channel D) when a Shimmer3 is
    tested.

    Not the Base6's channel C: opening it toggles DTR and RTS, which are the
    selected slot's reset and bootloader lines (rig/base6.py). Not a unit's
    Bluetooth port either: opening one connects to the unit."""
    from . import base6, s3r_usb
    out = []
    for u in units:
        if u.platform == "shimmer3r" and u.usb_serial:
            port = s3r_usb.cdc_port(u.usb_serial)
            if port:
                out.append((f"{u.name} USB", port))
    if rig.base6_serial and any(u.platform == "shimmer3" for u in units):
        for ch, what in (("B", "slot multiplexer"), ("D", "dock UART")):
            port = base6.port_for(f"{rig.base6_serial}{ch}")
            if port:
                out.append((f"Base6 {rig.base6_serial} {what} ({ch})", port))
    return out


def held_ports(ports, open_port=None, settle_s: float = 3.0, sleep=time.sleep) -> list[str]:
    """One line per port (from bench_ports) that another program holds.

    A port Windows refuses to open ("Access is denied") for longer than a
    just-closed handle takes to go is someone else's."""
    if open_port is None:
        open_port = _try_open
    out = []
    for what, port in ports:
        end = time.monotonic() + settle_s
        while True:
            err = open_port(port)
            if err is None:
                break
            if time.monotonic() >= end:
                out.append(f"{what}: {port} is held by another program ({err})")
                break
            sleep(0.5)
    return out


def _try_open(port: str) -> str | None:
    """None if the port opens, else why not. Opened as rig/dock.py and
    rig/base6.py open theirs, and closed at once."""
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0
    try:
        s.open()
    except serial.SerialException as e:
        return str(e).splitlines()[0][:160]
    finally:
        try:
            s.close()
        except Exception:
            pass
    return None
