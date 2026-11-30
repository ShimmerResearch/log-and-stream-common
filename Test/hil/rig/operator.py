"""Requests to the operator that reach them however the run was started.

A run asks a person to undock and dock units: with --manual-power or on a
bench without a hub, and in the Shimmer3 long log with --attended, which
lifts every Shimmer3 out of the Base6 (rig/power.py). Such a request used to
wait on input() from the run's stdin. Only someone at that console could
answer it, and a run whose stdin was not a console failed at the first one.

So a request (conftest's hil_ask: spoken aloud, then one whole line written
past pytest's capture and flushed) can be answered two ways:
- **Enter** in the console the run started from. On Windows that is read from
  the console itself (msvcrt), so neither pytest's capture of stdin nor a
  wrapper's pipe stands in the way.
- **An answer file**: creating it answers the request, and the run removes it.
  That is how someone answers who is not at that console - over SSH, from
  another session, or from a script. By default it sits beside the bench lock
  (rig/lock.py), %PROGRAMDATA%\\shimmer-hil\\answer, since the lock keeps the
  run alone on this PC; $HIL_ANSWER_FILE moves it. The request names it. The
  Verisense harness uses the same file (verisense-firmware
  Test/hil/rig/operator.py); change its location in both.

An answer given before the request was made is not taken for it: a stale
answer file is removed, and keys already pressed are discarded.
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

from .lock import bench_lock_path

ANSWER_ENV = "HIL_ANSWER_FILE"


def answer_path() -> Path:
    if os.environ.get(ANSWER_ENV):
        return Path(os.environ[ANSWER_ENV])
    return bench_lock_path().with_name("answer")


class ConsoleKeys:
    """Enter pressed in this process's console, without blocking.

    Windows reads the console's own input (msvcrt), which pytest's capture and
    a piped stdin leave alone; with no console attached it never sees a key.
    Elsewhere stdin is read if it is a terminal."""

    def drain(self) -> None:
        if sys.platform == "win32":
            import msvcrt
            try:
                while msvcrt.kbhit():
                    msvcrt.getwch()
            except OSError:
                pass

    def enter(self) -> bool:
        if sys.platform == "win32":
            import msvcrt
            try:
                while msvcrt.kbhit():
                    if msvcrt.getwch() in "\r\n":
                        return True
            except OSError:
                return False
            return False
        try:  # pragma: no cover - the benches are Windows
            import select
            if not sys.stdin or not sys.stdin.isatty():
                return False
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            return bool(ready) and sys.stdin.readline() != ""
        except (OSError, ValueError):
            return False


class Operator:
    """ask(text, detail) puts a request to the operator and returns once it is answered.

    `say` writes one line to wherever the operator is watching, at once
    (conftest passes one that bypasses pytest's capture); the default is a
    flushed print."""

    def __init__(self, say=None, answer_file: Path | None = None, keys=None,
                 poll_s: float = 0.2, sleep=time.sleep):
        self.say = say or (lambda m: print(m, flush=True))
        self.answer_file = Path(answer_file) if answer_file else answer_path()
        self.keys = keys or ConsoleKeys()
        self.poll_s, self.sleep = poll_s, sleep

    def _take_answer(self) -> bool:
        try:
            self.answer_file.unlink()
            return True
        except FileNotFoundError:
            return False
        except PermissionError:
            # Still being written by whoever answered: it counts, and the next
            # poll removes it.
            return True

    def ask(self, text: str, detail: str = "") -> str:
        """Returns how it was answered: "enter" or "file"."""
        self.answer_file.parent.mkdir(parents=True, exist_ok=True)
        self._take_answer()                 # an answer older than the request is not one
        self.keys.drain()
        self.say(f">>> {text}{f': {detail}' if detail else ''}, then press Enter "
                 f"(or create {self.answer_file})")
        while True:
            if self._take_answer():
                self.say("    answered by the answer file")
                return "file"
            if self.keys.enter():
                return "enter"
            self.sleep(self.poll_s)
