"""Release tier: the host opt-in to the refused-log-start NACK (DEV-1431, DEV-1701).

release.log_start_nack     Both platforms, over Bluetooth, with byte 232 set to
                           0x11 (logging off) so every log start is refused:
                           without the opt-in START_LOGGING is ACKed; after
                           SET_FEATURE FEATURE_LOG_START_NACK START_LOGGING and
                           START_SDBT are NACKed and nothing starts; opting out,
                           FEATURE_NONE and a new connection each bring the ACK
                           back. Nothing may log or stream at any point.

Logging off refuses a start on both platforms whatever the dock does, so the
result does not depend on how the unit sits in the rig (a Shimmer3R on a
TEST_LOG_WITH_USB build may log on USB). Byte 232 and userButtonEnable are put
back at the end, the way they were written: one byte at a time over
Bluetooth (CONFIGURATION_INFOMEM §8.3).
"""

from __future__ import annotations

import time

import pytest

from rig import bt, events

pytestmark = pytest.mark.release

LOGGING_OFF = 0x11
FEATURE_NONE, FEATURE_LOG_START_NACK = 0x00, 0x04
SETTLE_S = 1.5                  # after a start: long enough for one to show in the status


def _link(unit) -> bt.BtLink:
    port = bt.spp_port(unit.mac)
    if not port:
        pytest.skip(f"no paired SPP port for {unit.mac} - pair its classic side once in Windows")
    return bt.BtLink(port, connect_timeout_s=20)


def _reply(link, op: int, args: bytes = b"") -> str:
    """'ACK' or 'NACK' for op. Anything else raises."""
    try:
        link.command(op, args)
        return "ACK"
    except bt.BtError as e:
        if "NACK" in str(e):
            return "NACK"
        raise


def _feature(link, feature: int, value: int) -> str:
    return _reply(link, events.SET_FEATURE, bytes([feature, value]))


def _start(link, op: int, want: str, what: str, probs: list[str]) -> None:
    """Send a log start that must be refused; check the reply and that nothing runs."""
    got = _reply(link, op)
    if got != want:
        probs.append(f"{what}: {op:#04x} {got}ed, expected {want}")
    time.sleep(SETTLE_S)
    st = link.status()
    if st & (bt.STATUS_LOGGING | bt.STATUS_STREAMING):
        probs.append(f"{what}: {op:#04x} left the unit running, status {st:#04x}")
        if st & bt.STATUS_STREAMING:
            link.simple(bt.STOP_STREAMING)
        if st & bt.STATUS_LOGGING:
            link.simple(bt.STOP_LOGGING)
        link.wait_status(bt.STATUS_LOGGING | bt.STATUS_STREAMING, False, 15)


@pytest.mark.hil("release.log_start_nack", needs=["bt"])
def test_log_start_nack(unit, hil_note):
    probs: list[str] = []
    with _link(unit) as link:
        b217, _, b232 = events.read_bytes(link)
        if link.status() & (bt.STATUS_LOGGING | bt.STATUS_STREAMING):
            pytest.skip("the unit is already logging or streaming")
        try:
            events.write_bytes(link, {events.BYTE: LOGGING_OFF, events.UBE_BYTE: b217 & ~events.UBE_BIT & 0xFF})
            got = events.read_bytes(link)[2]
            assert got == LOGGING_OFF, f"byte 232 read back {got:#04x} after writing {LOGGING_OFF:#04x}"

            _start(link, bt.START_LOGGING, "ACK", "before opting in", probs)

            if _feature(link, FEATURE_LOG_START_NACK, 1) == "NACK":
                pytest.skip("SET_FEATURE NACKs FEATURE_LOG_START_NACK: firmware without the opt-in")
            _start(link, bt.START_LOGGING, "NACK", "opted in", probs)
            _start(link, bt.START_SDBT, "NACK", "opted in", probs)

            if _feature(link, FEATURE_LOG_START_NACK, 0) != "ACK":
                probs.append("the opt-out was NACKed")
            _start(link, bt.START_LOGGING, "ACK", "opted out", probs)

            _feature(link, FEATURE_LOG_START_NACK, 1)
            if _feature(link, FEATURE_NONE, 0) != "ACK":
                probs.append("FEATURE_NONE was NACKed")
            _start(link, bt.START_LOGGING, "ACK", "after FEATURE_NONE", probs)

            # Left opted in when the link drops: the next connection starts opted out
            _feature(link, FEATURE_LOG_START_NACK, 1)
        except BaseException:
            events.write_bytes(link, {events.BYTE: b232, events.UBE_BYTE: b217})
            raise
    time.sleep(2)
    with _link(unit) as link:
        try:
            _start(link, bt.START_LOGGING, "ACK", "a new connection", probs)
        finally:
            events.write_bytes(link, {events.BYTE: b232, events.UBE_BYTE: b217})
            back = events.read_bytes(link)
            if (back[0], back[2]) != (b217, b232):
                probs.append(f"bytes 217/232 read back {back[0]:#04x}/{back[2]:#04x} after restoring "
                             f"{b217:#04x}/{b232:#04x}")
    hil_note(f"byte 232 {LOGGING_OFF:#04x}; restored to {b232:#04x}")
    assert not probs, "; ".join(probs)
