#!/usr/bin/env python3
"""Offline tests for one run per bench PC (rig/lock.py, conftest.py, run_rc.py).
Run: python Test/hil/test_hil_bench_lock.py

No hardware and no pyserial needed: where a module imports pyserial and it is
not installed (CI), a stand-in is put in its place, and nothing here opens a
port. Each test points $HIL_BENCH_LOCK at a file of its own, so a run on the
bench PC is never disturbed by these tests, nor they by it.
"""

import importlib.util
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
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

from rig import lock  # noqa: E402

_GUARD = mock.patch.object(lock, "_try_open",
                           lambda port: (_ for _ in ()).throw(AssertionError(f"a test opened {port}")))


def setUpModule():
    # Nothing here may open a real port: a stand-in port name can be a real
    # one on the bench PC.
    _GUARD.start()


def tearDownModule():
    _GUARD.stop()


def _have_pytest() -> bool:
    return importlib.util.find_spec("pytest") is not None


class LockFile(unittest.TestCase):
    """A lock file of the test's own, in $HIL_BENCH_LOCK, and no token inherited."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "shimmer-hil" / "bench.lock"
        env = {k: v for k, v in os.environ.items() if k not in (lock.LOCK_ENV, lock.HELD_ENV)}
        env[lock.LOCK_ENV] = str(self.path)
        self.env = mock.patch.dict(os.environ, env, clear=True)
        self.env.start()
        self.locks = []

    def tearDown(self):
        for held in self.locks:
            held.release()
        self.env.stop()
        self.dir.cleanup()

    def take(self, who="test"):
        held = lock.BenchLock().acquire(who)
        self.locks.append(held)
        return held


class OneRunPerPc(LockFile):
    def test_the_same_file_as_the_verisense_harness(self):
        # verisense-firmware Test/hil/rig/lock.py takes this file and these
        # names, so either harness keeps the other out.
        self.assertEqual((lock.LOCK_ENV, lock.HELD_ENV), ("HIL_BENCH_LOCK", "HIL_BENCH_LOCK_HELD"))
        with mock.patch.dict(os.environ, {lock.LOCK_ENV: ""}):
            if sys.platform == "win32":
                self.assertEqual(lock.bench_lock_path().parts[-2:], ("shimmer-hil", "bench.lock"))
                self.assertTrue(str(lock.bench_lock_path()).lower().startswith(
                    (os.environ.get("PROGRAMDATA") or r"C:\ProgramData").lower()))
        self.assertEqual(lock.bench_lock_path(), self.path)

    def test_a_second_run_is_refused_and_told_who_holds_it(self):
        first = self.take("run_rc.py LogAndStream_Shimmer3R_v1.01.027 (bench-a)")
        with self.assertRaises(lock.BenchBusy) as e:
            lock.BenchLock().acquire("pytest")
        msg = str(e.exception)
        self.assertIn("run_rc.py LogAndStream_Shimmer3R_v1.01.027 (bench-a)", msg)
        self.assertIn(f"pid {os.getpid()}", msg)
        self.assertNotIn(first.token, msg)          # the token stays with the holder's own children

    def test_released_it_can_be_taken_again(self):
        first = self.take("first")
        first.release()
        second = self.take("second")
        self.assertTrue(second.held)
        self.assertIn("second", lock.read_holder(self.path))
        self.assertNotIn("first", lock.read_holder(self.path))

    def test_the_holder_line_follows_the_lock_byte(self):
        held = self.take("who")
        held.release()                      # on Windows the locked byte cannot even be read
        raw = self.path.read_bytes()
        self.assertEqual(raw[:1], b"L")
        self.assertTrue(raw[1:].decode().startswith(f"pid {os.getpid()} who since "))
        self.assertTrue(raw[1:].decode().endswith(f"token={held.token}"))

    def test_with_block_takes_and_releases(self):
        with lock.BenchLock().acquire("experiment: rate sweep") as held:
            self.assertTrue(held.held)
            with self.assertRaises(lock.BenchBusy):
                lock.BenchLock().acquire("another")
        self.take("afterwards")


class InheritedFromRunRc(LockFile):
    def test_the_child_finds_its_parents_lock(self):
        parent = self.take("run_rc.py tag (bench-a)")
        with mock.patch.dict(os.environ, parent.child_env()):
            holder = lock.inherited()
        self.assertIn("run_rc.py tag (bench-a)", holder)
        self.assertNotIn("token=", holder)

    def test_no_token_takes_nothing(self):
        self.take("someone")
        self.assertIsNone(lock.inherited())

    def test_another_runs_token_is_not_enough(self):
        self.take("someone")
        with mock.patch.dict(os.environ, {lock.HELD_ENV: "0123456789abcdef"}):
            self.assertIsNone(lock.inherited())

    def test_a_stale_token_is_not_a_lock(self):
        parent = self.take("run_rc.py tag")
        env = parent.child_env()
        parent.release()                    # the parent has gone
        with mock.patch.dict(os.environ, env):
            self.assertIsNone(lock.inherited())


class BenchPorts(unittest.TestCase):
    def unit(self, name, platform, usb_serial=None):
        return types.SimpleNamespace(name=name, platform=platform, usb_serial=usb_serial)

    def ports(self, rig, units, cdc=None, ftdi=None):
        from rig import base6, s3r_usb
        with mock.patch.object(s3r_usb, "cdc_port", lambda s: (cdc or {}).get(s)), \
                mock.patch.object(base6, "port_for", lambda s: (ftdi or {}).get(s)):
            return lock.bench_ports(rig, units)

    def test_shimmer3r_usb_ports_that_are_present(self):
        rig = types.SimpleNamespace(base6_serial=None)
        units = [self.unit("s3r-a", "shimmer3r", "AAA"), self.unit("s3r-b", "shimmer3r", "BBB")]
        self.assertEqual(self.ports(rig, units, cdc={"AAA": "COM21"}), [("s3r-a USB", "COM21")])

    def test_base6_mux_and_dock_uart_never_the_bsl_channel(self):
        rig = types.SimpleNamespace(base6_serial="SRYRNS21")
        ftdi = {f"SRYRNS21{ch}": f"COM{n}" for n, ch in enumerate("ABCD", 30)}
        got = self.ports(rig, [self.unit("s3-a", "shimmer3")], ftdi=ftdi)
        self.assertEqual(got, [("Base6 SRYRNS21 slot multiplexer (B)", "COM31"),
                               ("Base6 SRYRNS21 dock UART (D)", "COM33")])
        self.assertNotIn("COM32", [p for _, p in got])      # C: opening it toggles a slot's reset lines

    def test_no_base6_port_for_a_shimmer3r_run(self):
        rig = types.SimpleNamespace(base6_serial="SRYRNS21")
        ftdi = {f"SRYRNS21{ch}": "COM40" for ch in "ABCD"}
        self.assertEqual(self.ports(rig, [self.unit("s3r-a", "shimmer3r", "AAA")], ftdi=ftdi), [])


class HeldPorts(unittest.TestCase):
    def test_free_ports_pass(self):
        self.assertEqual(lock.held_ports([("s3r-a USB", "COM21")], open_port=lambda p: None), [])

    def test_a_port_held_past_the_settle_time_is_named(self):
        got = lock.held_ports([("s3r-a USB", "COM21"), ("s3r-b USB", "COM22")],
                              open_port=lambda p: "Access is denied." if p == "COM22" else None,
                              settle_s=0, sleep=lambda s: None)
        self.assertEqual(got, ["s3r-b USB: COM22 is held by another program (Access is denied.)"])

    def test_a_handle_that_goes_within_the_settle_time_is_not(self):
        tries = []

        def open_port(p):
            tries.append(p)
            return "Access is denied." if len(tries) < 3 else None
        self.assertEqual(lock.held_ports([("s3r-a USB", "COM21")], open_port=open_port,
                                         settle_s=60, sleep=lambda s: None), [])
        self.assertEqual(len(tries), 3)


@unittest.skipUnless(_have_pytest(), "conftest.py needs pytest")
class SessionHoldsTheBench(LockFile):
    def setUp(self):
        super().setUp()
        import conftest
        self.conftest = conftest
        self.config = types.SimpleNamespace(getoption=lambda k: "smoke" if k == "-m" else None)
        self.rig = types.SimpleNamespace(bench="bench-a", base6_serial=None)

    def hold(self, held_ports=lambda ports: []):
        with mock.patch.object(lock, "bench_ports", lambda rig, units: [("s3r-a USB", "COM21")]):
            state, refusal = self.conftest._hold_bench(self.config, self.rig, [], held_ports=held_ports)
        if getattr(self.config, "_hil_lock", None):
            self.locks.append(self.config._hil_lock)
        return state, refusal

    def test_it_takes_the_lock(self):
        state, refusal = self.hold()
        self.assertEqual((state, refusal), ("held", None))
        self.assertIn('pytest -m "smoke" (bench-a)', lock.read_holder(self.path))

    def test_refused_while_another_run_holds_it(self):
        self.take("run_rc.py LogAndStream_Shimmer3_v1.01.010 (bench-a)")
        state, refusal = self.hold()
        self.assertIsNone(state)
        self.assertIn("in use by", refusal)
        self.assertIn("LogAndStream_Shimmer3_v1.01.010", refusal)

    def test_under_run_rc_it_inherits(self):
        parent = self.take("run_rc.py tag (bench-a)")
        with mock.patch.dict(os.environ, parent.child_env()):
            state, refusal = self.hold()
        self.assertIsNone(refusal)
        self.assertTrue(state.startswith("held by the run that started this one: "))
        self.assertIsNone(getattr(self.config, "_hil_lock", None))

    def test_refused_while_another_program_holds_a_port(self):
        state, refusal = self.hold(held_ports=lambda ports: [f"{w}: {p} is held by another program (x)"
                                                             for w, p in ports])
        self.assertIsNone(state)
        self.assertIn("s3r-a USB: COM21 is held by another program", refusal)


@unittest.skipUnless(_have_pytest(), "conftest.py needs pytest")
class WhatRunsOnTheBench(unittest.TestCase):
    """The lock is taken only when an item will run on the bench: the offline
    tests, and items the bench lacks something for, touch nothing."""

    def setUp(self):
        import conftest
        self.conftest = conftest
        have = {"s3r-a": {"shimmer3r", "usb"}, "s3r-b": {"shimmer3r"}}
        rig = types.SimpleNamespace(capabilities=lambda unit=None: set(have.get(unit.name, ())) if unit else set())
        self.config = types.SimpleNamespace(getoption=lambda k: None, _hil_rig=rig)

    def item(self, unit, item_id="smoke.sd_log", needs=("shimmer3r", "usb")):
        marker = types.SimpleNamespace(args=(item_id,), kwargs={"needs": list(needs)}) if item_id else None
        return types.SimpleNamespace(callspec=types.SimpleNamespace(params={"unit": unit}),
                                     get_closest_marker=lambda name, m=marker: m if name == "hil" else None)

    def test_units_whose_items_run(self):
        a, b = types.SimpleNamespace(name="s3r-a"), types.SimpleNamespace(name="s3r-b")
        runs, units = self.conftest._will_run(self.config, [self.item(a), self.item(b)])
        self.assertTrue(runs)
        self.assertEqual([u.name for u in units], ["s3r-a"])     # s3r-b lacks usb: not_covered

    def test_offline_tests_run_nothing(self):
        plain = types.SimpleNamespace(get_closest_marker=lambda name: None)
        self.assertEqual(self.conftest._will_run(self.config, [plain]), (False, []))


@unittest.skipUnless(_have_pytest(), "conftest.py needs pytest")
class NoReportWithoutTheLock(unittest.TestCase):
    def test_no_report_written(self):
        import conftest
        lines = []
        tr = types.SimpleNamespace(write_line=lines.append)
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "hil-report-bench-a.json"
            opts = {"--hil-report": str(out), "--candidate": str(Path(d) / "build-info.json")}
            cfg = types.SimpleNamespace(
                getoption=lambda k: opts.get(k),
                _hil_collector=types.SimpleNamespace(items={"smoke.sd_log": object()}),
                _hil_lock_state=None,
                pluginmanager=types.SimpleNamespace(get_plugin=lambda name: tr))
            with mock.patch.dict(os.environ, {"HIL_MATRIX": ""}):
                conftest.pytest_sessionfinish(types.SimpleNamespace(config=cfg), 0)
            self.assertFalse(out.exists())
        self.assertEqual(lines, ["hil: this run did not hold the bench lock, so no report written"])


@unittest.skipUnless(_have_pytest(), "conftest.py needs pytest")
class RunConditions(unittest.TestCase):
    def test_phone_link_and_the_phone_service_are_listed_once_each(self):
        import conftest

        def run(cmd, **kw):
            if cmd[0] == "tasklist":
                out = '"PhoneExperienceHost.exe","123"\n"YourPhone.exe","456"\n"explorer.exe","7"\n'
            else:
                out = "SERVICE_NAME: PhoneSvc\n        STATE              : 4  RUNNING\n"
            return types.SimpleNamespace(stdout=out)
        with mock.patch.object(conftest.sys, "platform", "win32"), mock.patch("subprocess.run", run):
            found = conftest._interference()
        self.assertEqual(found, ["Phone Link (uses the PC's Bluetooth)",
                                 "the Phone Service (uses the PC's Bluetooth)"])

    def test_a_stopped_service_is_not(self):
        import conftest

        def run(cmd, **kw):
            out = "" if cmd[0] == "tasklist" else "SERVICE_NAME: PhoneSvc\n        STATE              : 1  STOPPED\n"
            return types.SimpleNamespace(stdout=out)
        with mock.patch.object(conftest.sys, "platform", "win32"), mock.patch("subprocess.run", run):
            self.assertEqual(conftest._interference(), [])


class RunRcHoldsTheBench(LockFile):
    """run_rc.py refuses before it downloads or flashes anything."""

    def setUp(self):
        super().setUp()
        import run_rc
        self.run_rc = run_rc
        unit = types.SimpleNamespace(name="s3r-a", platform="shimmer3r", usb_serial="AAA")
        self.rig = types.SimpleNamespace(bench="bench-a", base6_serial=None, path=Path("rig.toml"),
                                         units_for=lambda platform: [unit])

    def main(self, held=()):
        def fetch(*a):
            raise AssertionError("downloaded while it should have refused")
        with mock.patch.object(self.run_rc.rig_config, "load", lambda p: self.rig), \
                mock.patch.object(self.run_rc, "fetch", fetch), \
                mock.patch.object(lock, "bench_ports", lambda rig, units: [("s3r-a USB", "COM21")]), \
                mock.patch.object(lock, "held_ports", lambda ports: list(held)), \
                mock.patch("builtins.print"):
            return self.run_rc.main(["LogAndStream_Shimmer3R_v1.01.027"])

    def test_refused_while_another_run_holds_the_lock(self):
        self.take("a Verisense run")
        self.assertEqual(self.main(), 4)

    def test_refused_while_a_port_is_held(self):
        self.assertEqual(self.main(held=["s3r-a USB: COM21 is held by another program (x)"]), 4)
        self.take("afterwards")             # and the lock went with it


if __name__ == "__main__":
    unittest.main(verbosity=2)
