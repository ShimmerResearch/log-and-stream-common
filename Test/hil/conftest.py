"""pytest plugin for the hardware-in-the-loop suite.

    python -m pytest Test/hil -m smoke --rig my-rig.toml \
        --candidate build-info.json --hil-report out/hil-report-<bench>.json

Every hardware test is marked with the report item it provides evidence for,
and what it needs from the bench:

    @pytest.mark.hil("smoke.boot", needs=["usb"])

Before a test runs, its needs are checked against rig.toml (rig/config.py). If
the bench cannot satisfy them the test is skipped AND its item is recorded as
not_covered - so a bench without a hub produces a report that says exactly
which items another bench must cover, rather than one that looks complete.

--candidate names the build-info.json published with the release candidate.
It binds the report to that build (commit and version) and is what the tests
compare the unit's reported version against. Without it, tests still run but
no report is written: a report that cannot name its build is not evidence.
"""

from __future__ import annotations

import contextlib
import getpass
import json
import os
import sys
import threading
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hil_gate  # noqa: E402
import hil_report  # noqa: E402
from rig import baseline as rig_baseline  # noqa: E402
from rig import config as rig_config  # noqa: E402
from rig import host as rig_host  # noqa: E402
from rig import lock as bench_lock  # noqa: E402
from rig.operator import Operator  # noqa: E402
from rig.power import HubPower, ManualPower, speak  # noqa: E402


def pytest_addoption(parser):
    g = parser.getgroup("hil", "hardware-in-the-loop")
    g.addoption("--rig", default=None, help="rig.toml (default: $HIL_RIG, else Test/hil/rig.toml)")
    g.addoption("--candidate", default=None, help="build-info.json of the release candidate under test")
    g.addoption("--hil-report", default=None, help="where to write the report (needs --candidate)")
    g.addoption("--operator", default=getpass.getuser())
    g.addoption("--unit", default=None,
                help="run against this rig unit only; the others are reported not_covered, so the "
                     "report never passes an item for a unit it did not test (default: every unit)")
    g.addoption("--manual-power", action="store_true",
                help="prompt the operator to dock/undock even if the rig has a hub (implies --attended)")
    g.addoption("--attended", action="store_true",
                help="someone is at the bench to handle units when asked, so the items that need hands "
                     "run (needs=[\"attended\"]: the Shimmer3 long log, whose units are lifted out of "
                     "the Base6); without it they are reported not_covered and the run never waits")
    g.addoption("--keep-unit-config", action="store_true",
                help="start each unit from its own configuration instead of the baseline "
                     "(rig/baseline.py); the report records which (default: the baseline)")
    g.addoption("--waive", action="append", default=[], metavar="ITEM[@UNIT]=ISSUE",
                help="accept a known failure or gap of ITEM under issue ISSUE (e.g. "
                     "smoke.sd_log=ABC-123): the key goes into the item's result if it does not "
                     "pass, as a sign-off's waiver does. ITEM@UNIT accepts it on that unit only, and "
                     "applies when every unit that did not pass the item is named. Repeatable.")


def _waivers(config) -> dict[str, str]:
    out = {}
    for w in config.getoption("--waive"):
        try:
            key, issue = hil_report.parse_waiver(w)
        except ValueError as e:
            raise pytest.UsageError(f"--waive {e}")
        out[key] = issue
    return out


def pytest_configure(config):
    config.addinivalue_line("markers", "hil(item_id, needs=[]): report item and required bench capabilities")
    config.addinivalue_line("markers", "smoke: the smoke tier - required for every release candidate")
    config.addinivalue_line("markers", "release: the release tier")
    config.addinivalue_line("markers", "fleet: one unit per shipped radio firmware (Shimmer3)")
    config.addinivalue_line("markers", "soak: long-running, advisory")
    config.addinivalue_line("markers", "defect: reproduces an open defect and fails until it is fixed; "
                                       "in no release tier")
    config._hil_collector = hil_report.Collector()
    config._hil_waivers = _waivers(config)
    config._hil_setup_failed = {}       # unit name -> why _bench_config could not reach it


# Processes known to distort a run on this kind of bench. STM32CubeIDE scans
# every COM port on USB arrival, paging absent Bluetooth devices and cutting
# classic throughput for most of a minute; Consensys holds dock ports open.
# Phone Link and the Phone Service use the PC's one adapter to reach a phone,
# and with them running this bench's Bluetooth figures moved (November 2026).
INTERFERING = {"stm32cubeide.exe": "STM32CubeIDE (pages Bluetooth ports on USB arrival)",
               "consensys.exe": "Consensys (holds dock ports)",
               "phoneexperiencehost.exe": "Phone Link (uses the PC's Bluetooth)",
               "yourphone.exe": "Phone Link (uses the PC's Bluetooth)"}
# Windows services, by service name, that do the same.
INTERFERING_SERVICES = {"PhoneSvc": "the Phone Service (uses the PC's Bluetooth)"}


def _running(names, services=None):
    if sys.platform != "win32":
        return []
    import subprocess
    out = subprocess.run(["tasklist", "/FO", "CSV", "/NH"], capture_output=True,
                         text=True, encoding="utf-8", errors="replace").stdout.lower()
    found = [desc for exe, desc in names.items() if f'"{exe}"' in out]
    for svc, desc in (services or {}).items():
        q = subprocess.run(["sc", "query", svc], capture_output=True, text=True, encoding="utf-8",
                           errors="replace").stdout
        if "RUNNING" in q:
            found.append(desc)
    return list(dict.fromkeys(found))      # Phone Link has two names; list it once


def _interference():
    return _running(INTERFERING, INTERFERING_SERVICES)


def pytest_sessionstart(session):
    session.config._hil_interference = _interference()
    session.config._hil_lock_state = None


def _will_run(config, items) -> tuple[bool, list]:
    """(whether any item runs on the bench, the units those items run against).
    An item runs unless pytest_runtest_setup will skip it as not_covered."""
    runs, units = False, {}
    for item in items:
        if not _item(item)[0] or _not_covered(config, item):
            continue
        runs = True
        unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
        if unit is not None:
            units[unit.name] = unit
    return runs, list(units.values())


def _hold_bench(config, rig, units, held_ports=None) -> tuple[str | None, str | None]:
    """Take the PC's bench lock, or find the one run_rc.py holds for this run,
    then check that no other program holds a port the run will open.

    Returns (the lock's state, for run.bench_lock; None) or (None; why the run
    must not start). A lock taken here is kept in config._hil_lock until
    pytest_unconfigure."""
    holder = bench_lock.inherited()
    if holder:
        state = f"held by the run that started this one: {holder}"
    else:
        markers = config.getoption("-m")
        who = f'pytest -m "{markers}"' if markers else "pytest"
        try:
            config._hil_lock = bench_lock.BenchLock().acquire(f"{who} ({rig.bench})")
        except bench_lock.BenchBusy as e:
            return None, str(e)
        state = "held"
    held = (held_ports or bench_lock.held_ports)(bench_lock.bench_ports(rig, units))
    if held:
        return None, ("another program holds a port this run needs, so it would only collect timeouts: "
                      + "; ".join(held) + ". Close it (Consensys, a serial terminal, another test run) "
                      "and start again.")
    return state, None


def pytest_collection_finish(session):
    """Before the first test touches the bench, hold it: take the PC's bench
    lock (rig/lock.py), and refuse to start if another program holds a port
    the run will open.

    Only a session with an item that runs on the bench does. The offline
    tests, and a session whose every item the bench lacks something for, touch
    nothing and take nothing. Collection itself touches no hardware: the
    session fixtures (_bench_config first) do, at the first test's setup."""
    cfg = session.config
    if cfg.option.collectonly:
        return
    rig = _rig_for_collection(cfg)
    runs, units = _will_run(cfg, session.items) if rig else (False, [])
    if not runs:
        cfg._hil_lock_state = "not taken: no item runs on this bench"
        return
    state, refusal = _hold_bench(cfg, rig, units)
    if refusal:
        pytest.exit(refusal, returncode=4)
    cfg._hil_lock_state = state


def pytest_unconfigure(config):
    lock = getattr(config, "_hil_lock", None)
    if lock is not None:
        lock.release()


def pytest_report_header(config):
    found = getattr(config, "_hil_interference", None) or _interference()
    if found:
        return [f"hil: WARNING - running now: {', '.join(found)}. "
                "Bluetooth timing results may not be representative; close them for a release run."]
    return []


# --- session fixtures --------------------------------------------------------

@pytest.fixture(scope="session")
def rig(pytestconfig):
    # The rig the tests were parametrised from, so a unit a test is given is the
    # one this fixture's rig.units holds: _locate_shimmer3s() updates them in place.
    loaded = _rig_for_collection(pytestconfig)
    if loaded is not None:
        return loaded
    try:
        return rig_config.load(pytestconfig.getoption("--rig"))
    except rig_config.RigError as e:
        pytest.exit(f"rig: {e}", returncode=3)


@pytest.fixture(scope="session")
def candidate(pytestconfig):
    """build-info.json of the build under test, or None for an unbound run."""
    p = pytestconfig.getoption("--candidate")
    if not p:
        return None
    with open(p, encoding="utf-8") as f:
        info = json.load(f)
    for key in ("platform", "commit", "firmware_version"):
        if not info.get(key):
            pytest.exit(f"{p}: missing {key}", returncode=3)
    return info


@pytest.fixture(scope="session")
def base6(rig):
    """The Base6 holding the Shimmer3s, opened once for every tier that uses it:
    its slot mux is one serial port, which a second opener would be refused."""
    from rig.base6 import Base6
    with Base6(rig.base6_serial) as b:
        yield b


@pytest.fixture(scope="session")
def power(rig, pytestconfig, hil_ask):
    if pytestconfig.getoption("--manual-power") or "hub" not in rig.capabilities():
        p = ManualPower(hil_ask)
    else:
        p = HubPower(rig.bench_tools, rig.hub_serial)
    yield p
    p.close()


# What rig/btmode.py needs to change a unit's InfoMem and then reset it: a
# Shimmer3R's USB dock and STM32_Programmer_CLI (every Shimmer3R reset route,
# SWD or bootloader, goes through it); a Shimmer3's Base6 slot, which does both.
DOCK_ROUTE = {"shimmer3r": {"usb", "programmer:shimmer3r"}, "shimmer3": {"dock"}}


def _baseline_for(config):
    """rig/baseline.py's image for a unit, or None when the run keeps each unit's own configuration."""
    if config.getoption("--keep-unit-config"):
        return None
    return lambda unit, infomem: rig_baseline.image(unit.platform, infomem)


# One console for every thread's progress lines and the operator's requests: a
# line written while a request waits for its answer would otherwise put stdin
# back under capture as it resumed the rest.
_CONSOLE = threading.RLock()


def _say(config):
    """A function that writes one "hil: ..." line to the terminal at once, for
    progress the operator should see while a test runs.

    pytest's capture is suspended for the write, as its own live logging does.
    The terminal reporter alone is not enough: during a test pytest's fd
    capture has the terminal's file descriptor too, so the lines, the
    operator's requests among them, reached the terminal only once the run
    was over (bench, 24 Nov 2026)."""
    tr = config.pluginmanager.get_plugin("terminalreporter")
    capman = config.pluginmanager.get_plugin("capturemanager")

    def say(m):
        with _CONSOLE, capman.global_and_fixture_disabled() if capman else contextlib.nullcontext():
            if tr is None:
                print(f"hil: {m}", flush=True)
                return
            # Progress dots may still be on the line (at teardown, say); without a
            # fresh line the message is glued to them ("..hil: ..."). The
            # reporter's ensure_newline() tracks file paths, not what is on the
            # line, so ask the terminal writer.
            if getattr(tr._tw, "width_of_current_line", 0):
                tr.write("\n")
            tr.write_line(f"hil: {m}")
            tr._tw.flush()
    return say


@pytest.fixture(scope="session")
def hil_log(pytestconfig):
    """say(text): a "hil: ..." line on the terminal now, not after the test."""
    return _say(pytestconfig)


@pytest.fixture(scope="session")
def hil_ask(pytestconfig):
    """ask(text, detail=""): put a request to the operator and return once it
    is answered, by Enter in the run's console or by creating the answer file
    the request names (rig/operator.py). It returns how: "enter" or "file".

    `text` is spoken aloud first (rig/power.speak), for an operator who is away
    from the screen, so it is kept short; `detail`, which names the units, is
    only printed. The request is printed as a line of its own, so run_rc.py,
    which passes the output on line by line, shows it before the answer.
    Only tests that need "attended", or a run with --manual-power, use it.

    pytest's capture is suspended while it waits, stdin included. On Windows
    Enter is read from the console itself, which the capture never held, but
    elsewhere it is read from stdin. On its own, global_and_fixture_disabled()
    leaves stdin captured: input() then raised "reading from stdin while
    output is captured" at once, and on the bench (24 Nov 2026) the request
    was spoken and never waited for.
    """
    return _asker(_say(pytestconfig), pytestconfig.pluginmanager.get_plugin("capturemanager"))


def _asker(say, capman, operator=None):
    """hil_ask's ask(), from its parts (test_hil_s3_long_log.py tests it).
    `operator` is a rig.operator.Operator; by default one that writes with `say`."""
    op = operator or Operator(say=say)

    def ask(text: str, detail: str = "") -> str:
        with _CONSOLE:
            speak(text)
            with capman.global_and_fixture_disabled() if capman else contextlib.nullcontext():
                if capman:
                    capman.suspend_global_capture(in_=True)   # resumed with the rest on the way out
                return op.ask(text, detail)
    return ask


@pytest.fixture(scope="session", autouse=True)
def _bench_config(request):
    """Every unit starts the run from the baseline configuration, with Bluetooth on
    (rig/baseline.py, rig/btmode.py).

    The baseline is written to every unit the run tests whose platform has one
    (Shimmer3R); a unit of another platform, or every unit with
    --keep-unit-config, keeps its own configuration and only has SD sync and
    bluetoothDisable cleared when its tests need Bluetooth.

    Session-scoped and autouse, so it runs before any test module opens a dock
    or Base6 port and finishes after they have all closed theirs. A unit's
    InfoMem goes back at the end even when the run failed, and a unit that
    could not be put back fails the run loudly - left changed, it would no
    longer sync in the field.
    """
    from rig.btmode import BtMode, bench_routes

    _locate_shimmer3s(request)

    # Only units a test will actually run against: one the bench cannot serve
    # is reported not_covered by pytest_runtest_setup, and reaching for its
    # dock here would fail the run before that. The fixture also needs its own
    # route to change InfoMem and reset the unit (DOCK_ROUTE), which a
    # Bluetooth-only test does not declare (smoke.bt_stream needs only "bt"). A
    # unit without it is left as it is, and its tests run against whatever it
    # is set to.
    baseline = _baseline_for(request.config)
    units = {}
    only = request.config.getoption("--unit")
    for item in request.session.items:
        item_id, needs = _item(item)
        unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
        if not (item_id and unit is not None and (not only or unit.name == only)):
            continue
        if "bt" not in needs and not (baseline and rig_baseline.name(unit.platform)):
            continue
        route = DOCK_ROUTE.get(unit.platform, set())
        if not _missing(request.config, unit, needs | route):
            units[unit.name] = unit
    if not units:
        yield
        return
    mode = BtMode(*bench_routes(request.getfixturevalue("rig")), log=_say(request.config),
                  baseline=baseline)
    try:
        request.config._hil_setup_failed.update(_enable_units(mode, units.values(), _say(request.config)))
        yield
    finally:
        problems = mode.restore()
        if problems:
            pytest.fail("; ".join(problems), pytrace=False)


def _enable_units(mode, units, say) -> dict[str, str]:
    """mode.enable() each unit; return {unit name: why} for the ones it could not reach.

    One unit that does not answer its dock fails its own items only
    (pytest_runtest_setup) and the other units run. Raised out of the session
    fixture instead, it errored every item of every unit: a Shimmer3 left hung
    on its Base6 dock emptied a whole soak tier and a throughput rerun for all
    four radios (bench, 25-26 Nov 2026).

    Only a unit out of reach is set aside: a dock that does not answer, or a
    port or drive that is gone or never came (OSError covers TimeoutError and
    a host service stall). Anything else, such as a configuration that reads
    back changed, still stops the run.
    """
    from rig.dock import DockError      # imports pyserial, which conftest itself does not need

    failed = {}
    for unit in units:
        try:
            mode.enable(unit)
        except (DockError, OSError) as e:
            failed[unit.name] = f"session setup could not reach it: {type(e).__name__}: {e}"
            say(f"{unit.name}: {failed[unit.name]} - its items fail, the other units run")
    return failed


def _setup_failure(config, item) -> str | None:
    """Why this item fails before it starts: its unit could not be reached when
    the session set the units up (_enable_units), or None."""
    if not _item(item)[0]:
        return None
    unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
    if unit is None:
        return None
    return getattr(config, "_hil_setup_failed", {}).get(unit.name)


def _locate_shimmer3s(request):
    """Point each Shimmer3 the run tests at the Base6 slot it answers in, before
    anything addresses one (rig/s3_slots.py). A unit docked in another's slot
    would otherwise be configured, reset and tested as that other unit.

    It runs first in _bench_config, while no test module has the Base6 open.
    A unit found nowhere, whose slot another unit answers in, loses its slot,
    and its dock tests are then not_covered (pytest_runtest_setup)."""
    rig = _rig_for_collection(request.config)
    if rig is None or not rig.base6_serial:
        return
    units = {}
    for item in request.session.items:
        unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
        if (unit is not None and unit.platform == "shimmer3" and unit.base6_slot
                and _item(item)[0] and not _not_covered(request.config, item)):
            units[unit.name] = unit
    if not units:
        return
    from rig.base6 import Base6
    from rig.s3_slots import locate
    say = _say(request.config)
    with Base6(rig.base6_serial) as b:
        for line in locate(b, list(units.values())):
            say(line)


# --- per-unit parametrisation ------------------------------------------------

def _rig_for_collection(config):
    if not hasattr(config, "_hil_rig"):
        try:
            config._hil_rig = rig_config.load(config.getoption("--rig"))
        except rig_config.RigError:
            config._hil_rig = None
    return config._hil_rig


def pytest_generate_tests(metafunc):
    """A test that takes `unit` runs once per rig unit of the platform it targets.

    The platform comes from the test's needs (shimmer3 / shimmer3r). With no
    matching unit the test still appears once, with unit=None, so that it is
    reported as not covered instead of vanishing from the report.

    --unit does not drop the other units: they stay in the run and are skipped
    as not_covered (pytest_runtest_setup). An item is "pass" only when every
    test behind it passed, so a report from a --unit run cannot pass an item
    for a unit it never touched.
    """
    if "unit" not in metafunc.fixturenames:
        return
    rig = _rig_for_collection(metafunc.config)
    m = metafunc.definition.get_closest_marker("hil")
    needs = set(m.kwargs.get("needs", [])) if m else set()
    platforms = needs & set(rig_config.PLATFORMS)
    only = metafunc.config.getoption("--unit")
    if only and rig and only not in [u.name for u in rig.units]:
        raise pytest.UsageError(f"--unit {only}: no such unit in {rig.path}")
    units = []
    if rig:
        units = [u for u in rig.units if not platforms or u.platform in platforms]
    if units:
        metafunc.parametrize("unit", units, ids=[u.name for u in units], scope="module")
    else:
        metafunc.parametrize("unit", [None], ids=["no-unit"], scope="module")


def pytest_collection_modifyitems(config, items):
    """With a candidate named, run only the tests for its platform.

    A Shimmer3 test has nothing to say about a Shimmer3R build, and recording
    it - even as not_covered - would put the wrong platform's items in the
    report.
    """
    cand_path = config.getoption("--candidate")
    if not cand_path:
        return
    with open(cand_path, encoding="utf-8") as f:
        plat = json.load(f).get("platform")
    # --unit naming another platform's unit would skip every test of this
    # candidate as not_covered, and a run that tested nothing would look like
    # a run.
    only, rig = config.getoption("--unit"), _rig_for_collection(config)
    if only and rig:
        unit = next((u for u in rig.units if u.name == only), None)
        if unit is None:
            raise pytest.UsageError(f"--unit {only}: no such unit in {rig.path}")
        if unit.platform != plat:
            raise pytest.UsageError(f"--unit {only} is a {unit.platform} unit, but the candidate is {plat}")
    keep, drop = [], []
    for item in items:
        _, needs = _item(item)
        other = (needs & set(rig_config.PLATFORMS)) - {plat}
        (drop if other else keep).append(item)
    if drop:
        config.hook.pytest_deselected(items=drop)
        items[:] = keep


# --- capability check and outcome recording ----------------------------------

def _item(item):
    """(report item id, needs). The id may name test parameters - "release.{row}" -
    which are filled from the test's parameters; a dict parameter contributes its "id"."""
    m = item.get_closest_marker("hil")
    if not (m and m.args):
        return None, set()
    item_id = m.args[0]
    if "{" in item_id and hasattr(item, "callspec"):
        params = {k: (v.get("id") if isinstance(v, dict) else v) for k, v in item.callspec.params.items()}
        item_id = item_id.format(**params)
    return item_id, set(m.kwargs.get("needs", []))


def _missing(config, unit, needs: set[str]) -> set[str]:
    """What the bench lacks of `needs` for this unit: the tests it makes skip."""
    rig = _rig_for_collection(config)
    if rig is None:
        return needs or {"rig.toml"}
    have = rig.capabilities(unit)
    if config.getoption("--manual-power"):
        # Without the hub the operator is the switch, so docking is possible.
        have.add("hub_port")
    if config.getoption("--attended") or config.getoption("--manual-power"):
        have.add("attended")
    missing = needs - have
    if unit is None and needs & set(rig_config.PLATFORMS):
        missing |= needs & set(rig_config.PLATFORMS)
    return missing


def _not_covered(config, item) -> str | None:
    """Why pytest_runtest_setup skips this item as not_covered, or None when it runs."""
    item_id, needs = _item(item)
    if not item_id:
        return None
    unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
    only = config.getoption("--unit")
    if only and unit is not None and unit.name != only:
        return f"not run: --unit {only}"
    missing = _missing(config, unit, needs)
    if missing:
        return f"bench lacks: {', '.join(sorted(missing))}"
    return None


def pytest_runtest_setup(item):
    reason = _not_covered(item.config, item)
    if reason:
        item._hil_not_covered = reason
        pytest.skip(reason)
    # Before any of the item's own fixtures touch the unit. The session's first
    # item is set up together with _bench_config, so it meets the unit itself.
    failure = _setup_failure(item.config, item)
    if failure:
        pytest.fail(failure, pytrace=False)


@pytest.fixture(scope="session")
def hil_units(request):
    """units(item_id): the units this run tests under report item `item_id`, in run order.

    For tests whose units share one piece of work, as soak.long_log's share one
    log. The work then covers exactly the units whose own tests will run: the
    ones collected and selected, not left out by --unit, with what they need on
    this bench, and reached by the session's setup (pytest_runtest_setup).
    """
    def units(item_id: str) -> list:
        out, seen = [], set()
        for item in request.session.items:
            unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
            if (unit is None or unit.name in seen or _item(item)[0] != item_id
                    or _not_covered(request.config, item) or _setup_failure(request.config, item)):
                continue
            seen.add(unit.name)
            out.append(unit)
        return out
    return units


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    item_id, _ = _item(item)
    if not item_id:
        return
    col = item.config._hil_collector
    unit = item.callspec.params.get("unit") if hasattr(item, "callspec") else None
    who = unit.name if unit else "-"
    if rep.when == "setup" and rep.skipped:
        col.record(item_id, "not_covered", f"{who}: {getattr(item, '_hil_not_covered', 'skipped')}", unit=who)
    elif rep.failed:
        msg = str(rep.longrepr.reprcrash.message) if hasattr(rep.longrepr, "reprcrash") else str(rep.longrepr)
        col.record(item_id, "fail", f"{who}: {msg.splitlines()[0][:200] if msg else 'failed'}", unit=who)
    elif rep.when == "call" and rep.skipped:
        # A test that decides at run time it cannot check something has not
        # checked it.
        reason = rep.longrepr[2] if isinstance(rep.longrepr, tuple) else "skipped"
        col.record(item_id, "not_covered", f"{who}: {reason}", unit=who)
    elif rep.when == "call" and rep.passed:
        note = getattr(item, "_hil_note", None)
        col.record(item_id, "pass", f"{who}: {note}" if note else None, unit=who)


@pytest.fixture
def hil_note(request):
    """Attach a short observation (a version string, a rate) to this test's item."""
    def note(text: str):
        prev = getattr(request.node, "_hil_note", None)
        request.node._hil_note = f"{prev}; {text}" if prev else text
    return note


# The dock each platform's module string is read over (rig/btmode.py
# bench_routes): a Shimmer3R's USB, a Shimmer3's Base6 slot.
RADIO_ROUTE = {"shimmer3r": {"usb"}, "shimmer3": {"dock"}}


@pytest.fixture(scope="session", autouse=True)
def _bt_modules(request, _bench_config):
    """Each tested unit's Bluetooth module firmware, read over its dock once, before its first test.

    The report records it per unit as run.hardware.units[].radio_reported,
    beside the `radio` rig.toml gives the unit, so a report can be read against
    the module build later without notes kept by hand. A module can be
    re-flashed, and builds of one version differ a long way in Bluetooth
    throughput. A Shimmer3R names an Infineon test build from v1.01.027
    ("..., build=test_254"); a Shimmer3 gives its RN42 or RN4678 banner. A unit
    whose dock the bench cannot reach, or that does not answer, gets
    radio_unread with the reason instead; its tests run all the same.

    It follows _bench_config, so the radio is on and every unit is back from
    that fixture's reset, and like it runs before any test module opens a dock
    or Base6 port. Only a run that writes a report reads: an unbound run or an
    experiment would record nothing, so it does not spend the dock time.
    """
    cfg = request.config
    cfg._hil_radios = {}
    if not (cfg.getoption("--hil-report") and cfg.getoption("--candidate")) or os.environ.get("HIL_MATRIX"):
        return
    platform = request.getfixturevalue("candidate")["platform"]
    units = hil_report.tested_units(request.session.items, platform, cfg.getoption("--unit") or "")
    if not units:
        return
    from rig import throughput
    from rig.btmode import bench_routes
    access, _ = bench_routes(request.getfixturevalue("rig"))

    def read(unit):
        with access(unit) as d:
            return d.bt_version()

    def lacks(unit):
        if unit.name in cfg._hil_setup_failed:      # not worth another round of dock attempts
            return cfg._hil_setup_failed[unit.name]
        missing = _missing(cfg, unit, RADIO_ROUTE[unit.platform])
        return f"bench lacks: {', '.join(sorted(missing))}" if missing else None

    cfg._hil_radios = hil_report.read_radios(units, read, lacks)
    tr = cfg.pluginmanager.get_plugin("terminalreporter")
    for unit in units:
        got = cfg._hil_radios[unit.name]
        if "radio_reported" in got:
            mismatch, remark = throughput.radio_check(unit.radio, got["radio_reported"])
            # An RN42 banner spans two lines ("Ver 6.15 04/26/2013\n\r(c) Roving
            # Networks"). The report keeps it as sent; the terminal gets one line.
            line = f"{unit.name} Bluetooth module: {' '.join(got['radio_reported'].split())}"
            line += f" - {mismatch or remark}" if mismatch or remark else ""
        else:
            line = f"{unit.name} Bluetooth module not read: {got['radio_unread']}"
        if tr is None:
            print(f"hil: {line}")
            continue
        # The first test's path is still on the line; start a fresh one.
        if getattr(tr._tw, "width_of_current_line", 0):
            tr.write("\n")
        tr.write_line(f"hil: {line}")


def pytest_sessionfinish(session, exitstatus):
    cfg = session.config
    out = cfg.getoption("--hil-report")
    cand_path = cfg.getoption("--candidate")
    col = cfg._hil_collector
    if not col.items:
        return
    tr = cfg.pluginmanager.get_plugin("terminalreporter")
    if not (out and cand_path):
        if tr:
            tr.write_line("hil: no --candidate/--hil-report, so no report written "
                          "(an unbound run is not release evidence)")
        return
    if os.environ.get("HIL_MATRIX"):
        if tr:
            tr.write_line("hil: HIL_MATRIX is set - an experiment's rows are not release evidence, "
                          "so no report written")
        return
    if not getattr(cfg, "_hil_lock_state", None):
        # Another run may have shared the bench, and its results are not evidence.
        if tr:
            tr.write_line("hil: this run did not hold the bench lock, so no report written")
        return
    with open(cand_path, encoding="utf-8") as f:
        cand = json.load(f)
    rig = _rig_for_collection(cfg)
    rep = col.report(
        platform=cand["platform"], commit=cand["commit"],
        firmware_version=cand["firmware_version"],
        bench=rig.bench if rig else "unknown", operator=cfg.getoption("--operator"),
        extra={"markers": cfg.getoption("-m") or "",
               "units": [u.name for u in rig.units if not cfg.getoption("--unit") or u.name == cfg.getoption("--unit")]
               if rig else [],
               "unit_filter": cfg.getoption("--unit") or "",
               "interference": getattr(cfg, "_hil_interference", []),
               "bench_lock": cfg._hil_lock_state,
               "unit_config": ("each unit's own (--keep-unit-config)" if cfg.getoption("--keep-unit-config")
                               else rig_baseline.name(cand["platform"])
                               or "each unit's own (no baseline for this platform)"),
               "image_sha256": cand.get("image_sha256"), "host": os.environ.get("COMPUTERNAME", ""),
               "hardware": hil_report.hardware(
                   rig_host.describe(), rig.kit() if rig else {},
                   hil_report.tested_units(session.items, cand["platform"], cfg.getoption("--unit") or "")
                   if rig else [], getattr(cfg, "_hil_radios", {}))},
        waivers=cfg._hil_waivers,
    )
    path = hil_report.write(rep, Path(out))
    used = {r["id"] for r in rep["results"] if r.get("waiver")}
    for item, key in sorted(cfg._hil_waivers.items()):
        if tr and item.partition("@")[0] not in used:
            tr.write_line(f"hil: --waive {item}={key} not used: the item passed, was not run, or did not "
                          f"pass on a unit no waiver names")
    if tr:
        counts = {}
        for r in rep["results"]:
            counts[r["status"]] = counts.get(r["status"], 0) + 1
        tr.write_line(f"hil: report written to {path}  {counts}")
