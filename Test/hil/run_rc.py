#!/usr/bin/env python3
"""Test a release candidate on this bench: download, flash, run, report.

    python Test/hil/run_rc.py LogAndStream_Shimmer3R_v1.01.022
    python Test/hil/run_rc.py <tag> --tier smoke --upload       # attach the report to the pre-release
    python Test/hil/run_rc.py <tag> --no-flash                  # unit already runs the candidate
    python Test/hil/run_rc.py <tag> --tier release              # the candidate's platform's matrix

1. Downloads the image and build-info.json from the GitHub release with gh.
   Releases made before build-info.json existed get one synthesised from the
   tag, so older builds can be measured too (their report is still bound to
   the tag's commit).
2. Flashes every rig unit of the candidate's platform (rig.toml: flash method
   "dfu" by default, "swd" through the unit's own ST-Link), and confirms each
   reports the candidate's version.
3. Runs the tier with pytest, which writes hil-report-<bench>.json.
4. With --upload, attaches the report and the pytest log (as
   hil-log-<bench>.log) to the release.

Everything lands in Test/hil/out/<tag>/<time>/ (git-ignored), which is what
to archive alongside the report.

The run holds the PC's bench lock (rig/lock.py) from before the download to
the end, flashing included, and its pytest inherits it. It refuses to start
while another run holds the lock, whichever harness that run belongs to, or
while another program holds a port it needs. pytest runs unbuffered and its
output is passed on line by line as it comes, so a request to the operator
shows as it is made even when this script's own output is a pipe.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from hil_gate import normalise_version  # noqa: E402
from rig import config as rig_config  # noqa: E402
from rig import flash as rig_flash  # noqa: E402
from rig import lock as bench_lock  # noqa: E402
from rig import s3r_usb  # noqa: E402

REPOS = {"LogAndStream_Shimmer3R_v": ("shimmer3r", "ShimmerResearch/shimmer3r-firmware", "*.hex"),
         "LogAndStream_Shimmer3_v": ("shimmer3", "ShimmerResearch/shimmer3-firmware", "*.txt")}
# pytest's exit statuses for a session that ran to the end: all passed, or
# some tests failed.
PYTEST_FINISHED = (0, 1)


def gh(*args, **kw) -> str:
    return subprocess.run(["gh", *args], check=True, capture_output=True, text=True,
                          encoding="utf-8", **kw).stdout.strip()


def parse_tag(tag: str):
    for prefix, (platform, repo, pattern) in sorted(REPOS.items(), key=lambda kv: -len(kv[0])):
        if tag.startswith(prefix):
            return platform, repo, pattern, tag[len(prefix):]
    raise SystemExit(f"{tag}: not a Shimmer3 or Shimmer3R release tag")


def tag_commit(repo: str, tag: str) -> str:
    obj = json.loads(gh("api", f"repos/{repo}/git/ref/tags/{tag}"))["object"]
    while obj["type"] == "tag":
        obj = json.loads(gh("api", f"repos/{repo}/git/tags/{obj['sha']}"))["object"]
    return obj["sha"]


def fetch(tag: str, out: Path) -> tuple[dict, Path]:
    platform, repo, pattern, version = parse_tag(tag)
    gh("release", "download", tag, "-R", repo, "-p", pattern, "-D", str(out), "--clobber")
    images = sorted(out.glob(pattern))
    info_path = out / "build-info.json"
    # The report is bound to the commit in build-info.json, and the gate binds
    # the release to the commit its tag points at, so the two must agree.
    commit = tag_commit(repo, tag)
    # Only a release that has no build-info.json gets one synthesised. A
    # download that fails for any other reason (network, auth) stops the run:
    # going on would bind the report to metadata nobody read.
    assets = gh("release", "view", tag, "-R", repo, "--json", "assets", "-q", ".assets[].name").splitlines()
    if "build-info.json" in assets:
        gh("release", "download", tag, "-R", repo, "-p", "build-info.json", "-D", str(out), "--clobber")
        info = json.loads(info_path.read_text(encoding="utf-8"))
    else:
        if len(images) != 1:
            raise SystemExit(f"{tag}: no build-info.json, and {len(images)} {pattern} images "
                             f"on the release: cannot tell which to flash")
        info = {"schema": "shimmer-build-info/1", "platform": platform, "tag": tag,
                "firmware_version": version, "commit": commit,
                "image": images[0].name, "synthesised": True}
        info_path.write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    if info["platform"] != platform or normalise_version(info["firmware_version"]) != normalise_version(version):
        raise SystemExit(f"build-info.json does not match the tag: {info}")
    if str(info.get("commit", "")).lower() != commit:
        raise SystemExit(f"build-info.json names commit {info.get('commit')}, but {tag} points at {commit}")
    # The report needs a lowercase SHA (hil_report.validate_report): use the
    # tag's, which the API gives in lowercase, whatever case build-info.json had.
    info["commit"] = commit
    info_path.write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    # The image the release names: a Shimmer3R release with the boot stage
    # (DEV-699) carries two hex files, the combined image (what a unit is
    # flashed with) and the update image, and build-info.json says which is
    # which.
    named = info.get("image")
    if named:
        image = out / named
        if image not in images:
            raise SystemExit(f"build-info.json names {named}, which is not a {pattern} file on the release")
        return info, image
    if len(images) != 1:
        raise SystemExit(f"{tag}: build-info.json names no image, and the release has "
                         f"{len(images)} {pattern} files")
    return info, images[0]


def exit_status(pytest_rc: int, gate_rc: int, report: dict) -> int:
    """The runner's exit status.

    Nonzero when the report is unusable (the gate's 2), when a test failed, or
    when the report holds a failure nobody waived: each of those blocks the
    release. Not when this report alone leaves required items uncovered: the
    required list includes items a person signs off, so no bench report covers
    it alone, and the gate judges the reports attached to the candidate
    together.
    """
    if gate_rc == 2:
        return 2
    if pytest_rc:
        return pytest_rc
    if any(r["status"] == "fail" and not r.get("waiver") for r in report.get("results", [])):
        return 1
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("tag")
    ap.add_argument("--tier", default="smoke or fleet",
                    help="pytest -m expression (default: \"smoke or fleet\" - each platform runs its own; "
                         "\"release\" runs the candidate platform's matrix)")
    ap.add_argument("--rig", default=None)
    ap.add_argument("--no-flash", action="store_true", help="test what is on the units now")
    ap.add_argument("--manual-power", action="store_true",
                    help="the operator docks and undocks when prompted, instead of the hub; without a hub "
                         "and without this, the docking tests are reported not_covered")
    ap.add_argument("--attended", action="store_true",
                    help="someone is at the bench to handle units when asked: runs the items that need "
                         "hands, such as the Shimmer3 long log in --tier soak, which are otherwise "
                         "reported not_covered")
    ap.add_argument("--upload", action="store_true", help="attach the report to the GitHub release")
    ap.add_argument("--triage", action="store_true",
                    help="if anything did not pass, ask Claude to triage it (triage.py; costs model usage)")
    ap.add_argument("--waive", action="append", default=[], metavar="ITEM[@UNIT]=ISSUE",
                    help="accept a known failure or gap of ITEM under ISSUE, e.g. smoke.sd_log=ABC-123; "
                         "the key goes into the report and the gate shows it. ITEM@UNIT accepts it on "
                         "that unit only (repeatable)")
    ap.add_argument("pytest_args", nargs="*", help="extra pytest arguments, after --")
    a = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    rig = rig_config.load(a.rig)
    platform, repo, _, version = parse_tag(a.tag)
    # One run on this PC at a time, from here to the end: flashing holds ports
    # and the hub as much as the tests do.
    try:
        lock = bench_lock.BenchLock().acquire(f"run_rc.py {a.tag} ({rig.bench})")
    except bench_lock.BenchBusy as e:
        print(f"run_rc.py: {e}")
        return 4
    try:
        return _run(a, rig, lock, platform, repo, version)
    finally:
        lock.release()


def _run(a, rig, lock, platform: str, repo: str, version: str) -> int:
    units = rig.units_for(platform)
    if not units:
        print(f"rig {rig.bench} has no {platform} unit - nothing to test")
        return 1
    held = bench_lock.held_ports(bench_lock.bench_ports(rig, units))
    if held:
        print("run_rc.py: another program holds a port this run needs: " + "; ".join(held)
              + ". Close it (Consensys, a serial terminal, another test run) and start again.")
        return 4

    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    out = HERE / "out" / a.tag / stamp
    out.mkdir(parents=True, exist_ok=True)

    info, image = fetch(a.tag, out)
    print(f"candidate {a.tag}: commit {info['commit'][:12]}, image {image.name}")

    if not a.no_flash and platform == "shimmer3":
        if not rig.base6_serial:
            raise SystemExit("rig.toml names no Base6; Shimmer3 flashing goes through its slots")
        # As for Shimmer3R: a unit that cannot be flashed would still be tested,
        # on whatever it runs now, so refuse before flashing any of them.
        unflashable = [u.name for u in units if not u.base6_slot]
        if unflashable:
            raise SystemExit(f"{', '.join(unflashable)}: no base6_slot in rig.toml, so not flashable. Add it, "
                             "or test what the units run now with --no-flash.")
        from rig.base6 import Base6
        from rig.s3_flash import flash_slot
        from rig.s3_slots import locate
        # InfoMem backups live beside the run: the one copy of each unit's
        # configuration and calibration if a flash fails half way.
        with Base6(rig.base6_serial) as b6:
            # Each unit where it answers, not where rig.toml says: units put
            # back by hand have gone into each other's slots (rig/s3_slots.py).
            for line in locate(b6, units):
                print(line, flush=True)
            lost = [u.name for u in units if not u.base6_slot]
            if lost:
                raise SystemExit(f"{', '.join(lost)}: answers in no Base6 slot, and another unit is in its own, "
                                 "so it cannot be flashed. Dock it, or test what the units run now with --no-flash.")
            for u in units:
                print(f"{u.name}: flashing {image.name} through Base6 slot {u.base6_slot} ...", flush=True)
                flash_slot(b6, u.base6_slot, image, out / "infomem-backup", expect_version=version)
    elif not a.no_flash:
        if not rig.stm32_programmer:
            raise SystemExit("rig.toml names no stm32_programmer")
        # A unit that cannot be flashed would still be tested, on whatever it
        # runs now, so refuse before flashing any of them.
        unflashable = [u.name for u in units if not u.usb_serial]
        if unflashable:
            raise SystemExit(f"{', '.join(unflashable)}: no usb_serial in rig.toml, so not flashable. Add it, "
                             "or test what the units run now with --no-flash.")
        # USB DFU reaches the unit over USB, and the tests start from docked, so
        # a unit flashed that way must be docked before the run. Checked here,
        # rather than docked by the runner: the hub's control port belongs to
        # the pytest session that follows, which puts back whatever it switches.
        # A unit with its own ST-Link is not checked: SWD is the recovery route
        # for firmware too broken to come up on USB, and flash() still waits for
        # it on USB afterwards to read the version it now runs.
        undocked = [u for u in units if not rig.stlink_for(u) and not s3r_usb.cdc_port(u.usb_serial)]
        if undocked:
            how = "; ".join(f"{u.name}: " + (f"switch hub port {u.hub_port} on" if u.hub_port else "plug its USB-C in")
                            for u in undocked)
            raise SystemExit(f"not docked, so not flashable - dock them and run again ({how})")
        for u in units:
            stlink = rig.stlink_for(u)          # this unit's ST-Link, never another unit's
            method = "swd" if stlink else "dfu"
            print(f"{u.name}: flashing {image.name} by {method} ...", flush=True)
            v = rig_flash.flash(rig.stm32_programmer, image, u.usb_serial, method,
                                stlink, expect_version=version)
            print(f"{u.name}: now v{v.text}")

    report = out / f"hil-report-{rig.bench}.json"
    # A release report always runs the committed matrix, never an experiment's.
    os.environ.pop("HIL_MATRIX", None)
    cmd = [sys.executable, "-m", "pytest", str(HERE / "tests"), "-m", a.tier,
           "--rig", str(rig.path), "--candidate", str(out / "build-info.json"),
           "--hil-report", str(report), "-p", "no:cacheprovider", "-rA",
           *(["--manual-power"] if a.manual_power else []),
           *(["--attended"] if a.attended else []),
           *[f"--waive={w}" for w in a.waive], *a.pytest_args]
    log = out / "pytest.log"
    # The child inherits the lock (its token), and runs unbuffered: its stdout
    # is a pipe, and a request to the operator must not wait in a buffer, here
    # or there.
    env = {**lock.child_env(), "PYTHONUNBUFFERED": "1"}
    with open(log, "w", encoding="utf-8") as f:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, encoding="utf-8", errors="replace", env=env)
        for line in p.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            f.write(line)
        rc = p.wait()

    if not report.exists():
        print("no report was written")
        return rc or 1
    gate = subprocess.run([sys.executable, str(HERE / "hil_gate.py"), "--platform", platform,
                           "--commit", info["commit"], "--version", version,
                           "--required", str(HERE / "required" / f"{platform}.json"), str(report)],
                          capture_output=True, text=True, encoding="utf-8")
    print("\nThis report alone, against the required list:\n" + gate.stdout)
    if gate.returncode == 2:
        # The gate cannot read the report, so neither could the promote step.
        print(f"the gate cannot use this report, so it is not attached:\n{gate.stderr}")
        return 2
    # pytest's 1 is "some tests failed": the report records them, and that is
    # evidence. Anything higher - interrupted, an internal or usage error,
    # nothing collected - may have stopped the run part way, and a partial
    # report would look like a complete one, so it is not attached.
    if rc not in PYTEST_FINISHED:
        print(f"pytest stopped with exit status {rc}, so the run may not have finished: "
              f"the report is not attached. It is in {out}.")
        return rc

    triage_md = out / "triage.md"
    if a.triage:
        rep = json.loads(report.read_text(encoding="utf-8"))
        if any(r["status"] != "pass" for r in rep["results"]):
            print("\nAsking Claude to triage the items that did not pass ...", flush=True)
            subprocess.run([sys.executable, str(HERE / "triage.py"), str(out), "--rig", str(rig.path)])
        else:
            print("every item passed - no triage needed")

    # The log goes up under the bench's name, so two benches' logs do not
    # overwrite each other on the release. It does not match hil-report*.json,
    # so the gate never reads it as a report.
    attached = out / f"hil-log-{rig.bench}.log"
    shutil.copyfile(log, attached)
    if a.upload:
        gh("release", "upload", a.tag, str(report), str(attached), "-R", repo, "--clobber")
        print(f"attached {report.name} and {attached.name} to {repo} {a.tag}")
        if triage_md.exists():
            # Under the bench's name too, so one bench's triage never replaces another's.
            triage_attached = out / f"hil-triage-{rig.bench}.md"
            shutil.copyfile(triage_md, triage_attached)
            gh("release", "upload", a.tag, str(triage_attached), "-R", repo, "--clobber")
            print(f"attached {triage_attached.name} to {repo} {a.tag}")
    else:
        print(f"report: {report}\nattach with: gh release upload {a.tag} \"{report}\" \"{attached}\" -R {repo}")
    return exit_status(rc, gate.returncode, json.loads(report.read_text(encoding="utf-8")))


if __name__ == "__main__":
    sys.exit(main())
