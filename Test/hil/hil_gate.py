#!/usr/bin/env python3
"""Release gate: decide whether a firmware release candidate may be made public.

A release candidate is a GitHub pre-release. Whoever tests it - a person
walking the sign-off with hil_signoff.py, or the hardware-in-the-loop rig -
attaches one or more test reports to it (hil-report*.json). This script reads
those reports together with the list of required items for the platform and
answers one question: is every required item covered, on exactly this commit
and version, with nothing failing?

    python hil_gate.py --platform shimmer3r --commit <sha> --version 1.01.022 \
        [--disposition hil-disposition-1.json ...] report1.json [report2.json ...]

Exit status 0 means the candidate may be promoted, 1 means it may not, 2 means
the inputs themselves are unusable. A Markdown summary is written to stdout
(or --summary FILE), suitable for a job summary and for the release notes.

The rules, which docs/SHIMMER3_TEST_PROCEDURE.md §10 states for humans:

  1. At least one report.
  2. Every report names this platform, this exact commit and this version.
     A report for another build is not evidence about this one, so a mismatch
     rejects the whole set rather than being skipped.
  3. A failed result blocks, wherever it appears, unless it carries a waiver -
     an issue key recording who accepted the failure and why - or a
     disposition clears it. A pass on one bench does not cancel a failure on
     another.

     A disposition (hil-disposition*.json, attached beside the reports) says
     why one failed result was not the firmware's fault: its cause class
     (bench, host or harness) and a reason. It clears the failure only when a
     later report from the same bench passes what failed: every unit that did
     not pass, or the item itself when the result names no units. A failure
     with no later pass, or a disposition of class firmware, still blocks:
     accepting those is a waiver's job. A cleared failure is not hidden; the
     summary lists it as failed, then passed, with its class and reason.
     Dispositions are checked as strictly as reports: one naming a report,
     item or class the gate does not know rejects the set.
  4. Every required item is covered: passed in some report, or waived.
     Reports may contain any number of other items; they are listed, not
     required. An unwaived not_covered is a gap, not a failure: it covers
     nothing, so it blocks only a required item no other report passes.

Standard library only, so it runs in CI and on a Windows desk alike.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

REPORT_SCHEMA = "shimmer-hil-report/1"
REQUIRED_SCHEMA = "shimmer-hil-required/1"
DISPOSITION_SCHEMA = "shimmer-hil-disposition/1"
PLATFORMS = ("shimmer3", "shimmer3r")
STATUSES = ("pass", "fail", "not_covered")
KINDS = ("manual", "automated")
# The causes a disposition may name. Only the first three clear a failure; a
# firmware cause can be recorded, and still needs a waiver.
CLASSES = ("bench", "host", "harness", "firmware")
CLEARING_CLASSES = ("bench", "host", "harness")
DISPOSITION_KEYS = {"report", "id", "class", "reason", "issue"}
# Always fullmatch(): with match(), "$" also matches before a final newline, so
# "ABC-123\n" would pass as an issue key.
WAIVER_RE = re.compile(r"[A-Z][A-Z0-9]+-[0-9]+")
SHA_RE = re.compile(r"[0-9a-f]{40}")

REQUIRED_DIR = Path(__file__).resolve().parent / "required"

# The summary goes into the release notes and the job summary, so anything a
# report supplied is escaped before it is written there.
_CONTROL = re.compile(r"[\x00-\x1f\x7f]+")
_MARKUP = re.compile(r"([\\`*_\[\]<>|])")


def md(value) -> str:
    """A report-supplied value made safe for one Markdown table cell or list
    item: control characters, newlines among them, become spaces, and the
    characters that start markup or end a cell are escaped."""
    return _MARKUP.sub(r"\\\1", _CONTROL.sub(" ", str(value)))


class InputError(Exception):
    """A report or requirement file that cannot be read as one."""


@dataclass
class Verdict:
    ok: bool
    problems: list[str] = field(default_factory=list)
    covered: dict[str, str] = field(default_factory=dict)   # id -> how
    extra: dict[str, str] = field(default_factory=dict)     # id -> status
    cleared: list[str] = field(default_factory=list)        # failed, then passed


def normalise_version(v: str) -> str:
    """'v1.01.022' and '1.01.022' are the same version."""
    return v.strip().lstrip("vV")


def load_json(path: Path) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as e:
        raise InputError(f"{path}: {e}") from e
    if not isinstance(data, dict):
        raise InputError(f"{path}: top level is not an object")
    return data


def load_required(platform: str, path: Path | None = None) -> list[dict]:
    path = path or REQUIRED_DIR / f"{platform}.json"
    data = load_json(path)
    if data.get("schema") != REQUIRED_SCHEMA:
        raise InputError(f"{path}: schema is not {REQUIRED_SCHEMA}")
    if data.get("platform") != platform:
        raise InputError(f"{path}: platform is {data.get('platform')!r}, not {platform!r}")
    items = data.get("items")
    if not isinstance(items, list) or not items:
        raise InputError(f"{path}: no items")
    if not all(isinstance(i, dict) for i in items):
        raise InputError(f"{path}: every item must be an object")
    ids = [i.get("id") for i in items]
    if not all(isinstance(i, str) and i for i in ids) or len(set(ids)) != len(ids):
        raise InputError(f"{path}: item ids must be unique non-empty strings")
    return items


def validate_report(name: str, rep: dict) -> list[str]:
    """Structural problems with one report. Empty list = well formed."""
    p = []
    if rep.get("schema") != REPORT_SCHEMA:
        p.append(f"{name}: schema is {rep.get('schema')!r}, expected {REPORT_SCHEMA!r}")
    if rep.get("kind") not in KINDS:
        p.append(f"{name}: kind must be one of {', '.join(KINDS)}")
    for key in ("platform", "commit", "firmware_version", "bench", "operator", "created"):
        if not isinstance(rep.get(key), str) or not rep.get(key):
            p.append(f"{name}: missing {key}")
    if isinstance(rep.get("commit"), str) and not SHA_RE.fullmatch(rep["commit"]):
        p.append(f"{name}: commit must be a full 40-character lowercase SHA")
    results = rep.get("results")
    if not isinstance(results, list):
        p.append(f"{name}: results must be a list")
        return p
    seen = set()
    for i, r in enumerate(results):
        where = f"{name}: results[{i}]"
        if not isinstance(r, dict):
            p.append(f"{where} is not an object")
            continue
        rid = r.get("id")
        if not isinstance(rid, str) or not rid:
            p.append(f"{where}: missing id")
            continue
        if rid in seen:
            p.append(f"{where}: duplicate id {rid}")
        seen.add(rid)
        if r.get("status") not in STATUSES:
            p.append(f"{where} ({rid}): status must be one of {', '.join(STATUSES)}")
        w = r.get("waiver")
        if w is not None and not (isinstance(w, str) and WAIVER_RE.fullmatch(w)):
            p.append(f"{where} ({rid}): waiver must be an issue key such as ABC-123")
    return p


def validate_disposition(name: str, disp: dict, reports: dict[str, dict]) -> list[str]:
    """Problems with one disposition file, read against the reports it names.
    Empty list = well formed. Called only once the reports are known good."""
    p = []
    if disp.get("schema") != DISPOSITION_SCHEMA:
        p.append(f"{name}: schema is {disp.get('schema')!r}, expected {DISPOSITION_SCHEMA!r}")
    for key in ("platform", "commit", "firmware_version", "operator", "created"):
        if not isinstance(disp.get(key), str) or not disp.get(key):
            p.append(f"{name}: missing {key}")
    if isinstance(disp.get("commit"), str) and not SHA_RE.fullmatch(disp["commit"]):
        p.append(f"{name}: commit must be a full 40-character lowercase SHA")
    entries = disp.get("dispositions")
    if not isinstance(entries, list) or not entries:
        p.append(f"{name}: dispositions must be a non-empty list")
        return p
    for i, d in enumerate(entries):
        where = f"{name}: dispositions[{i}]"
        if not isinstance(d, dict):
            p.append(f"{where} is not an object")
            continue
        unknown = sorted(set(d) - DISPOSITION_KEYS)
        if unknown:
            p.append(f"{where}: unknown field {', '.join(unknown)}")
        rname, rid = d.get("report"), d.get("id")
        if not isinstance(rname, str) or rname not in reports:
            p.append(f"{where}: report {rname!r} is not one of the reports given")
        elif not isinstance(rid, str) or not rid:
            p.append(f"{where}: missing id")
        else:
            result = next((r for r in reports[rname]["results"] if r["id"] == rid), None)
            if result is None:
                p.append(f"{where}: {rname} has no result {rid}")
            elif result["status"] != "fail":
                p.append(f"{where}: {rid} did not fail in {rname} ({result['status']})")
            elif result.get("waiver"):
                p.append(f"{where}: {rid} in {rname} is already waived ({result['waiver']})")
        if d.get("class") not in CLASSES:
            p.append(f"{where}: class must be one of {', '.join(CLASSES)}")
        if not isinstance(d.get("reason"), str) or not d["reason"].strip():
            p.append(f"{where}: missing reason")
        issue = d.get("issue")
        if issue is not None and not (isinstance(issue, str) and WAIVER_RE.fullmatch(issue)):
            p.append(f"{where}: issue must be an issue key such as ABC-123")
    return p


def parse_time(value: str) -> datetime | None:
    """A report's created time, or None if it has no zone or cannot be read:
    only times that compare can tell a later run from an earlier one."""
    try:
        t = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    return t if t.tzinfo else None


def later_passes(name: str, result: dict, reports: dict[str, dict]) -> list[str] | None:
    """The reports, later than `name` and from its bench, that between them pass
    what `result` failed: each unit that did not pass, or the item itself when
    the result names no units. None if they do not."""
    rep = reports[name]
    t0 = parse_time(rep["created"])
    if t0 is None:
        return None
    later = []
    for other, o in reports.items():
        t = parse_time(o["created"])
        if other != name and o["bench"] == rep["bench"] and t is not None and t > t0:
            r = next((r for r in o["results"] if r["id"] == result["id"]), None)
            if r is not None:
                later.append((t, other, r))
    later.sort(key=lambda x: x[0])
    units = result.get("units")
    need = {u for u, s in units.items() if s != "pass"} if isinstance(units, dict) else set()
    if need:
        # A unit seen passing in a later run counts even where that run's item
        # failed on another unit; that later failure blocks in its own right.
        used = []
        for _, other, r in later:
            got = {u for u in need if isinstance(r.get("units"), dict) and r["units"].get(u) == "pass"}
            if got:
                need -= got
                used.append(other)
        return used if not need else None
    # No units named, or every unit passed and the item failed anyway: there is
    # no unit to see pass again, so it takes a later pass of the item.
    used = [other for _, other, r in later if r["status"] == "pass"]
    return used[:1] or None


def evaluate(platform: str, commit: str, version: str,
             reports: dict[str, dict], required: list[dict],
             dispositions: dict[str, dict] | None = None) -> Verdict:
    v = Verdict(ok=False)
    dispositions = dispositions or {}
    commit = commit.strip().lower()
    version = normalise_version(version)

    if not reports:
        v.problems.append("No test reports are attached to this release candidate.")
        return v

    for name, rep in reports.items():
        v.problems += validate_report(name, rep)
    if v.problems:
        return v

    for name, rep in reports.items():
        if rep["platform"] != platform:
            v.problems.append(f"{name}: tests {rep['platform']}, not {platform}")
        if rep["commit"] != commit:
            v.problems.append(f"{name}: tests commit {rep['commit'][:12]}, "
                              f"but the candidate is {commit[:12]}")
        if normalise_version(rep["firmware_version"]) != version:
            v.problems.append(f"{name}: tests version {rep['firmware_version']}, "
                              f"but the candidate is {version}")
    if v.problems:
        return v

    # A disposition is about this build too, and two may not speak for one
    # failure: which of them would the release notes believe?
    disposed: dict[tuple[str, str], dict] = {}
    for name, disp in dispositions.items():
        problems = validate_disposition(name, disp, reports)
        v.problems += problems
        if problems:
            continue
        if disp["platform"] != platform:
            v.problems.append(f"{name}: is about {disp['platform']}, not {platform}")
        if disp["commit"] != commit:
            v.problems.append(f"{name}: is about commit {disp['commit'][:12]}, "
                              f"but the candidate is {commit[:12]}")
        if normalise_version(disp["firmware_version"]) != version:
            v.problems.append(f"{name}: is about version {disp['firmware_version']}, "
                              f"but the candidate is {version}")
        for d in disp["dispositions"]:
            key = (d["report"], d["id"])
            if key in disposed:
                v.problems.append(f"{name}: {d['id']} in {d['report']} already has a "
                                  f"disposition in {disposed[key]['file']}")
            disposed[key] = dict(d, file=name, operator=disp["operator"])
    if v.problems:
        return v

    passes: dict[str, list[str]] = {}
    cleared_by_item: dict[str, list[str]] = {}
    waivers: dict[str, list[str]] = {}
    for name, rep in reports.items():
        for r in rep["results"]:
            rid, status, waiver = r["id"], r["status"], r.get("waiver")
            if status == "fail" and not waiver:
                note = f" ({r['note']})" if r.get("note") else ""
                d = disposed.get((name, rid))
                if d is None:
                    v.problems.append(f"{rid}: FAILED in {name}{note}")
                else:
                    why = d["reason"] + (f"; {d['issue']}" if d.get("issue") else "")
                    said = f"{rid}: FAILED in {name}{note}; disposition: {d['class']} ({why})"
                    later = later_passes(name, r, reports)
                    if d["class"] not in CLEARING_CLASSES:
                        v.problems.append(f"{said} - a firmware failure needs a waiver")
                    elif later is None:
                        v.problems.append(f"{said}, but no later report from bench "
                                          f"{rep['bench']} passes it")
                    else:
                        v.cleared.append(f"{rid}: failed in {name}{note}, then passed in "
                                         f"{', '.join(later)}: {d['class']} ({why}); "
                                         f"disposition by {d['operator']} in {d['file']}")
                        cleared_by_item.setdefault(rid, []).append(
                            f"failed, then passed: {d['class']} ({why})")
            if status == "pass":
                passes.setdefault(rid, []).append(name)
            elif waiver:
                waivers.setdefault(rid, []).append(f"{status}, waived {waiver} in {name}")
            v.extra.setdefault(rid, status)

    for item in required:
        rid = item["id"]
        if rid in passes:
            v.covered[rid] = "pass (" + ", ".join(passes[rid]) + ")"
            if rid in cleared_by_item:
                v.covered[rid] += "; " + "; ".join(cleared_by_item[rid])
        elif rid in waivers:
            v.covered[rid] = "; ".join(waivers[rid])
        else:
            v.problems.append(f"{rid}: required but not covered - {item.get('title', '')}")

    for rid in list(v.extra):
        if rid in v.covered:
            del v.extra[rid]

    v.ok = not v.problems
    return v


def summary_markdown(platform: str, commit: str, version: str, reports: dict[str, dict],
                     required: list[dict], v: Verdict,
                     dispositions: dict[str, dict] | None = None) -> str:
    out = [f"### Release gate: {'PASSED' if v.ok else 'BLOCKED'}", "",
           f"`{platform}` v{normalise_version(version)} at `{commit[:12]}`", ""]
    if reports:
        out += ["| Report | Kind | Bench | Operator | Created |", "|---|---|---|---|---|"]
        for name, rep in reports.items():
            cells = [name] + [rep.get(k, "?") for k in ("kind", "bench", "operator", "created")]
            out.append("| " + " | ".join(md(c) for c in cells) + " |")
        out.append("")
    if dispositions:
        out += ["| Disposition | Operator | Created | Entries |", "|---|---|---|---|"]
        for name, disp in dispositions.items():
            n = disp.get("dispositions")
            cells = [name, disp.get("operator", "?"), disp.get("created", "?"),
                     len(n) if isinstance(n, list) else "?"]
            out.append("| " + " | ".join(md(c) for c in cells) + " |")
        out.append("")
    out += ["| Required item | Ref | Result |", "|---|---|---|"]
    for item in required:
        rid = item["id"]
        how = md(v.covered[rid]) if rid in v.covered else "**not covered**"
        out.append(f"| {item.get('title', rid)} (`{rid}`) | {item.get('ref', '')} | {how} |")
    if v.extra:
        n_pass = sum(1 for s in v.extra.values() if s == "pass")
        out += ["", f"Additional results: {len(v.extra)} ({n_pass} passed)."]
    if v.cleared:
        out += ["", "**Failed, then passed** (cleared by a disposition, not blocking):", ""]
        out += [f"- {md(c)}" for c in v.cleared]
    if v.problems:
        out += ["", "**Why it is blocked:**", ""] + [f"- {md(p)}" for p in v.problems]
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--platform", required=True, choices=PLATFORMS)
    ap.add_argument("--commit", required=True, help="full SHA the release tag points at")
    ap.add_argument("--version", required=True, help="firmware version, e.g. 1.01.022")
    ap.add_argument("--required", type=Path, help="override the required-items file")
    ap.add_argument("--summary", type=Path, help="write the Markdown summary here too")
    ap.add_argument("--disposition", type=Path, action="append", default=[],
                    help="a hil-disposition*.json file; repeat for more than one")
    ap.add_argument("reports", nargs="*", type=Path)
    a = ap.parse_args(argv)
    # The required items cite sections with '§'; a Windows pipe defaults to cp1252.
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    try:
        required = load_required(a.platform, a.required)
        # Reports are named by file name, so two with one name would leave one
        # of them unread.
        reports = {}
        for p in a.reports:
            if p.name in reports:
                raise InputError(f"{p}: another report is also named {p.name}")
            reports[p.name] = load_json(p)
        dispositions = {}
        for p in a.disposition:
            if p.name in dispositions or p.name in reports:
                raise InputError(f"{p}: another input is also named {p.name}")
            dispositions[p.name] = load_json(p)
    except InputError as e:
        print(f"hil_gate: {e}", file=sys.stderr)
        return 2

    v = evaluate(a.platform, a.commit, a.version, reports, required, dispositions)
    md = summary_markdown(a.platform, a.commit, a.version, reports, required, v, dispositions)
    sys.stdout.write(md)
    if a.summary:
        a.summary.write_text(md, encoding="utf-8")
    return 0 if v.ok else 1


if __name__ == "__main__":
    sys.exit(main())
