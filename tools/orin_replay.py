#!/usr/bin/env python3
"""Replay one robot's recorded inputs through its planning runners and qualify
the timing on an Orin (C5).

``python3 tools/orin_replay.py --manifest F --runner local=EXE [--runner ...]
--output F [--require-orin]`` runs every runner ``REPETITIONS`` times, each a
fresh process, as ``EXE --manifest F --component NAME --output FILE``: an argv
list, never a shell. ``--runner NAME='["EXE", "--opt", "VALUE"]'`` passes a
JSON argv list. The report's protocol, budgets and qualification rules are in
``docs/operations/orin-exploration-replay.md``.

Timing qualifies only on an Orin (``/proc/device-tree/model``) whose kernel,
CPU governor and power mode are readable, when every component the robot type
requires ran to completion within its budget over at least ``REPETITIONS``
repetitions of every scenario window. The legacy baseline never qualifies.
"""

from __future__ import annotations

import argparse
import json
import math
import platform
import re
import statistics
import subprocess
import sys
from pathlib import Path, PurePosixPath

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from tools.replay_bundle import sha256  # noqa: E402

MANIFEST_VERSION = 1
REPORT_VERSION = 1
REPETITIONS = 30
RUNNER_TIMEOUT_S = 3600.0
INPUT_KINDS = ("bag", "events", "map_product")
REQUIRED_COMPONENTS = {"ground": ("local",), "aerial": ("selector",)}
# component: (statistic, limit in ms), inclusive.
BUDGETS = {"local": ("p95_ms", 300.0), "selector": ("max_ms", 100.0)}
BASELINE_COMPONENTS = ("legacy",)
REQUIRED_TAGS = ("cold", "steady")
CYCLE_FIELDS = (
    "component",
    "measured_scope",
    "session_id",
    "input_seq",
    "sim_s",
    "map_revision",
    "duration_ms",
    "complete",
    "status",
    "output_digest",
)
RUNNER_BUILD_UNKNOWN = (
    "runners report their protocol version (runner_version), not the revision "
    "they were built from"
)
SUMMARY_FIELDS = ("summary", "component", "load_ms", "cycles", "failures")
# The host's filesystem root, a test seam.
HOST_ROOT = Path("/")
host_machine = platform.machine


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def _count(value) -> bool:
    return type(value) is int and value >= 0


def load_manifest(path: Path) -> dict:
    """The validated manifest v1 at ``path``, every input's hash verified."""
    manifest = json.loads(Path(path).read_text())
    _require(isinstance(manifest, dict), "manifest must be an object")
    missing = {
        "version",
        "run",
        "robot",
        "robot_type",
        "architecture",
        "session_id",
        "inputs",
        "config",
        "scenarios",
        "git",
    } - manifest.keys()
    _require(not missing, f"manifest lacks {sorted(missing)}")
    _require(
        type(manifest["version"]) is int and manifest["version"] == MANIFEST_VERSION,
        "unsupported manifest version",
    )
    _require(
        manifest["robot_type"] in REQUIRED_COMPONENTS,
        f"unknown robot_type {manifest['robot_type']!r}",
    )
    root = Path(path).resolve().parent
    _require(
        isinstance(manifest["inputs"], list) and manifest["inputs"],
        "manifest has no inputs",
    )
    for entry in manifest["inputs"]:
        _require(
            isinstance(entry, dict) and {"path", "sha256", "kind"} <= entry.keys(),
            "malformed manifest input",
        )
        name = entry["path"]
        _require(
            isinstance(name, str) and name and "\\" not in name,
            f"invalid input path {name!r}",
        )
        relative = PurePosixPath(name)
        _require(
            not relative.is_absolute() and ".." not in relative.parts,
            f"input path escapes the bundle: {name}",
        )
        _require(entry["kind"] in INPUT_KINDS, f"unknown input kind {entry['kind']!r}")
        _require(
            isinstance(entry["sha256"], str)
            and re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]),
            f"invalid sha256 for {name}",
        )
        file = root / relative
        for depth in range(1, len(relative.parts) + 1):
            _require(
                not (root / PurePosixPath(*relative.parts[:depth])).is_symlink(),
                f"input path escapes the bundle through a symlink: {name}",
            )
        _require(
            file.resolve().is_relative_to(root),
            f"input path escapes the bundle: {name}",
        )
        _require(file.is_file(), f"input is not a regular file: {name}")
        _require(sha256(file) == entry["sha256"], f"sha256 mismatch for {name}")
    _require(isinstance(manifest["scenarios"], list), "scenarios must be a list")
    for window in manifest["scenarios"]:
        _require(
            isinstance(window, dict)
            and isinstance(window.get("tag"), str)
            and _number(window.get("start_s"))
            and _number(window.get("end_s"))
            and window["start_s"] <= window["end_s"],
            f"invalid scenario window {window!r}",
        )
    return manifest


def read_runner_output(path: Path, component: str) -> tuple[list[dict], dict]:
    """A runner's cycle records and summary; any protocol violation raises
    ``ValueError``."""
    lines = Path(path).read_text().splitlines()
    _require(lines, f"{path}: no summary line")
    rows = []
    for number, line in enumerate(lines, 1):
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError as exc:
            raise ValueError(f"{path}:{number}: {exc}") from exc
    *records, summary = rows
    _require(
        isinstance(summary, dict) and summary.get("summary") is True,
        f"{path}: the last line is not a summary",
    )
    missing = set(SUMMARY_FIELDS) - summary.keys()
    _require(not missing, f"{path}: summary lacks {sorted(missing)}")
    _require(summary["component"] == component, f"{path}: summary component")
    _require(
        _number(summary["load_ms"]) and summary["load_ms"] >= 0, f"{path}: load_ms"
    )
    _require(
        isinstance(summary.get("runner_version"), str) and summary["runner_version"],
        f"{path}: runner_version",
    )
    _require(_count(summary["failures"]), f"{path}: failures")
    _require(
        _count(summary["cycles"]) and summary["cycles"] == len(records),
        f"{path}: summary counts {summary['cycles']} cycles, found {len(records)}",
    )
    scopes = set()
    for number, record in enumerate(records, 1):
        where = f"{path}:{number}"
        _require(isinstance(record, dict), f"{where}: record must be an object")
        _require(record.get("summary") is not True, f"{where}: summary before end")
        missing = set(CYCLE_FIELDS) - record.keys()
        _require(not missing, f"{where}: cycle lacks {sorted(missing)}")
        _require(record["component"] == component, f"{where}: component")
        scope = record["measured_scope"]
        _require(isinstance(scope, str) and scope, f"{where}: empty measured_scope")
        scopes.add(scope)
        _require(
            isinstance(record["session_id"], str) and record["session_id"],
            f"{where}: session_id",
        )
        _require(_count(record["input_seq"]), f"{where}: input_seq")
        _require(_number(record["sim_s"]), f"{where}: sim_s")
        _require(
            record["map_revision"] is None or _count(record["map_revision"]),
            f"{where}: map_revision",
        )
        _require(
            _number(record["duration_ms"]) and record["duration_ms"] >= 0,
            f"{where}: duration_ms",
        )
        _require(type(record["complete"]) is bool, f"{where}: complete")
        _require(
            isinstance(record["status"], str) and record["status"], f"{where}: status"
        )
        digest = record["output_digest"]
        _require(
            digest is None or (isinstance(digest, str) and digest),
            f"{where}: output_digest",
        )
    _require(len(scopes) <= 1, f"{path}: measured_scope changes between cycles")
    return records, summary


def nearest_rank(values, percentile: float):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, math.ceil(percentile / 100 * len(ordered)) - 1)]


def median(values):
    return statistics.median(values) if values else None


def timing(values) -> dict:
    return {
        "count": len(values),
        "median_ms": median(values),
        "p95_ms": nearest_rank(values, 95),
        "max_ms": max(values) if values else None,
    }


def _read(relative: str) -> str | None:
    try:
        return (HOST_ROOT / relative).read_text().strip("\0\n ")
    except (OSError, TypeError):
        # Some Jetson sysfs thermal files return no bytes while unavailable;
        # Python 3.10 TextIOWrapper surfaces that as TypeError.
        return None


def temperatures() -> dict | None:
    zones = {}
    for zone in sorted((HOST_ROOT / "sys/class/thermal").glob("thermal_zone*")):
        kind, temp = _read(f"{zone.relative_to(HOST_ROOT)}/type"), None
        try:
            temp = int(_read(f"{zone.relative_to(HOST_ROOT)}/temp") or "")
        except ValueError:
            pass
        if kind and temp is not None:
            zones[kind] = temp / 1000
    return zones or None


def host_info() -> dict:
    """Board, kernel, governor and power mode; null with a reason when
    unreadable, which leaves the report incomplete."""
    paths = sorted(
        (HOST_ROOT / "sys/devices/system/cpu").glob(
            "cpu[0-9]*/cpufreq/scaling_governor"
        )
    )
    governors = {
        path.parent.parent.name: _read(str(path.relative_to(HOST_ROOT))) or None
        for path in paths
    }
    if not governors or None in governors.values():
        governors = {}  # one unreadable CPU leaves the governor unknown
    status = _read("var/lib/nvpmodel/status")
    mode = re.search(r"pmode:(\S+)", status or "")
    info = {
        "board": _read("proc/device-tree/model") or None,
        "kernel": _read("proc/sys/kernel/osrelease") or None,
        "machine": host_machine(),
        "governor": (
            None
            if not governors
            else (
                next(iter(governors.values()))
                if len(set(governors.values())) == 1
                else governors
            )
        ),
        "power_mode": mode.group(1) if mode else None,
        "temperature_c": temperatures(),
    }
    reasons = {
        "board": "/proc/device-tree/model is unreadable",
        "kernel": "/proc/sys/kernel/osrelease is unreadable",
        "governor": "a cpufreq scaling_governor is missing or unreadable",
        "power_mode": "/var/lib/nvpmodel/status has no pmode",
        "temperature_c": "no readable thermal zone",
    }
    info["reasons"] = {k: v for k, v in reasons.items() if info[k] is None}
    info["complete"] = all(
        info[k] is not None for k in ("board", "kernel", "governor", "power_mode")
    )
    info["orin"] = bool(info["board"] and "Orin" in info["board"]) and (
        info["machine"] == "aarch64"
    )
    return info


def build_flags(argv: list[str]) -> dict:
    """The runner build's CMake flags, from its CMakeCache.txt when found."""
    exe = Path(argv[0])
    candidates = [parent / "CMakeCache.txt" for parent in list(exe.parents)[:3]]
    parts = exe.parts
    if "install" in parts:
        at = len(parts) - 1 - parts[::-1].index("install")
        if at + 1 < len(parts):
            candidates.append(
                Path(*parts[:at], "build", parts[at + 1], "CMakeCache.txt")
            )
    keys = (
        "CMAKE_BUILD_TYPE",
        "CMAKE_CXX_FLAGS",
        "CMAKE_CXX_FLAGS_RELEASE",
    )
    for cache in candidates:
        if cache.is_file():
            flags = {}
            for line in cache.read_text(errors="replace").splitlines():
                name, _, value = line.partition("=")
                name = name.split(":")[0]
                if name in keys:
                    flags[name] = value
            return {"cache": str(cache), "flags": flags, "reason": None}
    return {"cache": None, "flags": None, "reason": "no CMakeCache.txt for the runner"}


def swarmdeck_revision() -> str | None:
    try:
        done = subprocess.run(
            ["git", "-C", str(REPO), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return done.stdout.strip() or None if done.returncode == 0 else None


def _in_window(cycle: dict, window: dict) -> bool:
    session = window.get("session_id")
    return window["start_s"] <= cycle["sim_s"] <= window["end_s"] and (
        session is None or session == cycle["session_id"]
    )


def _budget_ok(stats: dict, budget) -> bool | None:
    if budget is None:
        return None
    value = stats[budget[0]]
    return value is not None and value <= budget[1]


def _component(name, argv, manifest_path, manifest, output, repetitions, run):
    """Run one component ``repetitions`` times (``run`` False: refused) and
    summarise it."""
    budget = BUDGETS.get(name)
    result = {
        "status": "unavailable",
        "reason": f"no runner given for component {name}",
        "runner": argv,
        "repetitions": 0,
        "outputs": [],
        "measured_scope": None,
        "runner_version": None,
        "budget": (
            None if budget is None else {"stat": budget[0], "limit_ms": budget[1]}
        ),
        "baseline": name in BASELINE_COMPONENTS,
        "failures": 0,
        "complete": False,
        "load_ms": {"count": 0, "median": None, "max": None},
        **timing([]),
        "within_budget": None,
        "scenarios": [],
        "build": None if argv is None else build_flags(argv),
    }
    if argv is None:
        return result
    if not run:
        result.update(status="not_run", reason="the host is not an Orin")
        return result
    runs_dir = output.parent / f"{output.stem}-runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    per_run, loads, versions = [], [], set()
    for repetition in range(repetitions):
        record_file = runs_dir / f"{name}-{repetition:03d}.jsonl"
        record_file.unlink(missing_ok=True)
        command = [
            *argv,
            "--manifest",
            str(manifest_path),
            "--component",
            name,
            "--output",
            str(record_file),
        ]
        try:
            done = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=RUNNER_TIMEOUT_S,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            result.update(status="failed", reason=f"runner did not run: {exc}")
            return result
        if done.returncode != 0:
            tail = done.stderr.strip()[-500:]
            result.update(
                status="failed",
                reason=f"runner exited {done.returncode} in repetition "
                f"{repetition}: {tail}",
            )
            return result
        if not record_file.is_file():
            result.update(status="failed", reason="runner wrote no output")
            return result
        cycles, summary = read_runner_output(record_file, name)
        result["outputs"].append(str(record_file))
        result["failures"] += summary["failures"]
        loads.append(summary["load_ms"])
        versions.add(summary["runner_version"])
        for cycle in cycles:
            scope = cycle["measured_scope"]
            _require(
                result["measured_scope"] in (None, scope),
                f"{name}: measured_scope changes between repetitions",
            )
            result["measured_scope"] = scope
        per_run.append(cycles)
    cycles = [cycle for run_cycles in per_run for cycle in run_cycles]
    if name == "selector":
        # These bookend records account for bag inputs, not selector cycles.
        result["excluded_records"] = {
            flag: sum(c.get(flag) is True for c in cycles)
            for flag in ("pre_session", "unfinished")
        }
        per_run = [
            [
                c
                for c in rc
                if not (c.get("pre_session") is True or c.get("unfinished") is True)
            ]
            for rc in per_run
        ]
        cycles = [c for rc in per_run for c in rc]
        incomplete = sum(not c["complete"] for c in cycles)
        result["incomplete_cycles"] = incomplete
        result["incomplete_share"] = incomplete / len(cycles) if cycles else None
    durations = [cycle["duration_ms"] for cycle in cycles]
    result.update(
        status="measured",
        reason=None,
        repetitions=repetitions,
        runner_version=sorted(versions)[0] if len(versions) == 1 else sorted(versions),
        complete=bool(cycles)
        and result["failures"] == 0
        and (name == "selector" or all(cycle["complete"] for cycle in cycles)),
        load_ms={
            "count": len(loads),
            "median": median(loads),
            "max": max(loads),
        },
        **timing(durations),
    )
    result["within_budget"] = _budget_ok(result, budget)
    for window in manifest["scenarios"]:
        inside = [[c for c in rc if _in_window(c, window)] for rc in per_run]
        stats = timing([c["duration_ms"] for rc in inside for c in rc])
        result["scenarios"].append(
            {
                "tag": window["tag"],
                "start_s": window["start_s"],
                "end_s": window["end_s"],
                "session_id": window.get("session_id"),
                "repetitions": sum(1 for rc in inside if rc),
                **stats,
                "within_budget": _budget_ok(stats, budget),
            }
        )
    return result


def _host_reasons(host) -> list[str]:
    reasons = []
    if not host["orin"]:
        reasons.append("host: not an Orin; x86 or other timing never qualifies")
    if not host["complete"]:
        reasons.append(f"host: unreadable {sorted(host['reasons'])}")
    return reasons


def _component_reasons(name, result, manifest, repetitions, host) -> list[str]:
    """Why ``name`` does not qualify; a host that does not qualify is a
    reason for every component."""
    reasons = _host_reasons(host)
    if result["status"] != "measured":
        return [*reasons, f"{name}: {result['status']}: {result['reason']}"]
    if result["baseline"]:
        reasons.append(f"{name}: a baseline component never qualifies")
    if not result["complete"]:
        reasons.append(f"{name}: incomplete cycles, runner failures or no cycles")
    if repetitions < REPETITIONS:
        reasons.append(f"{name}: {repetitions} repetitions, fewer than {REPETITIONS}")
    if result["budget"] is None:
        reasons.append(f"{name}: no timing budget")
    elif not result["within_budget"]:
        reasons.append(f"{name}: {result['budget']['stat']} over budget")
    tags = {window["tag"] for window in manifest["scenarios"]}
    for tag in REQUIRED_TAGS:
        if tag not in tags:
            reasons.append(f"{name}: the manifest has no {tag} scenario")
    for window in result["scenarios"]:
        label = f"{name}: {window['tag']} [{window['start_s']}, {window['end_s']}]"
        if window["repetitions"] < REPETITIONS:
            reasons.append(f"{label}: samples in {window['repetitions']} repetitions")
        elif result["budget"] is not None and not window["within_budget"]:
            reasons.append(f"{label}: over budget")
    return reasons


def run_replay(
    manifest: Path,
    runners: dict[str, list[str]],
    output: Path,
    require_orin: bool,
    *,
    repetitions: int = REPETITIONS,
) -> dict:
    """Run ``runners`` (component -> argv) over ``manifest``, write the report
    to ``output`` and return it. Protocol violations and tampered inputs raise
    ``ValueError``; runner failures leave the report unqualified."""
    manifest_path, output = Path(manifest).resolve(), Path(output)
    data = load_manifest(manifest_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    host = host_info()
    run = host["orin"] or not require_orin
    required = REQUIRED_COMPONENTS[data["robot_type"]]
    names = list(dict.fromkeys([*required, *runners]))
    components, reasons = {}, _host_reasons(host)
    for name in names:
        components[name] = _component(
            name, runners.get(name), manifest_path, data, output, repetitions, run
        )
        problems = _component_reasons(name, components[name], data, repetitions, host)
        components[name]["required"] = name in required
        components[name]["qualified"] = not problems
        components[name]["reasons"] = problems
        if name in required:
            reasons.extend(p for p in problems if p not in reasons)
    primary = components[required[0]]
    host["temperature_end_c"] = temperatures()
    report = {
        "version": REPORT_VERSION,
        "manifest": {
            "path": str(manifest_path),
            "sha256": sha256(manifest_path),
            **{
                key: data[key]
                for key in ("run", "robot", "robot_type", "architecture", "session_id")
            },
        },
        "inputs": [
            {key: entry[key] for key in ("path", "sha256", "kind")} | {"verified": True}
            for entry in data["inputs"]
        ],
        "host": host,
        "git": {
            "bundle": data["git"],
            "bundle_reasons": data.get("git_reasons", {}),
            "orchestrator_swarmdeck": swarmdeck_revision(),
            "runner_versions": {
                name: result["runner_version"]
                for name, result in components.items()
                if result["runner_version"] is not None
            },
            "runner_build_sha": None,
            "reasons": {"runner_build_sha": RUNNER_BUILD_UNKNOWN},
        },
        "repetitions": repetitions,
        "required_components": list(required),
        "component": required[0],
        "median_ms": primary["median_ms"],
        "p95_ms": primary["p95_ms"],
        "max_ms": primary["max_ms"],
        "components": components,
        "qualified": not reasons,
        "reasons": reasons,
    }
    output.write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


def parse_runner(value: str) -> tuple[str, list[str]]:
    """``NAME=EXE`` (one path, never split) or ``NAME=["EXE", "ARG", ...]``."""
    name, sep, command = value.partition("=")
    if not sep or not name or not command:
        raise argparse.ArgumentTypeError(f"expected NAME=EXE, got {value!r}")
    if command.startswith("["):
        argv = json.loads(command)
        if not (
            isinstance(argv, list)
            and argv
            and all(isinstance(a, str) and a for a in argv)
        ):
            raise argparse.ArgumentTypeError(f"invalid argv list for {name}")
        return name, argv
    return name, [command]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--runner", type=parse_runner, action="append", default=[])
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-orin", action="store_true")
    parser.add_argument("--repetitions", type=int, default=REPETITIONS)
    args = parser.parse_args(argv)
    runners = dict(args.runner)
    if len(runners) != len(args.runner):
        parser.error("a component is given more than one runner")
    report = run_replay(
        args.manifest,
        runners,
        args.output,
        args.require_orin,
        repetitions=max(1, args.repetitions),
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("component", "p95_ms", "max_ms", "qualified", "reasons")
            }
        )
    )
    return 0 if report["qualified"] or not args.require_orin else 1


if __name__ == "__main__":
    raise SystemExit(main())
