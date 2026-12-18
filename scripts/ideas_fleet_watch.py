"""Read-only Benchbot observer for the isolated fleet-gate soak."""

import argparse
import datetime
import json
import math
import re
import subprocess
import time
import urllib.request

TARGETS = {"mist-ideas-fleet-gate": 8280, "mist-ideas-soak-verification": 8180}
PROJECT = API = None
ROBOTS = [f"robot_{i}" for i in range(4)]
AUTONOMOUS_EXPLORATION_STATUSES = {"starting", "exploring", "waiting"}
SERVICES = [
    "peer0",
    "peer1",
    "peer2",
    "peer3",
    "mgg",
    "argos",
    "sim",
    "ui",
    "mapping",
    "server",
    "fast_livo2",
    "duck_detector",
    "mediamtx",
]


def docker(*args, binary=False):
    result = subprocess.run(
        ["docker", *args],
        capture_output=True,
        text=False,
        check=True,
        timeout=30,
    )
    if binary:
        return result.stdout
    data = result.stdout
    if args[0] == "logs":
        data += b"\n" + result.stderr
    return data.decode("utf-8", errors="replace")


def get_json(url):
    with urllib.request.urlopen(url, timeout=8) as response:
        return json.loads(response.read())


def fleet():
    return get_json(f"{API}/api/fleet").get("robots", [])


def check_services():
    names = [f"{PROJECT}-{service}-1" for service in SERVICES]
    rows = docker(
        "inspect",
        "--format",
        "{{.Name}}|{{.State.Status}}|{{.State.OOMKilled}}|{{.Id}}|{{.State.StartedAt}}|{{json .State}}",
        *names,
    ).splitlines()
    if len(rows) != len(names):
        raise RuntimeError(f"inspected {len(rows)}/{len(names)} containers")
    identities = {}
    for row in rows:
        name, status, oom, identity, started, state_json = row.split("|", 5)
        state = json.loads(state_json)
        health = (state.get("Health") or {}).get("Status", "none")
        if status != "running" or oom != "false" or health not in ("none", "healthy"):
            raise RuntimeError(f"container failure: {row}")
        identities[name.lstrip("/")] = (identity, started)
    if set(identities) != set(names):
        raise RuntimeError("wrong container names")
    return identities


def check_hls(robot_id):
    base = f"http://127.0.0.1:8888/{robot_id}/"
    master = docker(
        "exec", f"{PROJECT}-mediamtx-1", "wget", "-qO-", base + "index.m3u8"
    )
    variant = next(
        (
            line.strip()
            for line in master.splitlines()
            if line.strip().endswith(".m3u8") or ".m3u8?" in line
        ),
        None,
    )
    if not variant:
        raise RuntimeError(f"{robot_id} HLS master has no variant")
    playlist = docker("exec", f"{PROJECT}-mediamtx-1", "wget", "-qO-", base + variant)
    seq = re.search(r"#EXT-X-MEDIA-SEQUENCE:(\d+)", playlist)
    parts = re.findall(r'URI="([^"]+_part\d+\.mp4[^"]*)"', playlist)
    if not seq or not parts:
        raise RuntimeError(f"{robot_id} HLS playlist has no sequence or part")
    body = docker(
        "exec", f"{PROJECT}-mediamtx-1", "wget", "-qO-", base + parts[-1], binary=True
    )
    if not body:
        raise RuntimeError(f"{robot_id} HLS part is empty")
    return int(seq.group(1)), len(body)


def recent_logs(container, since="35s"):
    return docker("logs", "--since", since, container)


def parse_window(logs, pattern):
    found = {}
    for line in logs.splitlines():
        match = re.search(pattern, line)
        if match:
            found[match.group(1)] = match.groups()[1:]
    return found


def sample(previous, elapsed):
    if PROJECT is not None and verify_target(PROJECT) != API:
        raise RuntimeError("observer target changed")
    identities = check_services()
    if previous.setdefault("containers", identities) != identities:
        raise RuntimeError("service restarted or replaced during observation")
    current = fleet()
    by_id = {row.get("robot_id"): row for row in current}
    if len(current) != 4 or any(not by_id.get(rid, {}).get("online") for rid in ROBOTS):
        raise RuntimeError("four-robot online invariant failed")
    ages = {
        rid: by_id[rid].get("live_mapping", {}).get("telemetry_age_s", 99)
        for rid in ROBOTS
    }
    if any(
        type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= 3
        for age in ages.values()
    ):
        raise RuntimeError(f"mapping authority stale: {ages}")
    components = {
        by_id[rid].get("live_mapping", {}).get("component_id") for rid in ROBOTS
    }
    if not all(isinstance(c, str) and c for c in components):
        raise RuntimeError("missing component identity")
    media = {rid: check_hls(rid) for rid in ROBOTS}
    for rid, (sequence, _) in media.items():
        if rid in previous and sequence <= previous[rid]:
            raise RuntimeError(f"{rid} HLS sequence stalled at {sequence}")
        previous[rid] = sequence

    detector = recent_logs(f"{PROJECT}-duck_detector-1")
    gate = recent_logs(f"{PROJECT}-sim-1")
    rgbd = parse_window(
        gate,
        r"\[(robot_\d)\] ARGoS RGB-D bridge, 30s sample: frames=(\d+) "
        r"depth_payloads=(\d+) depth_subscribers=(\d+) depth_published=(\d+)",
    )
    infer = parse_window(
        gate,
        r"\[(robot_\d)\] simulator inference gate: grants=(\d+) "
        r"deferrals=(\d+) max_frame_age_ms=([\d.]+)",
    )
    window = {
        "elapsed_s": elapsed,
        "online": len(current),
        "exploration": {rid: by_id[rid].get("exploration_status") for rid in ROBOTS},
        "exploration_reasons": {
            rid: by_id[rid].get("exploration_reason") for rid in ROBOTS
        },
        "modes": {rid: by_id[rid].get("mode") for rid in ROBOTS},
        "map_components": len(components),
        "map_component_ids": sorted(components),
        "map_authority_age_s": ages,
        "hls": {
            rid: {"sequence": d[0], "part_bytes": d[1]} for rid, d in media.items()
        },
        "detector_200": len(re.findall(r'POST /detect HTTP/1\.1" 200', detector)),
        "detector_503": len(re.findall(r'POST /detect HTTP/1\.1" 503', detector)),
        "inference_gate_30s": infer,
        "rgbd_bridge_30s": rgbd,
    }
    print(json.dumps(window, sort_keys=True), flush=True)
    return window


def verify_target(project):
    """Require Compose ownership and the expected IPv4 loopback binding."""
    port = TARGETS[project]
    name = f"{project}-server-1"
    fmt = '{{index .Config.Labels "com.docker.compose.project"}}'
    if docker("inspect", "--format", fmt, name).strip() != project:
        raise RuntimeError("unexpected Compose project")
    bindings = docker("port", name, "8080/tcp").splitlines()
    if not {f"127.0.0.1:{port}", f"0.0.0.0:{port}"}.intersection(bindings):
        raise RuntimeError("unexpected server port")
    return f"http://127.0.0.1:{port}"


def peer_settings(project, expected):
    """Read only the closure setting, never log other container variables."""
    fmt = (
        '{{range .Config.Env}}{{if eq (index (split . "=") 0) '
        '"SWARMDECK_INTER_ROBOT_CLOSURES"}}{{println .}}{{end}}{{end}}'
    )
    pose_fmt = fmt.replace("SWARMDECK_INTER_ROBOT_CLOSURES", "SWARMDECK_ROBOT_POSES")
    pose = docker("inspect", "--format", pose_fmt, f"{project}-mgg-1").strip()
    if pose != "SWARMDECK_ROBOT_POSES=cslam":
        raise RuntimeError("C-SLAM observer requires cslam planner poses")
    values = {}
    for i in range(len(ROBOTS)):
        peer = f"{project}-peer{i}-1"
        raw = docker("inspect", "--format", fmt, peer).strip()
        key, _, value = raw.partition("=")
        value = value.strip().lower()
        if key != "SWARMDECK_INTER_ROBOT_CLOSURES" or value not in ("true", "false"):
            raise RuntimeError(f"missing or invalid closure configuration for {peer}")
        values[peer] = value
    if len(set(values.values())) != 1 or (expected and expected not in values.values()):
        raise RuntimeError(f"unexpected inter-robot closure settings: {values}")
    return values


def main(argv=None):
    global PROJECT, API
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", required=True, choices=sorted(TARGETS))
    parser.add_argument("--expect-closures", choices=("true", "false"))
    args = parser.parse_args(argv)
    project = args.project
    api = verify_target(project)
    settings = peer_settings(project, args.expect_closures)
    print(json.dumps({"peer_closures": settings}), flush=True)
    PROJECT, API = project, api
    print(f"Observing {PROJECT} at {API}", flush=True)
    deadline = time.monotonic() + 240
    while time.monotonic() < deadline:
        try:
            current = fleet()
            by_id = {row.get("robot_id"): row for row in current}
            if len(current) == 4 and all(
                by_id.get(rid, {}).get("online")
                and by_id[rid].get("live_mapping", {}).get("telemetry_age_s", 99) <= 3
                and by_id[rid].get("exploration_status") == "exploring"
                for rid in ROBOTS
            ):
                break
        except Exception:
            pass
        time.sleep(5)
    else:
        raise SystemExit("FAIL: four fresh online robots were not all exploring")

    start = time.monotonic()
    print(
        "READY " + datetime.datetime.now(datetime.timezone.utc).isoformat(), flush=True
    )
    previous = {}
    gaps = set()
    components = []
    exploration_counts = {rid: {} for rid in ROBOTS}
    while True:
        elapsed = time.monotonic() - start
        try:
            window = sample(previous, int(elapsed))
        except Exception as exc:
            raise SystemExit(f"FAIL at {int(elapsed)}s: {exc}")
        gaps.update(evidence_gaps(window))
        components.append(window["map_components"])
        for rid, status in window["exploration"].items():
            counts = exploration_counts[rid]
            counts[status or "missing"] = counts.get(status or "missing", 0) + 1
        if elapsed >= 900:
            break
        time.sleep(min(30, 900 - elapsed))
    if settings != peer_settings(project, args.expect_closures):
        raise SystemExit("INCOMPLETE: peer configuration changed")
    print(
        json.dumps(
            {
                "component_counts": components,
                "single_component_samples": components.count(1),
                "final_components": components[-1],
                "exploration_status_samples": exploration_counts,
            }
        ),
        flush=True,
    )
    if args.expect_closures == "true" and components[-1] != 1:
        gaps.add("final fleet map still split across components")
    print(
        "PASS: sampled service, fleet, mapping telemetry and HLS continuity", flush=True
    )
    if gaps:
        raise SystemExit("INCOMPLETE: " + ", ".join(sorted(gaps)))
    print(
        "All sampled exploration states and post-warmup RGB-D and gate windows present."
    )


def evidence_gaps(window):
    """Check explicitly requested observations, never infer motion or map fusion."""
    gaps = set()
    for rid in ROBOTS:
        if window["exploration"][rid] not in AUTONOMOUS_EXPLORATION_STATUSES:
            gaps.add(f"{rid} not autonomously exploring throughout")
        if window["elapsed_s"] < 35:
            continue
        rgbd = window["rgbd_bridge_30s"].get(rid)
        gate = window["inference_gate_30s"].get(rid)
        if not rgbd or int(rgbd[3]) == 0:
            gaps.add(f"{rid} missing depth publication evidence")
        if not gate or int(gate[0]) == 0:
            gaps.add(f"{rid} missing inference grant evidence")
    return gaps


if __name__ == "__main__":
    main()
