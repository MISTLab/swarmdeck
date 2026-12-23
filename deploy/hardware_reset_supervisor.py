#!/usr/bin/env python3
"""Host-side hardware reset supervisor for real robots (e.g., aslan_0, botman_0).

Watches the shared ``SWARMDECK_SIM_RESET_DIR`` directory mounted into
``swarmdeck-server-1``, publishes a fresh ``supervisor.json`` heartbeat so
``POST /api/map/reset/{robot_id}`` and ``POST /api/map/reset`` are accepted,
and executes targeted onboard map resets over SSH by:

1. Writing ``/maps/reset/robots/<robot_id>/request.json`` inside the robot's
   ``onboard_peer_maps`` volume so ``peer.launch.py::reset_minimum`` claims the
   fenced ``map_epoch``.
2. Restarting the robot's active odometry container
   (``swarmdeck-<robot>-ultrafusion`` or ``swarmdeck-<robot>-slam``) and MGG
   container (``swarmdeck-<robot>-mgg``) together with
   ``swarmdeck-peer_mapping-1`` and ``swarmdeck-peer_mola_mapping-1`` (if
   running).
3. Waiting for ``/api/fleet`` to report the robot back online with
   ``peer_slam.robot_map_epoch >= map_epoch``.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import logging
import os
import re
import shlex
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

log = logging.getLogger("hardware_reset_supervisor")


def _atomic_json(path: Path, value: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.{uuid4().hex}.tmp")
    tmp.write_text(json.dumps(value, sort_keys=True))
    try:
        tmp.chmod(0o644)
    except OSError:
        pass
    os.replace(tmp, path)


def _read_json(path: Path) -> dict:
    try:
        value = json.loads(path.read_text())
    except (FileNotFoundError, OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _ensure_shared_dir(path: Path) -> None:
    path.mkdir(parents=True, exist_ok=True)
    try:
        path.chmod(0o777)
    except OSError:
        pass


@contextmanager
def _protocol_lock(directory: Path):
    lock_path = directory / "protocol.lock"
    fd = os.open(lock_path, os.O_RDONLY | os.O_CREAT, 0o666)
    try:
        os.chmod(lock_path, 0o666)
    except OSError:
        pass
    with os.fdopen(fd) as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)


def _http_get_json(url: str, timeout: float = 5.0) -> dict:
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _discover_mission_id(server_url: str, server_container: str) -> str | None:
    try:
        data = _http_get_json(
            f"{server_url}/api/autonomy/replicas/components", timeout=3.0
        )
        active = data.get("active_session_id")
        if isinstance(active, str) and active.strip():
            return active.strip()
    except Exception:
        pass
    try:
        out = subprocess.check_output(
            [
                "docker",
                "inspect",
                "-f",
                "{{range .Config.Env}}{{println .}}{{end}}",
                server_container,
            ],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=5.0,
        )
        for line in out.splitlines():
            if line.startswith("SWARMDECK_MISSION_ID="):
                val = line.split("=", 1)[1].strip()
                if val:
                    return val
    except Exception:
        pass
    return None


def _publish_heartbeat(root: Path, mission_id: str, robot_ids: list[str]) -> None:
    _atomic_json(
        root / "supervisor.json",
        {
            "version": 1,
            "mission_id": mission_id,
            "supported_robot_ids": list(robot_ids),
            "updated_at_ns": time.time_ns(),
        },
    )


def _write_robot_status(robot_dir: Path, payload: dict) -> None:
    payload = {**payload, "updated_at_ns": time.time_ns()}
    req_id = payload.get("request_id")
    if isinstance(req_id, str) and req_id:
        _atomic_json(robot_dir / "requests" / f"{req_id}.json", payload)
    _atomic_json(robot_dir / "status.json", payload)


_CONTAINER_SLUG_RE = re.compile(r"^[a-zA-Z][a-zA-Z0-9_-]*$")


def _restart_candidates(robot_id: str, ssh_host: str) -> list[str]:
    """Return candidate onboard mapping/odometry container names for a robot."""
    prefixes: list[str] = []
    robot_base = robot_id.rsplit("_", 1)[0] if "_" in robot_id else robot_id
    host_part = ssh_host.rsplit("@", 1)[-1].split(".", 1)[0]
    for raw in (robot_base, robot_id, host_part):
        slug = raw.strip().lower()
        if slug and _CONTAINER_SLUG_RE.match(slug) and slug not in prefixes:
            prefixes.append(slug)

    candidates: list[str] = []
    for prefix in prefixes:
        for suffix in ("ultrafusion", "slam", "mgg"):
            name = f"swarmdeck-{prefix}-{suffix}"
            if name not in candidates:
                candidates.append(name)
    for shared in ("swarmdeck-peer_mapping-1", "swarmdeck-peer_mola_mapping-1"):
        if shared not in candidates:
            candidates.append(shared)
    return candidates


def _remote_reset_robot(
    ssh_host: str,
    robot_id: str,
    request: dict,
    run_id: str | None,
    status_updater,
) -> None:
    req_json = json.dumps(request, sort_keys=True)
    # 1. Write /maps/reset/robots/<robot_id>/request.json inside onboard_peer_maps
    write_py = (
        "import pathlib, sys; "
        f"p = pathlib.Path('/maps/reset/robots/{robot_id}/request.json'); "
        "p.parent.mkdir(parents=True, exist_ok=True); "
        "p.write_text(sys.stdin.read())"
    )
    remote_write_cmd = (
        "if docker ps --format '{{.Names}}' | grep -qx swarmdeck-peer_mapping-1; then "
        f"docker exec -i swarmdeck-peer_mapping-1 python3 -c {shlex.quote(write_py)}; "
        "else "
        "VOL=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination \"/maps\"}}{{.Name}}{{end}}{{end}}' swarmdeck-peer_mapping-1 2>/dev/null || echo swarmdeck_onboard_peer_maps); "
        f'docker run --rm -i -v "$VOL:/maps" python:3.11-slim python3 -c {shlex.quote(write_py)}; '
        "fi"
    )
    proc = subprocess.run(
        [
            "ssh",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "BatchMode=yes",
            ssh_host,
            remote_write_cmd,
        ],
        input=req_json,
        text=True,
        capture_output=True,
        timeout=30,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"failed to write peer reset request on {ssh_host}: {proc.stderr.strip() or proc.stdout.strip()}"
        )

    status_updater("starting")

    # 2. Restart active odometry container + peer mapping + MGG containers
    candidates_str = " ".join(
        shlex.quote(name) for name in _restart_candidates(robot_id, ssh_host)
    )
    remote_restart_cmd = (
        "set -e; "
        "running=$(docker ps --format '{{.Names}}'); "
        "targets=''; "
        f"for c in {candidates_str}; do "
        '  if echo "$running" | grep -qx "$c"; then targets="$targets $c"; fi; '
        "done; "
        "if [ -z \"$targets\" ]; then echo 'no running mapping containers found' >&2; exit 1; fi; "
        'echo "Restarting:$targets"; '
        "docker restart $targets"
    )
    proc2 = subprocess.run(
        [
            "ssh",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "BatchMode=yes",
            ssh_host,
            remote_restart_cmd,
        ],
        text=True,
        capture_output=True,
        timeout=90,
    )
    if proc2.returncode != 0:
        raise RuntimeError(
            f"failed to restart containers on {ssh_host}: {proc2.stderr.strip() or proc2.stdout.strip()}"
        )
    log.info("Remote restart on %s succeeded: %s", ssh_host, proc2.stdout.strip())

    # 3. Publish source-reset ACK (mgg-status.json) so peer_mapping accepts the new epoch
    if run_id:
        now_ns = time.time_ns()
        ack_json = json.dumps(
            {
                "source_reset_run_id": run_id,
                "source_reset_stamp": {
                    "sec": int(now_ns // 1_000_000_000),
                    "nanosec": int(now_ns % 1_000_000_000),
                },
            },
            sort_keys=True,
        )
        write_ack_py = (
            "import pathlib, sys; "
            f"p = pathlib.Path('/maps/reset/robots/{robot_id}/mgg-status.json'); "
            "p.parent.mkdir(parents=True, exist_ok=True); "
            "p.write_text(sys.stdin.read())"
        )
        remote_ack_cmd = f"docker exec -i swarmdeck-peer_mapping-1 python3 -c {shlex.quote(write_ack_py)}"
        proc3 = subprocess.run(
            [
                "ssh",
                "-o",
                "ConnectTimeout=10",
                "-o",
                "BatchMode=yes",
                ssh_host,
                remote_ack_cmd,
            ],
            input=ack_json,
            text=True,
            capture_output=True,
            timeout=30,
        )
        if proc3.returncode != 0:
            raise RuntimeError(
                f"failed to write mgg-status.json ACK on {ssh_host}: {proc3.stderr.strip() or proc3.stdout.strip()}"
            )


def _wait_for_epoch(
    server_url: str,
    robot_id: str,
    target_epoch: int,
    root: Path,
    mission_id: str,
    robot_ids: list[str],
    timeout_s: float = 75.0,
) -> tuple[bool, str]:
    deadline = time.monotonic() + timeout_s
    last_hb = 0.0
    last_state = "robot not seen in /api/fleet"
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now - last_hb >= 2.5:
            _publish_heartbeat(root, mission_id, robot_ids)
            last_hb = now
        try:
            fleet = _http_get_json(f"{server_url}/api/fleet", timeout=3.0)
            robots = fleet.get("robots", fleet)
            entry = None
            if isinstance(robots, dict):
                entry = robots.get(robot_id)
            elif isinstance(robots, list):
                for item in robots:
                    if isinstance(item, dict) and item.get("robot_id") == robot_id:
                        entry = item
                        break
            if isinstance(entry, dict):
                online = bool(entry.get("online"))
                peer = entry.get("peer_slam") or {}
                epoch = int(peer.get("robot_map_epoch") or 0)
                last_state = (
                    f"online={online} robot_map_epoch={epoch} (target>={target_epoch})"
                )
                if online and epoch >= target_epoch:
                    return True, last_state
        except Exception as exc:
            last_state = f"fleet poll error: {exc}"
        time.sleep(1.0)
    return False, last_state


def _execute_robot_reset(
    root: Path,
    server_url: str,
    mission_id: str,
    robot_ids: list[str],
    robot_id: str,
    ssh_host: str,
    robot_dir: Path,
    request: dict,
    base: dict,
) -> None:
    req_id = base["request_id"]
    log.info(
        "Executing hardware reset for %s (host=%s, request_id=%s, map_epoch=%s)",
        robot_id,
        ssh_host,
        req_id,
        request.get("map_epoch"),
    )

    def update_phase(phase: str) -> None:
        _publish_heartbeat(root, mission_id, robot_ids)
        with _protocol_lock(robot_dir):
            _write_robot_status(robot_dir, {**base, "phase": phase, "ok": None})

    try:
        _remote_reset_robot(
            ssh_host, robot_id, request, base.get("run_id"), update_phase
        )
        update_phase("verifying")
        ok, detail = _wait_for_epoch(
            server_url=server_url,
            robot_id=robot_id,
            target_epoch=int(request.get("map_epoch") or 1),
            root=root,
            mission_id=mission_id,
            robot_ids=robot_ids,
        )
        with _protocol_lock(robot_dir):
            if ok:
                _write_robot_status(
                    robot_dir,
                    {**base, "phase": "done", "ok": True},
                )
                log.info("Reset done for %s (%s)", robot_id, detail)
            else:
                _write_robot_status(
                    robot_dir,
                    {
                        **base,
                        "phase": "failed",
                        "ok": False,
                        "error": f"verification timed out: {detail}",
                    },
                )
                log.error("Reset verification failed for %s: %s", robot_id, detail)
    except Exception as exc:
        log.exception("Reset failed for %s", robot_id)
        with _protocol_lock(robot_dir):
            _write_robot_status(
                robot_dir,
                {**base, "phase": "failed", "ok": False, "error": str(exc)},
            )


def _handle_robot_requests(
    root: Path,
    server_url: str,
    mission_id: str,
    robot_map: dict[str, str],
    in_flight: set[str] | None = None,
    in_flight_lock: threading.Lock | None = None,
) -> list[threading.Thread]:
    robot_ids = sorted(robot_map)
    started_threads: list[threading.Thread] = []
    for robot_id, ssh_host in robot_map.items():
        if in_flight is not None and in_flight_lock is not None:
            with in_flight_lock:
                if robot_id in in_flight:
                    continue
        robot_dir = root / "robots" / robot_id
        _ensure_shared_dir(robot_dir)
        _ensure_shared_dir(robot_dir / "requests")
        with _protocol_lock(robot_dir):
            request = _read_json(robot_dir / "request.json")
            status = _read_json(robot_dir / "status.json")
            req_id = request.get("request_id")
            if not isinstance(req_id, str) or not req_id:
                continue
            if status.get("request_id") == req_id and status.get("phase") in {
                "done",
                "failed",
            }:
                continue
            if request.get("mission_id") != mission_id:
                continue
            base = {
                "version": 1,
                "request_id": req_id,
                "robot_id": robot_id,
                "mission_id": mission_id,
                "map_epoch": request.get("map_epoch"),
                "requested_at_ns": request.get("requested_at_ns", time.time_ns()),
                "run_id": status.get("run_id"),
                "deadline_at_ns": time.time_ns() + 120_000_000_000,
            }
            _write_robot_status(robot_dir, {**base, "phase": "stopping", "ok": None})

        if in_flight is None or in_flight_lock is None:
            _execute_robot_reset(
                root,
                server_url,
                mission_id,
                robot_ids,
                robot_id,
                ssh_host,
                robot_dir,
                request,
                base,
            )
            continue

        with in_flight_lock:
            if robot_id in in_flight:
                continue
            in_flight.add(robot_id)

        def _worker(
            _rid=robot_id,
            _host=ssh_host,
            _rdir=robot_dir,
            _req=request,
            _base=base,
        ) -> None:
            try:
                _execute_robot_reset(
                    root,
                    server_url,
                    mission_id,
                    robot_ids,
                    _rid,
                    _host,
                    _rdir,
                    _req,
                    _base,
                )
            finally:
                with in_flight_lock:
                    in_flight.discard(_rid)

        thread = threading.Thread(target=_worker, name=f"reset-{robot_id}", daemon=True)
        thread.start()
        started_threads.append(thread)
    return started_threads


def _parse_robots(entries: list[str]) -> dict[str, str]:
    mapping: dict[str, str] = {}
    for entry in entries:
        if "=" not in entry:
            raise ValueError(f"Expected robot_id=ssh_host, got {entry!r}")
        rid, host = entry.split("=", 1)
        rid, host = rid.strip(), host.strip()
        if not rid or not host:
            raise ValueError(f"Invalid robot mapping {entry!r}")
        mapping[rid] = host
    return mapping


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--reset-dir",
        default="sessions/simulation-reset",
        help="Path to the shared reset directory mounted at SWARMDECK_SIM_RESET_DIR",
    )
    parser.add_argument(
        "--server-url",
        default="http://127.0.0.1:8080",
        help="SwarmDeck server base URL",
    )
    parser.add_argument(
        "--server-container",
        default="swarmdeck-server-1",
        help="Fallback Docker container name for mission ID inspection",
    )
    parser.add_argument(
        "--robot",
        action="append",
        default=[],
        help="Robot mapping robot_id=ssh_host (repeatable; defaults to aslan_0=aslan)",
    )
    parser.add_argument(
        "--heartbeat-interval",
        type=float,
        default=3.0,
        help="Seconds between supervisor.json heartbeats",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    robot_map = _parse_robots(args.robot or ["aslan_0=aslan"])
    robot_ids = sorted(robot_map)
    root = Path(args.reset_dir).resolve()
    _ensure_shared_dir(root)
    _ensure_shared_dir(root / "robots")
    for rid in robot_ids:
        _ensure_shared_dir(root / "robots" / rid)
        _ensure_shared_dir(root / "robots" / rid / "requests")

    log.info(
        "Starting hardware reset supervisor: reset_dir=%s server=%s robots=%s",
        root,
        args.server_url,
        robot_map,
    )

    mission_holder: dict[str, str | None] = {"mission_id": None}
    stop_event = threading.Event()

    def _heartbeat_loop() -> None:
        while not stop_event.is_set():
            try:
                discovered = _discover_mission_id(
                    args.server_url, args.server_container
                )
                if discovered:
                    if discovered != mission_holder["mission_id"]:
                        log.info("Active mission_id=%s", discovered)
                    mission_holder["mission_id"] = discovered
                mid = mission_holder["mission_id"]
                if mid:
                    _publish_heartbeat(root, mid, robot_ids)
            except Exception:
                log.exception("Heartbeat thread error")
            stop_event.wait(args.heartbeat_interval)

    hb_thread = threading.Thread(target=_heartbeat_loop, daemon=True)
    hb_thread.start()

    in_flight: set[str] = set()
    in_flight_lock = threading.Lock()

    try:
        while True:
            try:
                mid = mission_holder["mission_id"]
                if mid:
                    _handle_robot_requests(
                        root,
                        args.server_url,
                        mid,
                        robot_map,
                        in_flight=in_flight,
                        in_flight_lock=in_flight_lock,
                    )
            except Exception:
                log.exception("Supervisor loop error")
            time.sleep(0.5)
    except KeyboardInterrupt:
        log.info("Shutting down hardware reset supervisor")
        stop_event.set()
        return 0


if __name__ == "__main__":
    sys.exit(main())
