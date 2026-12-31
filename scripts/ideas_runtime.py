"""Optional SSH bridge to the dedicated Benchbot simulation sandbox.

Only the station thread writes a trial. SSH supplies complete world poses,
never scores, observations from a browser, or physical-robot telemetry.
"""

from collections import deque
import json
import math
import subprocess
import threading
import time

import httpx


def command(action):
    if action not in {"observe", "launch", "stop"}:
        raise ValueError("Unknown simulator action")
    return [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=8",
        "-o",
        "ServerAliveInterval=5",
        "-o",
        "ServerAliveCountMax=2",
        "benchbot",
        "cd ~/workspaces/mist-ideas-study-v6 && python3 MIST-study-runtime.py "
        + action,
    ]


# Transport freshness bounds for a pretest, independent of mission rules.
FRESH = 2.0
FLEET_IDENTITY = "/api/fleet?identity_only=true"


class Runtime:
    def __init__(self, backend, validate_fleet, clock=time.monotonic):
        self.backend = backend
        self.validate_fleet = validate_fleet
        self.clock = clock
        self.guard = threading.RLock()
        self.done = threading.Event()
        self.reader = None
        self.busy = False
        self.paused = False
        self.failed = False
        self.fleet = self.latest = self.owner = None
        self.frames = deque(maxlen=512)
        self.sequence = 0
        self.threads = []

    def start(self):
        for task in (self.watch, self.probe):
            thread = threading.Thread(target=task, daemon=True)
            self.threads.append(thread)
            thread.start()

    def close(self):
        self.done.set()
        with self.guard:
            if self.reader is not None:
                self.reader.terminate()
        for t in self.threads:
            t.join(timeout=4)

    def probe(self):
        with httpx.Client(trust_env=False, timeout=2) as client:
            while not self.done.is_set():
                started = self.clock()
                try:
                    data = (
                        client.get(self.backend + FLEET_IDENTITY)
                        .raise_for_status()
                        .json()
                    )
                    # The response may already be stale when it arrives.
                    sample = (*self.validate_fleet(data), started)
                except (
                    httpx.HTTPError,
                    KeyError,
                    ValueError,
                    TypeError,
                    AttributeError,
                ):
                    sample = None
                with self.guard:
                    self.fleet = sample
                    if self.reader and self.reader.poll() is None:
                        try:
                            self.reader.stdin.write(b".")
                            self.reader.stdin.flush()
                        except (OSError, ValueError):
                            pass
                # Include network latency in the cadence. Keep failed probes
                # fail-closed and avoid a burst of retries on a slow backend.
                self.done.wait(max(0.2, 0.8 - (self.clock() - started)))

    def watch(self):
        while not self.done.is_set():
            try:
                with self.guard:
                    if self.done.is_set():
                        return
                    if self.busy or self.paused:
                        continue
                    proc = self.reader = subprocess.Popen(
                        command("observe"),
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL,
                    )
                with proc:
                    try:
                        for line in iter(lambda: proc.stdout.readline(4096), b""):
                            if self.done.is_set() or self.busy:
                                break
                            self.accept(json.loads(line))
                    finally:
                        if proc.poll() is None:
                            proc.terminate()
            except (OSError, ValueError, TypeError, KeyError, OverflowError):
                pass
            finally:
                with self.guard:
                    self.reader = self.latest = None
                self.done.wait(2)

    def accept(self, data):
        stamp = data["sim_s"]
        poses = data["poses"]
        owner = data["mission_id"]
        digest = data["config_sha256"]
        if (
            not isinstance(poses, dict)
            or not 1 <= len(poses) <= 6
            or not isinstance(owner, str)
            or not owner
            or not isinstance(digest, str)
            or len(digest) != 64
            or type(stamp) not in (float, int)
            or not math.isfinite(stamp)
            or stamp < 0
            or any(
                not isinstance(xy, list)
                or len(xy) != 2
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in xy)
                for xy in poses.values()
            )
        ):
            raise ValueError("Malformed world poses")
        with self.guard:
            if self.busy or self.paused:
                return
            if (
                self.latest
                and self.latest[1:3] == (owner, digest)
                and stamp == self.latest[3]
            ):
                return
            self.latest = (self.clock(), owner, digest, stamp, poses)
            self.sequence += 1
            self.frames.append((self.sequence, *self.latest))

    def state(self, meta):
        with self.guard:
            detail = "Waiting for ARGoS and the simulation fleet"
            if self.busy:
                detail = "Updating isolated simulation"
            elif self.failed:
                detail = "Simulator operation failed. Check Benchbot before retrying."
            elif self.paused:
                detail = "Simulation stopped"
            elif self.latest and self.fleet:
                received, owner, digest, _, poses = self.latest
                names, fleet_owner, verified = self.fleet
                if digest != meta["config_sha256"]:
                    detail = "Different scenario loaded. Launch this setup first."
                elif (
                    owner != fleet_owner
                    or names != set(poses)
                    or names != {f"robot_{i}" for i in range(meta["robots"])}
                ):
                    detail = "Waiting for matching mission and robot identities"
                elif self.clock() - min(received, verified) > FRESH:
                    detail = "Waiting for fresh simulator and fleet telemetry"
                else:
                    return dict(
                        ready=True,
                        busy=False,
                        detail="ARGoS fleet and scenario verified",
                    )
            return dict(ready=False, busy=self.busy, detail=detail)

    def access_status(self, meta, owner):
        """Classify transient transport loss separately from identity changes."""
        with self.guard:
            expected = {f"robot_{i}" for i in range(meta["robots"])}
            if self.latest:
                _, mission, digest, _, poses = self.latest
                if (
                    mission != owner
                    or digest != meta["config_sha256"]
                    or set(poses) != expected
                ):
                    return 409
            if self.fleet and self.fleet[:2] != (expected, owner):
                return 409
            return 200 if self.state(meta)["ready"] else 503

    def matches(self, meta, owner):
        return self.access_status(meta, owner) == 200

    def change(self, payload):
        with self.guard:
            if self.busy:
                raise ValueError("A simulator operation is already in progress")
            self.busy = True
            self.latest = self.fleet = None
            self.frames.clear()
            if self.reader:
                self.reader.terminate()

        def update():
            ok = False
            try:
                subprocess.run(
                    command("launch" if payload else "stop"),
                    input=payload or b"",
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=True,
                    timeout=420,
                )
                ok = True
            except (OSError, subprocess.SubprocessError):
                pass
            finally:
                with self.guard:
                    self.failed = not ok
                    self.paused = ok and not payload
                    self.busy = False

        threading.Thread(target=update, daemon=False).start()

    def begin(self, station):
        with self.guard:
            if not self.state(station.meta)["ready"]:
                raise ValueError(
                    "Wait for a verified simulation or launch this scenario"
                )
            self.owner = self.latest[1]
            self.cursor = self.sequence
            self.last_received = self.last_saved = None
            self.broken = False
            self.last_access = 200
            station.meta["simulator_mission_id"] = self.owner

    def collect(self, station):
        mission = station.mission
        deadline = station.started + station.meta["duration"]
        with self.guard:
            frames = [f for f in self.frames if f[0] > self.cursor]
            self.frames.clear()
            status = self.access_status(station.meta, self.owner)
            valid = status == 200
            if status != self.last_access:
                # Record only transitions. No credentials or raw fleet data.
                if valid:
                    reason = "recovered"
                elif status == 409:
                    reason = "identity_mismatch"
                elif not self.fleet:
                    reason = "fleet_unavailable"
                elif not self.latest:
                    reason = "reader_unavailable"
                elif self.clock() - self.fleet[2] > FRESH:
                    reason = "fleet_stale"
                else:
                    reason = "reader_stale"
        if status != self.last_access:
            station.append("simulator_access", {"status": status, "reason": reason})
            self.last_access = status
        if not valid:
            self.broken = True
        for seq, received, owner, digest, stamp, poses in frames:
            if seq != self.cursor + 1:
                self.broken = True
            self.cursor = seq
            if not station.started <= received <= deadline:
                continue
            if (
                digest != station.meta["config_sha256"]
                or owner != self.owner
                or set(poses) != {f"robot_{i}" for i in range(station.meta["robots"])}
            ):
                self.broken = True
                continue
            if (
                received
                - (
                    self.last_received
                    if self.last_received is not None
                    else station.started
                )
                > FRESH
            ):
                self.broken = True
            if not valid:
                continue
            if mission:
                try:
                    events = mission.observe(stamp, poses)
                except ValueError:
                    self.broken = True
                    continue
                for event in events:
                    station.append(
                        "decoy" if event["decoy"] else "package_found", event
                    )
            if self.last_saved is None or received - self.last_saved >= 1:
                station.append("world_poses", dict(sim_s=stamp, poses=poses))
                self.last_saved = received
            self.last_received = received
        if mission:
            mission.complete = (
                not self.broken
                and self.last_received is not None
                and 0 <= deadline - self.last_received <= FRESH
            )
            mission.interrupted = self.broken
