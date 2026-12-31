"""Read-only Linux/local-Docker run-9 CPU/RSS and MGG installation-age sampler.

Run on the Docker host. Explicit container names only; never starts/stops them.
CPU is interval usage (100% = one core); first observations have no CPU estimate.
MGG ages come only from actual-installation `mapping_age {...}` log markers:
authority age uses monotonic receipt->install; source age uses MGG's node clock
(ROS simulation time with use_sim_time, system time otherwise), matching stamps.
Missing markers are reported, never substituted with authority heartbeat age.
"""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time


def parse_age(line):
    if "mapping_age " not in line:
        return None
    try:
        value, _ = json.JSONDecoder().raw_decode(line.split("mapping_age ", 1)[1])
        if not isinstance(value.get("robot_id"), str):
            return None
        for field in ("authority_to_mgg_age_s", "source_to_mgg_age_s"):
            age = value[field]
            if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
                return None
        return value
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


class AgeLog:
    def __init__(self, path):
        self.path = Path(path)
        self.identity = None
        self.offset = 0

    def read(self):
        records = []
        with self.path.open() as stream:
            stat = os.fstat(stream.fileno())
            identity = (stat.st_dev, stat.st_ino)
            if self.identity is None:
                self.offset = stat.st_size
            elif self.identity != identity or stat.st_size < self.offset:
                self.offset = 0
            self.identity = identity
            stream.seek(self.offset)
            while line := stream.readline():
                if not line.endswith("\n"):
                    break
                self.offset = stream.tell()
                if (value := parse_age(line)) is not None:
                    records.append(value)
        return records


def process_sample(
    pid, previous, now, *, proc_root=Path("/proc"), ticks_per_s=None, page_size=None
):
    ticks_per_s = ticks_per_s or os.sysconf("SC_CLK_TCK")
    page_size = page_size or os.sysconf("SC_PAGE_SIZE")
    root = proc_root / str(pid)
    # comm may include spaces/parentheses: numeric fields begin after the last ')'.
    fields = (root / "stat").read_text().rsplit(")", 1)[1].split()
    ticks = int(fields[11]) + int(fields[12])
    start = int(fields[19])
    cpu = None
    if previous and previous[0] == start and now > previous[2]:
        cpu = 100.0 * (ticks - previous[1]) / ticks_per_s / (now - previous[2])
    peak = None
    for line in (root / "status").read_text().splitlines():
        if line.startswith("VmHWM:"):
            peak = int(line.split()[1]) * 1024
    return {
        "pid": pid,
        "start_ticks": start,
        "cpu_pct": cpu,
        "rss_bytes": int(fields[21]) * page_size,
        "peak_rss_bytes": peak,
        "nice": int(fields[16]),
        "command": (root / "cmdline")
        .read_bytes()
        .replace(b"\0", b" ")
        .decode(errors="replace")[:512],
    }, (start, ticks, now)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--container",
        action="append",
        required=True,
        help="explicit local mapping container name/ID; repeat for all peers",
    )
    parser.add_argument(
        "--log",
        action="append",
        required=True,
        type=Path,
        help="growing MGG log file; repeat for each robot",
    )
    parser.add_argument("--robots", nargs="+", default=[f"robot_{i}" for i in range(4)])
    parser.add_argument("--duration", type=float, default=300.0)
    parser.add_argument("--interval", type=float, default=1.0)
    args = parser.parse_args()
    if (
        args.duration <= 0
        or args.interval <= 0
        or not all(math.isfinite(v) for v in (args.duration, args.interval))
    ):
        parser.error("duration and interval must be finite and positive")
    logs = [AgeLog(path) for path in args.log]
    previous, seen, peaks = {}, set(), {}
    emit = lambda kind, **value: print(
        json.dumps(
            {"type": kind, "wall_time_s": time.time(), **value}, allow_nan=False
        ),
        flush=True,
    )
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            started = time.monotonic()
            current = {}
            for container in args.container:
                try:
                    output = subprocess.check_output(
                        [
                            "docker",
                            "--host",
                            "unix:///var/run/docker.sock",
                            "top",
                            container,
                            "-eo",
                            "pid",
                        ],
                        text=True,
                        stderr=subprocess.STDOUT,
                        timeout=10,
                    )
                    for line in output.splitlines()[1:]:
                        pid = int(line.strip())
                        key = (container, pid)
                        try:
                            sample, current[key] = process_sample(
                                pid, previous.get(key), time.monotonic()
                            )
                        except (OSError, ValueError, IndexError):
                            continue  # process exited between top and /proc reads
                        peaks[container] = max(
                            peaks.get(container, 0),
                            sample["peak_rss_bytes"] or sample["rss_bytes"],
                        )
                        emit("process", container=container, **sample)
                except (subprocess.SubprocessError, OSError, ValueError) as error:
                    emit("error", container=container, error=str(error))
            previous = current
            for log in logs:
                try:
                    for value in log.read():
                        seen.add(value["robot_id"])
                        emit("mapping_age", log=str(log.path), **value)
                except OSError as error:
                    emit("error", log=str(log.path), error=str(error))
            time.sleep(
                max(
                    0.0,
                    min(
                        end - time.monotonic(),
                        args.interval - (time.monotonic() - started),
                    ),
                )
            )
    except KeyboardInterrupt:
        pass
    finally:
        emit(
            "summary",
            missing_age_robots=sorted(set(args.robots) - seen),
            max_process_peak_rss_bytes=peaks,
        )


if __name__ == "__main__":
    main()
