"""Loopback-only, single operator station for synthetic SwarmDeck pretests."""

import argparse
import hashlib
import json
import math
import os
import re
import secrets
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

from ideas_session import build
from ideas_clock import sample
from ideas_review import export_csv


def encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


class RoleDenied(PermissionError):
    """Authorization failure, distinct from storage permission errors."""


def publish(path, payload):
    """Make one complete artifact visible without replacing any existing file."""
    temp = path.with_name(f".{path.name}.{uuid.uuid4()}.tmp")
    with temp.open("xb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    try:
        # Windows rename refuses existing destinations. POSIX rename replaces them.
        if os.name == "nt":
            os.rename(temp, path)
        else:
            os.link(temp, path)
    finally:
        temp.unlink(missing_ok=True)
    if path.read_bytes() != payload:
        raise OSError("Published bytes differ")


class Station:
    def __init__(self, directory, clock=time.monotonic, eye_host=None):
        self.eye_host = eye_host
        self.directory = directory
        self.clock = clock
        self.phase = "idle"
        self.key = secrets.token_urlsafe()
        self.operator = None
        self.events = []

    def prepare(self, data):
        if self.phase not in ("idle", "ended"):
            raise ValueError("active trial")
        code = data["participant"]
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", code):
            raise ValueError("participant code")
        duration = data["duration"]
        if type(duration) is not int or duration <= 0 or duration > 86400:
            raise ValueError("duration in seconds")
        for k in ("robots", "layout", "seed"):
            if type(data[k]) is not int:
                raise ValueError(k)
        if any(type(data[k]) not in (int, float) for k in ("width", "depth")):
            raise ValueError("dimensions")
        settings = dict(
            mode=data.get("mode", "inherit"),
            battery=data.get("battery"),
            drain=data.get("drain", 0),
            fault=data.get("fault"),
            at=data.get("at", 0),
            recovery=data.get("recovery", 0),
            points=data.get("points"),
            finish=data.get("finish", "timer"),
            eye=data.get("eye", bool(self.eye_host)),
        )
        if settings["mode"] not in ("inherit", "known", "disabled") or settings[
            "finish"
        ] not in ("timer", "all"):
            raise ValueError("invalid mode")
        if type(settings["eye"]) is not bool or (settings["eye"] and not self.eye_host):
            raise ValueError("clock host unavailable")
        for field, high in (("battery", 100), ("drain", 100), ("points", 10000)):
            val = settings[field]
            if val is None and field != "drain":
                continue
            if type(val) is not int or not 0 <= val <= high:
                raise ValueError(field)
        if settings["battery"] is None and settings["drain"]:
            raise ValueError("initial charge required")
        if not 1 <= data["robots"] <= 6:
            raise ValueError("fleet")
        if settings["fault"] is not None:
            if settings["fault"] not in [f"robot_{i}" for i in range(data["robots"])]:
                raise ValueError("fault robot")
            a, b = settings["at"], settings["recovery"]
            if type(a) is not int or type(b) is not int or not 0 <= a < b <= duration:
                raise ValueError("fault interval")
        else:
            settings["at"] = settings["recovery"] = 0
        count = data.get("count", 10)
        if not count and settings["finish"] == "all":
            raise ValueError("targets required")
        uid = str(uuid.uuid4())
        out = self.directory / uid
        cfg = build(
            out,
            data["layout"],
            data["robots"],
            data["width"],
            data["depth"],
            data["seed"],
            furnished=data.get("furnished", True),
            count=count,
            model=data.get("model", "mixed"),
            positions=data.get("positions"),
        )
        geometry = json.loads((out / "routes.json").read_text())
        meta = dict(
            geometry=geometry,
            settings=settings,
            participant=code,
            id=uid,
            duration=duration,
            seed=cfg["seed"],
            layout=cfg["map"]["ideas"],
            robots=cfg["fleet"]["robot_count"],
            config_sha256=hashlib.sha256(
                (out / "session.yaml").read_bytes()
            ).hexdigest(),
        )
        self.prepared = encode(meta)
        publish(out / "metadata.json", self.prepared)
        self.out, self.meta = out, meta
        self.confirmed = set()
        self.transitions = []
        if settings["fault"]:
            self.transitions.extend(
                [(settings["at"], "fault_start"), (settings["recovery"], "fault_end")]
            )
        if settings["battery"] is not None and settings["drain"]:
            self.transitions.append(
                (60 * settings["battery"] / settings["drain"], "battery_empty")
            )
        self.transitions.sort()
        self.operator = secrets.token_urlsafe()
        self.delivery = "untracked"
        self.receipt = None
        self.phase, self.events, self.receipts = "ready", [], {}
        return {
            "id": uid,
            "operator": self.operator,
            "scenario": str(out / "session.yaml"),
        }

    def append(self, kind, data=None):
        event = dict(
            seq=len(self.events),
            ms=(self.clock() - self.started) * 1000,
            utc=time.time_ns() // 1000000,
            kind=kind,
            data=data,
        )
        with (self.out / "events.jsonl").open("ab") as stream:
            stream.write(encode(event) + b"\n")
            stream.flush()
            os.fsync(stream.fileno())
        self.events.append(event)

    def expire(self):
        if self.phase != "running":
            return
        elapsed = self.clock() - self.started
        while self.transitions and self.transitions[0][0] <= min(
            elapsed, self.meta["duration"]
        ):
            scheduled, kind = self.transitions.pop(0)
            self.append(kind, {"scheduled_s": scheduled})
        if elapsed >= self.meta["duration"]:
            self.stop("timeout")

    def display(self):
        settings = self.meta["settings"]
        if self.phase == "ended":
            return {"scoreboard": self.meta["result"]}
        if self.phase != "running":
            return {}
        elapsed = self.clock() - self.started
        charge = settings["battery"]
        if charge is not None:
            charge = max(0, charge - elapsed * settings["drain"] / 60)
        failure = (
            settings["fault"]
            if settings["at"] <= elapsed < settings["recovery"]
            else None
        )
        return dict(mode=settings["mode"], charge=charge, fault=failure)

    def check_inputs(self):
        if (self.out / "metadata.json").read_bytes() != self.prepared:
            raise ValueError("Prepared metadata changed")
        if (
            hashlib.sha256((self.out / "session.yaml").read_bytes()).hexdigest()
            != self.meta["config_sha256"]
        ):
            raise ValueError("Prepared configuration changed")

    def stop(self, reason):
        self.phase = "finalizing"
        try:
            self.finalize(reason)
        except Exception:
            self.phase = "error"
            raise
        self.phase = "ended"

    def finalize(self, reason):
        points = self.meta["settings"]["points"]
        self.meta["result"] = dict(
            confirmed=len(self.confirmed),
            score=None if points is None else points * len(self.confirmed),
        )
        self.append("stop", reason)
        if self.meta["settings"]["eye"]:
            start = self.meta["smart_eye"]
            if (self.out / "clock.json").read_bytes() != encode(start):
                raise ValueError("Start clock changed")
            try:
                end = sample(self.eye_host)
            except (OSError, ValueError):
                self.meta["smart_eye_end"] = {"available": False}
            else:
                self.meta["smart_eye_end"] = end
                self.meta["smart_eye_offset_change_ns"] = (
                    end["remote_minus_local_ns"] - start["remote_minus_local_ns"]
                )
                self.meta["smart_eye_offset_change_bounds_ns"] = [
                    end["remote_minus_local_min_ns"]
                    - start["remote_minus_local_max_ns"],
                    end["remote_minus_local_max_ns"]
                    - start["remote_minus_local_min_ns"],
                ]
        self.check_inputs()
        with (self.out / "events.jsonl").open("rb") as journal:
            for event in self.events:
                if journal.readline() != encode(event) + b"\n":
                    raise ValueError("Journal does not match trial")
            if journal.read(1):
                raise ValueError("Trailing journal data")
        if self.delivery == "pending":
            self.meta["delivery_required"] = True
        body = encode(dict(self.meta, events=self.events))
        envelope = dict(body=body.decode(), sha256=hashlib.sha256(body).hexdigest())
        recording = self.out / "recording.json"
        if recording.exists():
            raise FileExistsError(recording)
        publish(self.out / "events.csv", export_csv(envelope).encode("utf-8-sig"))
        publish(recording, encode(envelope))
        self.export = envelope

    def handle(self, path, data, admin):
        self.expire()
        if path == "/status":
            if (
                not admin
                and self.phase in ("ready", "running")
                and data.get("receipt_version") == 1
            ):
                self.delivery = "pending"
            remaining = 0
            if self.phase == "running":
                remaining = math.ceil(
                    self.meta["duration"] - (self.clock() - self.started)
                )
            extra = self.display() if self.phase in ("running", "ended") else {}
            if admin:
                extra["clockAvailable"] = bool(self.eye_host)
                if self.phase != "idle":
                    extra["delivery"] = self.delivery
                    extra["geometry"] = self.meta["geometry"]
                    extra["objects"] = self.meta["layout"]["objects"]
                    extra["confirmed"] = sorted(self.confirmed)
            return dict(
                phase=self.phase,
                remaining=max(0, remaining),
                **extra,
                id=self.meta["id"] if self.phase != "idle" else None,
            )
        if path == "/receipt":
            if admin:
                raise RoleDenied()
            if self.phase != "ended" or self.delivery == "untracked":
                raise ValueError("Unexpected receipt")
            if (
                set(data) != {"id", "queued", "acknowledged", "failed"}
                or data["id"] != self.meta["id"]
                or type(data["failed"]) is not bool
                or type(data["queued"]) is not int
                or type(data["acknowledged"]) is not int
                or not 0 <= data["acknowledged"] <= data["queued"] < 2**53
            ):
                raise ValueError("Invalid receipt")
            if self.receipt is None:
                matched = not data["failed"] and data["queued"] == data[
                    "acknowledged"
                ] == len(self.receipts)
                publish(
                    self.out / "delivery.json",
                    encode(dict(data, recording_sha256=self.export["sha256"])),
                )
                self.receipt = data.copy()
                self.delivery = "matched" if matched else "incomplete"
            elif data != self.receipt:
                raise ValueError("Conflicting receipt")
            return {"matched": self.delivery == "matched"}
        if path == "/event" and not admin:
            if set(data) != {"seq", "kind", "data", "utc", "ms"}:
                raise ValueError("event fields")
            if (
                type(data["utc"]) is not int
                or type(data["ms"]) not in (int, float)
                or not math.isfinite(data["ms"])
                or data["ms"] < 0
            ):
                raise ValueError("client timestamps")
            seq = data["seq"]
            if type(seq) is not int:
                raise ValueError("sequence")
            if seq in self.receipts and json.dumps(
                self.receipts[seq], sort_keys=True
            ) == json.dumps(data, sort_keys=True):
                return {"ack": seq}
            if self.phase != "running" or seq != len(self.receipts):
                raise ValueError("inactive or out of sequence")
            kind = data["kind"]
            if kind not in (
                "selection",
                "robot_switch",
                "goal_toggle",
                "goal_request_2d",
                "capture_start",
                "capture_error",
                "capture_interrupted",
                "goal_blocked_2d",
                "detection_review",
            ):
                raise ValueError("event kind")
            payload = data["data"]
            robots = {f"robot_{i}" for i in range(self.meta["robots"])}
            if not isinstance(payload, dict):
                raise ValueError("event payload")
            if kind == "detection_review":
                if payload["action"] not in (
                    "open",
                    "accept",
                    "ignore",
                    "merge",
                    "forget",
                ):
                    raise ValueError("review action")
                if not all(
                    isinstance(payload[k], str) and 0 < len(payload[k]) <= 256
                    for k in ("proposal", "label")
                ):
                    raise ValueError("review identifier")
                if (
                    not isinstance(payload["robots"], list)
                    or not set(payload["robots"]) <= robots
                ):
                    raise ValueError("review robots")
                if not all(
                    type(payload[k]) in (int, float) and math.isfinite(payload[k])
                    for k in ("x", "y", "confidence")
                ):
                    raise ValueError("review coordinates")
            elif kind.startswith("capture_"):
                if type(payload["utc"]) is not int:
                    raise ValueError("capture timestamp")
            elif kind in ("selection", "robot_switch"):
                before, after = payload["before"], payload["after"]
                if (
                    not all(
                        isinstance(v, list)
                        and len(set(v)) == len(v)
                        and set(v) <= robots
                        for v in (before, after)
                    )
                    or before == after
                ):
                    raise ValueError("selection")
                if (kind == "robot_switch") != (len(before) == len(after) == 1):
                    raise ValueError("switch")
            elif kind == "goal_toggle":
                if (
                    type(payload["entering"]) is not bool
                    or not isinstance(payload["robots"], list)
                    or not set(payload["robots"]) <= robots
                ):
                    raise ValueError("goal mode")
            elif payload["id"] not in robots or not all(
                type(payload[k]) in (int, float) and math.isfinite(payload[k])
                for k in ("x", "y")
            ):
                raise ValueError("goal")
            self.append(kind, data)
            self.receipts[seq] = data
            return {"ack": seq}
        if not admin:
            raise RoleDenied()
        if path == "/prepare":
            return self.prepare(data)
        if path == "/cancel" and self.phase == "ready":
            self.phase = "idle"
            self.operator = None
            return {"phase": self.phase}
        if path == "/start" and self.phase == "ready":
            self.check_inputs()
            if (self.out / "events.jsonl").exists():
                raise FileExistsError("Unexpected journal")
            if self.meta["settings"]["eye"]:
                try:
                    self.meta["smart_eye"] = sample(self.eye_host)
                except (OSError, ValueError):
                    raise ValueError("Smart Eye clock unavailable") from None
                publish(self.out / "clock.json", encode(self.meta["smart_eye"]))
            self.started = self.clock()
            self.append("start")
            self.phase = "running"
        elif path == "/confirm" and self.phase == "running":
            index = data["index"]
            count = len(self.meta["layout"]["objects"])
            if (
                type(index) is not int
                or not 0 <= index < count
                or index in self.confirmed
            ):
                raise ValueError("invalid or duplicate target")
            self.append("experimenter_confirmed", {"index": index})
            self.confirmed.add(index)
            if (
                len(self.confirmed) == count
                and self.meta["settings"]["finish"] == "all"
            ):
                self.stop("all_confirmed")
        elif path == "/tag" and self.phase == "running":
            self.append("marker", str(data["label"])[:100])
        elif path == "/stop" and self.phase == "running":
            self.stop("experimenter")
        elif path == "/csv" and self.phase == "ended":
            return {"id": self.meta["id"], "csv": export_csv(self.export)}
        elif path == "/export" and self.phase == "ended":
            return self.export
        else:
            raise ValueError("invalid transition")
        return {"phase": self.phase}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, status, body, mime="application/json"):
        self.send_response(status)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        if self.headers.get("Origin") == self.server.dashboard:
            self.send_header("Access-Control-Allow-Origin", self.server.dashboard)
            self.send_header(
                "Access-Control-Allow-Headers", "Authorization, Content-Type"
            )
            self.send_header("Access-Control-Allow-Methods", "POST")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.reply(204, b"")

    def do_GET(self):
        if self.path != "/" or self.headers.get("Host") != self.server.host:
            return self.reply(404, b"{}")
        self.reply(
            200,
            Path(__file__).with_name("ideas.html").read_bytes(),
            "text/html; charset=utf-8",
        )

    def do_POST(self):
        station = self.server.station
        token = self.headers.get("Authorization", "")
        if not token.isascii():
            return self.reply(403, b"{}")
        admin = secrets.compare_digest(token, "Bearer " + station.key)
        origin = self.headers.get("Origin")
        allowed = "http://" + self.server.host if admin else self.server.dashboard
        if (
            self.headers.get("Host") != self.server.host
            or origin != allowed
            or not (
                admin
                or station.operator
                and secrets.compare_digest(token, "Bearer " + station.operator)
            )
        ):
            return self.reply(403, b"{}")
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 8192:
                raise ValueError()
            try:
                raw = self.rfile.read(size)
            except (ConnectionError, TimeoutError):
                return
            if len(raw) != size:
                return
            data = json.loads(raw)
            if not isinstance(data, dict):
                raise ValueError()
            encode(data)
            result = station.handle(self.path, data, admin)
            output = encode(result)
        except RoleDenied:
            self.reply(403, b"{}")
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            self.reply(400, b'{"error":"Check inputs, trial state or event order"}')
        except OSError:
            station.phase = "error"
            self.reply(500, b'{"error":"Storage failure"}')
        else:
            # A lost browser connection does not indicate a failed disk write.
            try:
                self.reply(200, output)
            except (ConnectionError, TimeoutError):
                pass


class Server(HTTPServer):
    def get_request(self):
        sock, addr = super().get_request()
        sock.settimeout(3)
        return sock, addr

    def service_actions(self):
        try:
            self.station.expire()
        except OSError:
            self.station.phase = "error"


def server(directory, dashboard):
    if not re.fullmatch(r"http://(localhost|127\.0\.0\.1):[0-9]{1,5}", dashboard):
        raise ValueError("local dashboard origin required")
    srv = Server(("127.0.0.1", 0), Handler)
    srv.host = f"127.0.0.1:{srv.server_port}"
    srv.dashboard = dashboard
    srv.station = Station(directory)
    return srv


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("dashboard")
    parser.add_argument(
        "--smart-eye-host", help="Optional authorized Smart Eye clock host"
    )
    args = parser.parse_args()
    with server(args.directory.resolve(), args.dashboard) as srv:
        srv.station.eye_host = args.smart_eye_host
        print(f"http://{srv.host}/#{srv.station.key}", flush=True)
        srv.serve_forever(0.1)
