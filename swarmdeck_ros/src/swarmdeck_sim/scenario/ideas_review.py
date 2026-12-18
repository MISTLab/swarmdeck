"""Read-only trial review. No external network dependencies."""

import csv
import hashlib
import io
import json
import math


def read_export(envelope):
    body = envelope["body"]
    if hashlib.sha256(body.encode()).hexdigest() != envelope["sha256"]:
        raise ValueError("Checksum mismatch")
    trial = json.loads(body)
    events = trial["events"]
    if not events or events[0]["kind"] != "start" or events[-1]["kind"] != "stop":
        raise ValueError("Missing start or stop")
    last = 0
    client = 0
    for i, e in enumerate(events):
        if (
            e["seq"] != i
            or not math.isfinite(e["ms"])
            or e["ms"] < last
            or (e["kind"] == "start" and i)
            or (e["kind"] == "stop" and i != len(events) - 1)
        ):
            raise ValueError("Invalid timeline")
        last = e["ms"]
        if isinstance(e["data"], dict) and "seq" in e["data"]:
            if e["data"]["seq"] != client or e["data"]["kind"] != e["kind"]:
                raise ValueError("Invalid client event sequence")
            client += 1
    return trial


def spreadsheet(value):
    text = str(value)
    return "'" + text if text.lstrip().startswith(("=", "+", "-", "@")) else text


def export_csv(envelope):
    trial = read_export(envelope)
    buf = io.StringIO(newline="")
    writer = csv.writer(buf)
    writer.writerow(
        [
            "participant",
            "session",
            "sequence",
            "elapsed_ms",
            "station_utc_ms",
            "client_utc_ms",
            "kind",
            "switch",
            "enter_goal_mode",
            "goal_request_2d",
            "blocked_2d",
            "details_json",
        ]
    )
    for event in trial["events"]:
        kind = event["kind"]
        data = event["data"]
        client = data if isinstance(data, dict) and "seq" in data else {}
        details = client.get("data", data)
        writer.writerow(
            [
                spreadsheet(trial["participant"]),
                trial["id"],
                event["seq"],
                round(event["ms"], 3),
                event["utc"],
                client.get("utc", ""),
                kind,
                int(kind == "robot_switch"),
                int(kind == "goal_toggle" and details["entering"]),
                int(kind == "goal_request_2d"),
                int(kind == "goal_blocked_2d"),
                json.dumps(details, ensure_ascii=False, allow_nan=False),
            ]
        )
    return buf.getvalue()
