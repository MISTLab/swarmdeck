"""Export approximate device times from *observed*, trial-specific clock pairs.

This local interchange is independent of any vendor SDK. It neither obtains
physiology nor assumes device clocks are synchronized. Anchor CSV columns:
session_id,event_seq,device_ms. Use two or more events observed on both clocks.
"""

import argparse
from bisect import bisect_left
import csv
from decimal import Decimal, InvalidOperation
import io
import json
from pathlib import Path
import sys
from uuid import UUID

sys.path.insert(
    0,
    str(
        Path(__file__).resolve().parents[1] / "swarmdeck_ros/src/swarmdeck_sim/scenario"
    ),
)
from ideas_review import read_export, spreadsheet


def pairs(trial, anchors):
    reader = csv.DictReader(io.StringIO(anchors))
    if reader.fieldnames != ["session_id", "event_seq", "device_ms"]:
        raise ValueError("Expected session_id,event_seq,device_ms")
    points = []
    measured = set()
    for row in reader:
        if None in row or row["session_id"] != trial["id"]:
            raise ValueError("Wrong session or extra columns")
        seq = row["event_seq"]
        if (
            not seq
            or not seq.isascii()
            or not seq.isdigit()
            or int(seq) >= len(trial["events"])
        ):
            raise ValueError("Unknown event")
        event = trial["events"][int(seq)]
        measured.add(int(seq))
        if event["kind"] not in {"marker", "start", "stop", "capture_start"}:
            raise ValueError("Choose an observed marker or boundary event")
        elapsed = Decimal(str(event["ms"]))
        value = Decimal(row["device_ms"])
        if not value.is_finite() or value < 0 or value >= Decimal(2**53):
            raise ValueError("Invalid device milliseconds")
        if points and (elapsed <= points[-1][0] or value <= points[-1][1]):
            raise ValueError("Clock anchors must increase strictly on both clocks")
        points.append((elapsed, value))
    if len(points) < 2:
        raise ValueError("At least two measured anchors required")
    return points, measured


def interpolate(points, t):
    if not points or t < points[0][0] or t > points[-1][0]:
        return None
    i = bisect_left(points, (t,))
    x1, y1 = points[i]
    if x1 == t:
        return y1
    x0, y0 = points[i - 1]
    return y0 + (y1 - y0) * (t - x0) / (x1 - x0)


def eye_pairs(session):
    start, end = session.get("smart_eye"), session.get("smart_eye_end")
    if not start or not end or end.get("available") is False:
        return []
    result = []
    for sample in (start, end):
        local = int(sample["local_utc_ns"])
        remote = int(sample["remote_utc_ns"])
        if remote - local != sample["remote_minus_local_ns"] or not (
            sample["remote_minus_local_min_ns"]
            <= remote - local
            <= sample["remote_minus_local_max_ns"]
        ):
            raise ValueError("Inconsistent clock observations")
        if result and (local <= result[-1][0] or remote <= result[-1][1]):
            raise ValueError("Smart Eye clock did not advance")
        result.append((Decimal(local), Decimal(remote)))
    return result


def timeline(envelope, delivery=None, anchors=None):
    trial = read_export(envelope)
    if trial.get("snapshot") or str(UUID(trial["id"])) != trial["id"]:
        raise ValueError(
            "A finished station recording with canonical session ID is required"
        )
    if trial.get("delivery_required") or delivery is not None:
        count = sum(
            isinstance(e["data"], dict) and "seq" in e["data"] for e in trial["events"]
        )
        if (
            not delivery
            or delivery.get("id") != trial["id"]
            or delivery.get("recording_sha256") != envelope["sha256"]
            or delivery.get("failed") is not False
            or not (
                type(delivery.get("queued")) is int
                and type(delivery.get("acknowledged")) is int
                and delivery["queued"] == count == delivery["acknowledged"]
            )
        ):
            raise ValueError("Missing or inconsistent participant receipt")
    external, observed = pairs(trial, anchors) if anchors is not None else ([], set())
    eye = eye_pairs(trial)
    stream = io.StringIO(newline="")
    writer = csv.writer(stream)
    writer.writerow(
        [
            "session_id",
            "event_seq",
            "kind",
            "station_elapsed_ms",
            "station_utc_ms",
            "device_ms_estimate",
            "device_basis",
            "smart_eye_utc_ns_estimate",
            "recording_sha256",
        ]
    )
    previous = None
    for e in trial["events"]:
        if (
            type(e["utc"]) is not int
            or type(e["ms"]) not in (int, float)
            or type(e["seq"]) is not int
            or not isinstance(e["kind"], str)
            or not e["kind"]
        ):
            raise ValueError("Invalid event time or identity")
        if previous is not None and e["utc"] < previous:
            raise ValueError("Station UTC reversed during trial")
        previous = e["utc"]
        ms = Decimal(str(e["ms"]))
        device = interpolate(external, ms)
        gaze_time = interpolate(eye, Decimal(e["utc"]) * 1000000)
        writer.writerow(
            [
                trial["id"],
                e["seq"],
                spreadsheet(e["kind"]),
                e["ms"],
                e["utc"],
                "" if device is None else f"{device:.3f}",
                (
                    "observed"
                    if e["seq"] in observed
                    else ("interpolated" if device is not None else "")
                ),
                "" if gaze_time is None else f"{gaze_time:.0f}",
                envelope["sha256"],
            ]
        )
    return stream.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--anchors", type=Path)
    parser.add_argument("--delivery", type=Path)
    args = parser.parse_args()
    try:
        receipt = args.delivery or args.recording.with_name("delivery.json")
        csv_text = timeline(
            json.loads(args.recording.read_bytes()),
            (
                json.loads(receipt.read_bytes())
                if args.delivery or receipt.is_file()
                else None
            ),
            args.anchors.read_text(encoding="utf-8-sig") if args.anchors else None,
        )
        with args.output.open("x", encoding="utf-8", newline="") as file:
            file.write(csv_text)
    except (
        ValueError,
        TypeError,
        KeyError,
        OSError,
        InvalidOperation,
        OverflowError,
        IndexError,
        AttributeError,
    ) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
