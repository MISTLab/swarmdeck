import csv
import hashlib
import io
import json
from uuid import uuid4

import pytest
from ideas_time_alignment import timeline, main


def fixture(**extra):
    def clock(n):
        t = n * 1000000
        return dict(
            local_utc_ns=str(t),
            remote_utc_ns=str(t + 500),
            remote_minus_local_ns=500,
            remote_minus_local_min_ns=450,
            remote_minus_local_max_ns=550,
        )

    kinds = ["start", "marker", "robot_switch", "marker", "stop"]
    events = [
        dict(kind=k, seq=i, ms=i * 100, utc=1000 + i * 100, data=None)
        for i, k in enumerate(kinds)
    ]
    session = dict(
        id=str(uuid4()),
        participant="QA_private",
        events=events,
        smart_eye=clock(1000),
        smart_eye_end=clock(1400),
    )
    session.update(extra)
    body = json.dumps(session)
    return session["id"], dict(
        body=body, sha256=hashlib.sha256(body.encode()).hexdigest()
    )


def anchors(uid, a="1,50", b="3,252"):
    return f"session_id,event_seq,device_ms\n{uid},{a}\n{uid},{b}\n"


def rows(raw):
    return list(csv.DictReader(io.StringIO(raw)))


def test_measured_markers_only_interpolate_within_range():
    uid, recording = fixture()
    result = timeline(recording, anchors=anchors(uid))
    assert "QA_private" not in result
    events = rows(result)
    assert [e["device_basis"] for e in events] == [
        "",
        "observed",
        "interpolated",
        "observed",
        "",
    ]
    assert [e["device_ms_estimate"] for e in events] == [
        "",
        "50.000",
        "151.000",
        "252.000",
        "",
    ]
    assert events[2]["smart_eye_utc_ns_estimate"] == "1200000500"


@pytest.mark.parametrize(
    "value",
    ["3,50", "1,200", "0,300", "2,300", "8,100", "3,Infinity", "3,NaN", "3,-30"],
)
def test_inconsistent_pairs_rejected(value):
    uid, recording = fixture()
    with pytest.raises(ValueError):
        timeline(recording, anchors=anchors(uid, b=value))


def test_wrong_trial_digest_delivery_and_unavailable_clock():
    uid, recording = fixture(delivery_required=True, smart_eye_end={"available": False})
    receipt = dict(
        id=uid,
        failed=False,
        recording_sha256=recording["sha256"],
        queued=0,
        acknowledged=0,
    )
    for delivery in [
        None,
        dict(receipt, id="another"),
        dict(receipt, acknowledged=1),
        dict(receipt, failed=True),
        dict(receipt, recording_sha256="wrong"),
    ]:
        with pytest.raises(ValueError):
            timeline(recording, delivery)
    with pytest.raises(ValueError):
        timeline(recording, receipt, anchors("another"))
    with pytest.raises(ValueError):
        timeline(dict(recording, body=recording["body"] + " "), receipt)
    assert all(
        not e["smart_eye_utc_ns_estimate"] and not e["device_basis"]
        for e in rows(timeline(recording, receipt))
    )


def test_cli_only_creates_new_exports(tmp_path, monkeypatch):
    uid, recording = fixture()
    source = tmp_path / "recording.json"
    target = tmp_path / "markers.csv"
    source.write_text(json.dumps(recording))
    monkeypatch.setattr("sys.argv", ["align", str(source), str(target)])
    main()
    assert rows(target.read_text())[0]["session_id"] == uid
    target.write_text("preserve")
    with pytest.raises(SystemExit):
        main()
    assert target.read_text() == "preserve"
