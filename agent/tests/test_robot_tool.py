import importlib.util
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "robot_tool", REPO / "scripts" / "robot_tool.py"
)
assert SPEC and SPEC.loader
robot_tool = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(robot_tool)


def test_robot_aliases_match_deployment_profiles():
    assert robot_tool.normalize_robot_id("@scout") == "tars_0"
    assert robot_tool.normalize_robot_id("tars") == "tars_0"
    assert robot_tool.normalize_robot_id("SPOT") == "spot_0"


def test_ssh_errors_do_not_confuse_authentication_with_network():
    assert robot_tool._classify_ssh_error("Permission denied (publickey)") == (
        "SSH authentication failed"
    )
    assert robot_tool._classify_ssh_error("connect timed out") == (
        "robot host is unreachable"
    )


def test_doctor_requires_progressing_media_packets(monkeypatch):
    fleet = {
        "robots": [
            {
                "robot_id": "tars_0",
                "online": True,
                "battery": 0.5,
                "mode": "idle",
                "nav_status": "idle",
            }
        ]
    }
    vision_calls = iter(
        [
            ({"camera_streaming": True, "frame_seq": 4, "frame_age_ms": 50}, None),
            ({"camera_streaming": True, "frame_seq": 5, "frame_age_ms": 40}, None),
        ]
    )

    def fake_get(endpoint, _server):
        if endpoint == "/api/fleet":
            return fleet, None
        return next(vision_calls)

    monkeypatch.setattr(robot_tool, "_try_http_get", fake_get)
    monkeypatch.setattr(
        robot_tool,
        "probe_rtsp_stream",
        lambda *_args: {"ok": True, "status": 200},
    )
    monkeypatch.setattr(
        robot_tool,
        "probe_video_packets",
        lambda *_args: {"ok": True, "packet_count": 2, "codec": "H264"},
    )
    args = SimpleNamespace(
        server="http://server:8080",
        robot="scout",
        sample_seconds=0,
        rtsp_base_url="rtsp://mediamtx:8554",
        services=False,
    )

    report = robot_tool.collect_doctor_report(args)

    assert report["ok"] is True
    assert report["robots"][0]["camera"]["progressing"] is True
    assert report["robots"][0]["media"]["ok"] is True


def test_doctor_rejects_rtsp_metadata_without_frame_evidence(monkeypatch):
    fleet = {"robots": [{"robot_id": "spot_0", "online": True}]}
    monkeypatch.setattr(
        robot_tool,
        "_try_http_get",
        lambda endpoint, _server: (
            (fleet, None)
            if endpoint == "/api/fleet"
            else (
                {"camera_streaming": False, "frame_seq": None, "frame_age_ms": None},
                None,
            )
        ),
    )
    monkeypatch.setattr(
        robot_tool,
        "probe_rtsp_stream",
        lambda *_args: {"ok": True, "status": 200},
    )
    monkeypatch.setattr(
        robot_tool,
        "probe_video_packets",
        lambda *_args: {"ok": False, "error": "no progressing RTP packets observed"},
    )
    args = SimpleNamespace(
        server="http://server:8080",
        robot="spot",
        sample_seconds=0,
        rtsp_base_url="rtsp://mediamtx:8554",
        services=False,
    )

    report = robot_tool.collect_doctor_report(args)

    assert report["ok"] is False
    assert report["robots"][0]["rtsp"]["ok"] is True
    assert report["robots"][0]["media"]["ok"] is False


def test_capture_rtsp_frame_saves_jpeg_via_ffmpeg(tmp_path, monkeypatch):
    from PIL import Image

    out_file = tmp_path / "snap.jpg"
    monkeypatch.setattr(robot_tool.shutil, "which", lambda name: "/usr/bin/ffmpeg")

    def fake_run(cmd, **_kwargs):
        assert "rtsp://mediamtx:8554/aslan_0" in cmd
        Image.new("RGB", (640, 480), color=(12, 34, 56)).save(cmd[-1], format="JPEG")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(robot_tool.subprocess, "run", fake_run)
    res = robot_tool.capture_rtsp_frame(
        "@aslan", rtsp_base_url="rtsp://mediamtx:8554", output_path=out_file
    )
    assert res["ok"] is True
    assert res["robot_id"] == "aslan_0"
    assert res["path"] == str(out_file)
    assert res["width"] == 640 and res["height"] == 480
    assert res["size_bytes"] > 0


def test_cmd_see_captures_snapshot_and_separates_live_vs_stale_tracks(
    tmp_path, monkeypatch, capsys
):
    import time

    now = time.time()
    snap_path = tmp_path / "snap_aslan_0.jpg"
    snap_path.write_bytes(b"\xff\xd8\xff\xd9")

    def fake_http_get(endpoint, _server):
        if endpoint == "/api/fleet":
            return {
                "robots": [
                    {
                        "robot_id": "aslan_0",
                        "robot_type": "agilex_bunker",
                        "pose": {"x": 3.7, "y": -0.1, "yaw": 0.0},
                    }
                ]
            }
        if endpoint == "/api/detections":
            return {
                "tracks": [
                    {
                        "robot_id": "aslan_0",
                        "class": "rubber_duck",
                        "score": 0.82,
                        "map_position": {"x": 4.2, "y": -0.1},
                        "last_seen": now - 5.0,
                    },
                    {
                        "robot_id": "aslan_0",
                        "class": "pool_noodle",
                        "score": 0.27,
                        "map_position": {"x": 11.38, "y": 0.53},
                        "last_seen": now - 600.0,
                    },
                ],
                "proposals": [],
                "entities": [],
            }
        return {"camera_streaming": False, "frame_age_ms": None}

    monkeypatch.setattr(robot_tool, "_http_get", fake_http_get)
    monkeypatch.setattr(
        robot_tool,
        "capture_rtsp_frame",
        lambda robot_id, **_kw: {
            "ok": True,
            "robot_id": robot_id,
            "rtsp_url": "rtsp://mediamtx:8554/aslan_0",
            "path": str(snap_path),
            "width": 852,
            "height": 480,
            "size_bytes": 40960,
            "captured_at": now,
        },
    )
    args = SimpleNamespace(
        robot_id="@aslan",
        server="http://server:8080",
        json=False,
        no_snap=False,
        rtsp_base_url="rtsp://mediamtx:8554",
    )
    robot_tool.cmd_see(args)
    out = capsys.readouterr().out
    assert f"Live Camera Frame: {snap_path}" in out
    assert "rubber_duck 82%" in out
    assert "Historical Detector Tracks" in out
    assert "pool_noodle 27%" in out
    assert "10m ago" in out
    assert "- object" not in out

