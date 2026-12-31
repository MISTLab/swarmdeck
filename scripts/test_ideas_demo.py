"""In-process participant gateway tests. All simulator I/O uses fakes."""

import asyncio
import json
from contextlib import asynccontextmanager
from types import SimpleNamespace

import httpx
import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

import ideas_demo as demo

ORIGIN = "http://127.0.0.1:5294"
SERVER = "http://127.0.0.1:5273"
TOKEN = "trial-key"
AUTH = {"Origin": ORIGIN, "Authorization": "Bearer " + TOKEN}
LIVE = "/api/autonomy/replicas/components/live/run-a"


def robot(**fields):
    value = {
        "type": "robot_state",
        "robot_id": "robot_0",
        "online": True,
        "adapter": "adapter_sim/0.1.0",
        "live_mapping": {"mission_id": "run-a"},
    }
    return {**value, **fields}


@pytest.fixture
def gate(tmp_path, monkeypatch):
    state = SimpleNamespace(
        operator=TOKEN,
        phase="ready",
        started=0,
        now=0,
        meta={"duration": 30, "robots": 1},
        condition={"mode": "inherit", "fault": None, "charge": None},
    )
    state.display = lambda: state.condition
    state.clock = lambda: state.now
    console = SimpleNamespace(
        station=state, dashboard=ORIGIN, pairing_port=5294, host="127.0.0.1:5500"
    )
    simulator = SimpleNamespace(
        fleet={"robots": [robot()]}, requests=[], sent=[], frames=[], closed=False
    )
    (tmp_path / "assets").mkdir()
    (tmp_path / "index.html").write_text("pretest")

    def upstream(request):
        simulator.requests.append(request)
        if request.url.path == "/api/fleet":
            assert request.url.params.get("identity_only") == "true"
            if simulator.fleet is None:
                raise httpx.ConnectError("offline")
            return httpx.Response(200, json=simulator.fleet)
        if request.url.port == 5500:
            assert request.headers["origin"] == ORIGIN
            assert request.headers["authorization"] == "Bearer " + state.operator
            assert request.url.path in demo.TRIAL
            return httpx.Response(200, json={"id": "session", "phase": state.phase})
        assert request.url.port == 5273
        assert "authorization" not in request.headers
        if request.url.path.startswith("/hls/") and hasattr(simulator, "video"):
            return simulator.video(request)
        assert "cookie" not in request.headers
        if hasattr(simulator, "handler"):
            return simulator.handler(request)
        return httpx.Response(200, json={"ok": True})

    class Remote:
        async def send(self, raw):
            msg = json.loads(raw)
            simulator.sent.append(msg)
            self.queue.put_nowait({"type": "command_result", "command": msg["type"]})

        async def __aiter__(self):
            for item in simulator.frames:
                yield json.dumps(item)
            while True:
                yield json.dumps(await self.queue.get())

    @asynccontextmanager
    async def fake_ws(url, **kwargs):
        assert url == "ws://127.0.0.1:5273/ws"
        connection = Remote()
        connection.queue = asyncio.Queue()
        try:
            yield connection
        finally:
            simulator.closed = True

    monkeypatch.setattr(demo.websockets, "connect", fake_ws)
    upstream_client = httpx.AsyncClient(transport=httpx.MockTransport(upstream))
    media = httpx.AsyncClient(transport=httpx.MockTransport(upstream))
    app = demo.create_app(console, SERVER, tmp_path, upstream_client, media)
    with TestClient(app, base_url=ORIGIN, headers={"Origin": ORIGIN}) as client:
        yield client, state, simulator
    asyncio.run(upstream_client.aclose())
    asyncio.run(media.aclose())


def pair(client):
    response = client.post("/status", json={"receipt_version": 1}, headers=AUTH)
    assert response.status_code == 200
    assert "HttpOnly" in response.headers["set-cookie"]
    assert "samesite=strict" in response.headers["set-cookie"].lower()


@pytest.mark.parametrize(
    "fleet",
    [
        None,
        {},
        {"robots": []},
        {"robots": [None]},
        {"robots": [robot(online=False)]},
        {"robots": [robot(adapter="real")]},
        {"robots": [robot(robot_id="robot_2")]},
        {"robots": [robot(live_mapping=None)]},
        {"robots": [robot(live_mapping={"mission_id": 123})]},
        {"robots": [robot(peer_slam={"mission_id": "run-b"})]},
        {
            "robots": [
                robot(),
                robot(robot_id="robot_1", live_mapping={"mission_id": "run-b"}),
            ]
        },
    ],
)
def test_reject_invalid_fleet(fleet):
    with pytest.raises(ValueError):
        demo.validate_fleet(fleet)


def test_single_mission_all_supported_fleet_sizes():
    for size in range(1, 7):
        ids = {f"robot_{i}" for i in range(size)}
        frame = {"robots": [robot(robot_id=rid) for rid in ids]}
        assert demo.validate_fleet(frame) == (ids, "run-a")


def test_pairing_cookie_stays_with_first_browser_and_rotates(gate):
    client, state, sim = gate
    assert (
        client.get("/?mock=1", follow_redirects=False).headers["location"]
        == "/?ideas=1"
    )
    for headers in (
        {},
        {"Authorization": "Bearer experimenter"},
        {**AUTH, "Origin": "http://localhost:9999"},
        {**AUTH, "host": "localhost:9999"},
    ):
        assert client.post("/status", headers=headers, json={}).status_code == 403
    assert not sim.requests
    pair(client)
    first = client.cookies["ideas_5294"]
    assert client.post("/status", headers=AUTH, json={}).status_code == 200
    client.cookies.clear()
    assert client.post("/status", headers=AUTH, json={}).status_code == 403
    state.operator = "another-key"
    assert client.post("/status", headers=AUTH, json={}).status_code == 403
    headers = {**AUTH, "Authorization": "Bearer another-key"}
    assert client.post("/status", headers=headers, json={}).status_code == 200
    assert first != client.cookies["ideas_5294"]


def test_match_fleet_before_binding_and_before_navigation(gate):
    client, state, sim = gate
    state.meta["robots"] = 2
    assert client.post("/status", headers=AUTH, json={}).status_code == 409
    state.meta["robots"] = 1
    sim.fleet = None
    assert client.post("/status", headers=AUTH, json={}).status_code == 503
    sim.fleet = {"robots": [robot()]}
    pair(client)
    state.phase = "running"
    sim.fleet = {"robots": [robot(live_mapping={"mission_id": "other"})]}
    assert client.post(LIVE + "/goal", json={"robot_id": "robot_0"}).status_code == 409
    assert client.get("/api/map/status").status_code == 409
    assert not any(r.url.path.endswith("/goal") for r in sim.requests)


def test_access_and_trial_deadline(gate):
    client, state, sim = gate
    assert client.get("/api/map/status").status_code == 403
    pair(client)
    assert client.get("/api/map/status").status_code == 403
    state.phase = "running"
    for path in (
        "/start",
        "/stop",
        "/cancel",
        "/prepare",
        "/confirm",
        "/csv",
        "/export",
        "/api/settings",
        "/api/sim/reset",
        "/api/session/stop",
        "/api/map/reset",
        "/api/robot/robot_0/drive",
        "/whep/robot_1",
        "/api/robot/robot_1/camera_goal",
        LIVE.replace("run-a", "past") + "/goal",
    ):
        assert (
            client.post(path, headers=AUTH, json={"robot_id": "robot_0"}).status_code
            == 403
        ), path
    for path in (
        "/api/detections",
        "/api/settings",
        "/hls/robot_1/index.m3u8",
        "/api/autonomy/replicas/components?session_id=past",
        LIVE.replace("run-a", "past"),
    ):
        assert client.get(path).status_code == 403, path
    assert client.get("/api/autonomy/replicas/components").status_code == 200
    assert sim.requests[-1].url.params["session_id"] == "run-a"
    for path in ("/api/map/status", LIVE, "/hls/robot_0/index.m3u8"):
        assert client.get(path).status_code == 200, path
    assert client.post("/whep/robot_0", content=b"sdp").status_code == 200
    state.now = 30
    assert client.get("/api/map/status").status_code == 403
    assert client.post(LIVE + "/goal", json={"robot_id": "robot_0"}).status_code == 403
    state.phase = "ended"
    assert client.post("/receipt", headers=AUTH, json={}).status_code == 200


def test_runtime_pause_blocks_data_and_commands_without_revoking_pairing(gate):
    client, state, sim = gate
    status = 503

    def check(meta, owner):
        assert meta is state.meta and owner == "run-a"
        return status

    state.runtime = SimpleNamespace(access_status=check)
    response = client.post("/status", headers=AUTH, json={})
    assert response.status_code == 503 and "set-cookie" not in response.headers
    status = 200
    pair(client)
    state.phase = "running"
    before = len(sim.requests)
    for status in (503, 409):
        for path in (LIVE, "/api/map/status", "/hls/robot_0/video1_stream.m3u8"):
            response = client.get(path)
            assert response.status_code == status
            assert ("retry-after" in response.headers) == (status == 503)
        assert (
            client.post(LIVE + "/goal", json={"robot_id": "robot_0"}).status_code
            == status
        )
        with (
            pytest.raises(WebSocketDisconnect),
            client.websocket_connect("ws://127.0.0.1:5294/ws"),
        ):
            pass
    assert len(sim.requests) == before
    assert client.post("/status", headers=AUTH, json={}).status_code == 200
    status = 200
    assert client.get("/api/map/status").status_code == 200
    status = 503
    state.now = 30
    assert client.get("/api/map/status").status_code == 403


@pytest.mark.parametrize(
    "failure, expected",
    [("stale", 503), ("mission", 409), ("revoked", 403), ("deadline", 403)],
)
@pytest.mark.parametrize("path", ["/api/map/status", "/hls/robot_0/index.m3u8"])
def test_discard_inflight_response_after_access_change(gate, path, failure, expected):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    state.runtime = SimpleNamespace(access_status=lambda meta, owner: 200)

    def change(request):
        if failure == "revoked":
            state.operator = "replacement"
        elif failure == "deadline":
            state.now = 30
        else:
            state.runtime.access_status = lambda meta, owner: expected
        if path.startswith("/hls/"):
            return httpx.Response(302, headers={"location": path + "?part=2"})
        return httpx.Response(200, content=b"private")

    sim.video = sim.handler = change
    response = client.get(path)
    assert response.status_code == expected and not response.content
    assert sum(r.url.path == path for r in sim.requests) == 1


def test_fleet_transport_error_is_retryable_without_forwarding_goal(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    sim.fleet = None
    response = client.post(LIVE + "/goal", json={"robot_id": "robot_0"})
    assert response.status_code == 503 and response.headers["retry-after"] == "1"
    assert not any(r.url.path.endswith("/goal") for r in sim.requests)
    sim.fleet = {"robots": [robot()]}
    assert client.get("/api/map/status").status_code == 200


def test_goal_policy_enforced_at_gateway(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    for path in (LIVE + "/goal", "/api/robot/robot_0/camera_goal"):
        body = {"robot_id": "robot_0", "u": 0.5, "v": 0.5}
        for condition in ({"mode": "disabled"}, {"fault": "robot_0"}, {"charge": 0}):
            state.condition = condition
            assert client.post(path, json=body).status_code == 403
        state.condition = {"mode": "known"}
        assert (
            client.post(path, json=dict(body, explore_if_unknown=True)).status_code
            == 403
        )
        assert client.post(path, json=body).status_code == 200
    assert client.post("/event", headers=AUTH, content=b"x" * 16500).status_code == 413


def test_only_scoped_simulation_commands(gate):
    client, state, sim = gate
    ws = "ws://127.0.0.1:5294/ws"
    with pytest.raises(WebSocketDisconnect), client.websocket_connect(ws):
        pass
    pair(client)
    with pytest.raises(WebSocketDisconnect), client.websocket_connect(ws):
        pass
    state.phase = "running"
    for headers in ({"Origin": "http://localhost:9999"}, {"host": "localhost:9999"}):
        with (
            pytest.raises(WebSocketDisconnect),
            client.websocket_connect(ws, headers=headers),
        ):
            pass
    sim.frames = [
        {"type": "settings_state"},
        {"type": "detection_review"},
        {"type": "network_patch"},
    ]
    with client.websocket_connect(ws) as socket:
        assert socket.receive_json() == {"type": "network_patch"}
        for kind in (
            "settings",
            "update_settings",
            "stop_sim",
            "stop_all",
            "reset_sim",
            "sim_reset",
            "discard_robot",
            "detection_ignore",
            "body_command",
        ):
            socket.send_json({"type": kind, "robot_id": "robot_0"})
        socket.send_json({"type": "start_explore", "robot_id": ""})
        socket.send_json({"type": "start_explore", "robot_id": "robot_1"})
        socket.send_json(
            {
                "type": "drive",
                "robot_id": "robot_0",
                "payload": {"linear": 99, "angular": 0},
            }
        )
        socket.send_json({"type": "switch_camera", "robot_id": "robot_0"})
        assert socket.receive_json()["command"] == "switch_camera"
        assert len(sim.sent) == 1
        state.phase = "ended"
        with pytest.raises(WebSocketDisconnect):
            socket.receive_json()
    assert sim.closed
    with pytest.raises(WebSocketDisconnect), client.websocket_connect(ws):
        pass


def test_allowed_command_payloads_are_typed_and_scoped():
    robots = {"robot_0"}
    for kind in ("start_explore", "stop_explore", "cancel_goal", "return_home"):
        message = {"robot_id": "robot_0", "type": kind, "command_id": "request"}
        assert demo.permitted_command(message, robots)
        assert not demo.permitted_command(dict(message, robot_ids=["robot_1"]), robots)
    assert demo.permitted_command(
        {"type": "select_robots", "robot_ids": ["robot_0"]}, robots
    )
    assert not demo.permitted_command(
        {"type": "select_robots", "robot_ids": ["robot_1"]}, robots
    )
    arm = {"type": "arm_camera_goal", "robot_id": "robot_0", "armed": True}
    assert demo.permitted_command(arm, robots)
    assert not demo.permitted_command(dict(arm, armed=1), robots)
    drive = {"type": "drive", "robot_id": "robot_0"}
    assert demo.permitted_command(
        dict(drive, payload={"linear": 0.8, "angular": -1.5}), robots
    )
    for bad in (True, None, "0", float("inf"), float("nan"), 1):
        assert not demo.permitted_command(
            dict(drive, payload={"linear": bad, "angular": 0}), robots
        )


def test_connected_socket_refuses_mission_change(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    sim.frames = [{"type": "network_patch"}]
    with client.websocket_connect("ws://127.0.0.1:5294/ws") as socket:
        socket.receive_json()
        sim.fleet = {"robots": [robot(adapter="hardware")]}
        socket.send_json({"type": "start_explore", "robot_id": "robot_0"})
        with pytest.raises(WebSocketDisconnect):
            socket.receive_json()
    assert not sim.sent


def test_hls_cookie_negotiation_stays_private(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    path = "/hls/robot_0/index.m3u8"
    secure = "; HttpOnly; Secure; SameSite=None; Partitioned"
    calls = []

    def video(request):
        cookie = request.headers.get("cookie")
        calls.append(cookie)
        if cookie is None:
            return httpx.Response(
                302,
                headers={
                    "location": path + "?cookieCheck=1",
                    "set-cookie": "cookieCheck=1" + secure,
                },
            )
        if cookie == "cookieCheck=1":
            assert request.url.params["cookieCheck"] == "1"
            return httpx.Response(
                302, headers={"location": path, "set-cookie": "session=secret" + secure}
            )
        assert cookie == "cookieCheck=1; session=secret"
        return httpx.Response(
            200,
            content=b"#EXTM3U",
            headers={"content-type": "application/vnd.apple.mpegurl"},
        )

    sim.video = video
    response = client.get(path, headers=AUTH)
    assert response.content == b"#EXTM3U"
    assert "set-cookie" not in response.headers
    assert len(calls) == 3
    assert client.get("/hls/robot_0/part0.mp4").status_code == 200
    assert len(calls) == 4
    assert client.get("/api/map/status").status_code == 200


def test_hls_session_isolated_between_cameras_and_trials(gate):
    client, state, sim = gate
    state.meta["robots"] = 2
    sim.fleet["robots"].append(robot(robot_id="robot_1"))
    pair(client)
    state.phase = "running"

    def video(request):
        assert "cookie" not in request.headers
        return httpx.Response(200, headers={"Set-Cookie": "session=first; Path=/"})

    sim.video = video
    assert client.get("/hls/robot_0/index.m3u8").status_code == 200
    assert client.get("/hls/robot_1/index.m3u8").status_code == 200
    state.operator = "replacement"
    assert (
        client.post(
            "/status", headers={"Authorization": "Bearer replacement"}, json={}
        ).status_code
        == 200
    )
    assert client.get("/hls/robot_0/index.m3u8").status_code == 200


@pytest.mark.parametrize(
    "location",
    [
        "https://example.net/",
        "/hls/robot_1/index.m3u8",
        "/api/settings",
        "/hls/robot_0/index.m3u8?loop=1",
    ],
)
def test_hls_rejects_unknown_redirects_and_loops(gate, location):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    sim.video = lambda req: httpx.Response(302, headers={"location": location})
    assert client.get("/hls/robot_0/index.m3u8").status_code == 502


def test_map_headers_and_scoped_chunks(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    raster = "/api/map/optimized/robot:robot_0"
    stream = LIVE.replace("/live/", "/stream/")
    chunk = "/api/autonomy/chunks/" + "a" * 64
    assert client.get(chunk).status_code == 403
    assert client.get(raster.replace("robot_0", "robot_1")).status_code == 403
    assert client.get(stream + "?robot_id=robot_1").status_code == 403

    def maps(request):
        if request.url.path == raster:
            return httpx.Response(
                200,
                content=b"png",
                headers={
                    "X-Map-Transforms": "{}",
                    "X-Map-Seq": "3",
                    "X-Private": "redact",
                },
            )
        if request.url.path == stream:
            return httpx.Response(
                200,
                json={
                    "session_id": "run-a",
                    "kind": "replica_stream_page",
                    "submaps": [{"chunks": [{"sha256": "a" * 64}]}],
                },
            )
        if request.url.path == "/api/map/gaussians":
            assert request.url.params["session_id"] == "run-a"
        return httpx.Response(200, content=b"ok")

    sim.handler = maps
    response = client.get(raster)
    assert response.headers["x-map-transforms"] == "{}"
    assert response.headers["x-map-seq"] == "3"
    assert "x-private" not in response.headers
    assert client.get(stream).status_code == 200
    assert client.get(chunk).status_code == 200
    assert client.get("/api/map/gaussians").status_code == 200
    state.operator = "replacement"
    assert (
        client.post(
            "/status", headers={"Authorization": "Bearer replacement"}, json={}
        ).status_code
        == 200
    )
    assert client.get(chunk).status_code == 403


def test_malformed_request_and_backend_errors(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    for body in (
        b"null",
        b"[]",
        b'{"robot_id":[]}',
        b'{"robot_id":"robot_0","goal":1e999}',
    ):
        assert client.post(LIVE + "/goal", content=body).status_code == 400

    def offline(request):
        raise httpx.ReadTimeout("offline")

    sim.handler = offline
    assert client.get("/api/map/status").status_code == 502


def test_idle_socket_revalidates_fleet(gate):
    client, state, sim = gate
    pair(client)
    state.phase = "running"
    with client.websocket_connect("ws://127.0.0.1:5294/ws") as socket:
        sim.fleet = None
        with pytest.raises(WebSocketDisconnect):
            socket.receive_json()
    assert sim.closed


def test_delayed_verification_never_renews_access(gate, monkeypatch):
    client, state, sim = gate
    timestamps = iter([10, 13, 14, 14, 14, 15, 18])
    monkeypatch.setattr(
        demo, "time", SimpleNamespace(monotonic=lambda: next(timestamps))
    )
    response = client.post("/status", json={}, headers=AUTH)
    assert response.status_code == 503
    assert "set-cookie" not in response.headers
    pair(client)
    state.phase = "running"
    response = client.get("/api/map/status")
    assert response.status_code == 503
    assert not any(r.url.path == "/api/map/status" for r in sim.requests)
