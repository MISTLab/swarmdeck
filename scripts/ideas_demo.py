"""Run the IDEaS experimenter console and a restricted participant endpoint.

The operator forwards only the participant port to the second workstation.
The unfiltered SwarmDeck tunnel and station key stay on the experimenter PC.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import re
import secrets
import socket
import sys
import threading
import time
import webbrowser
from contextlib import asynccontextmanager, suppress
from pathlib import Path

import httpx
import uvicorn
import websockets
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, RedirectResponse, Response
from fastapi.staticfiles import StaticFiles

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "swarmdeck_ros/src/swarmdeck_sim/scenario"))
import ideas_console  # noqa: E402
from ideas_runtime import FLEET_IDENTITY, FRESH  # noqa: E402

READ = re.compile(
    r"/api/(?:map/(?:status|optimized(?:/[\w:.-]+)?|gaussians)"
    r"|autonomy/(?:replicas/components(?:/(?:live|stream)/(?P<mission>[\w:-]+))?|chunks/(?P<chunk>[a-f0-9]{64})))"
    r"|/hls/(?P<robot>robot_[0-5])/[\w.-]+"
)
GOAL = re.compile(r"/api/autonomy/replicas/components/live/([\w:-]+)/goal")
CAMERA = re.compile(r"/api/robot/(robot_[0-5])/camera_goal")
WHEP = re.compile(r"/whep/(robot_[0-5])")
TRIAL = {"/status", "/event", "/receipt", "/mirror"}
PUBLIC = {
    "favicon.ico",
    "favicon-32x32.png",
    "logo.png",
    "site.webmanifest",
    "apple-touch-icon.png",
    "android-chrome-192x192.png",
    "android-chrome-512x512.png",
}
RESPONSE_HEADERS = {
    "content-type",
    "content-range",
    "etag",
    "accept-ranges",
    "x-map-resolution",
    "x-map-width",
    "x-map-height",
    "x-map-origin-x",
    "x-map-origin-y",
    "x-map-seq",
    "x-map-transforms",
}


def permitted_command(msg, robots):
    if not isinstance(msg, dict):
        return False
    kind, rid = msg.get("type"), msg.get("robot_id")
    if "command_id" in msg and not (
        isinstance(msg["command_id"], str) and 1 <= len(msg["command_id"]) <= 128
    ):
        return False
    allowed = {"type", "robot_id", "command_id"}
    if kind == "select_robots":
        ids = msg.get("robot_ids")
        return (
            set(msg) == {"type", "robot_ids"}
            and isinstance(ids, list)
            and len(ids) <= len(robots)
            and all(isinstance(r, str) and r in robots for r in ids)
        )
    if kind == "switch_camera" and rid == "":
        return msg.keys() <= allowed
    if not isinstance(rid, str) or rid not in robots:
        return False
    if kind == "drive":
        p = msg.get("payload")
        return (
            msg.keys() <= allowed | {"payload"}
            and isinstance(p, dict)
            and set(p) == {"linear", "angular"}
            and all(
                type(p.get(k)) in (float, int) and abs(p[k]) <= limit
                for k, limit in (("linear", 0.8), ("angular", 1.5))
            )
        )
    if kind == "arm_camera_goal":
        return msg.keys() <= allowed | {"armed"} and type(msg.get("armed")) is bool
    return msg.keys() <= allowed and kind in (
        "start_explore",
        "stop_explore",
        "cancel_goal",
        "return_home",
        "switch_camera",
    )


def robot_mission(robot):
    if not isinstance(robot, dict) or not isinstance(robot.get("robot_id"), str):
        raise ValueError("Missing simulated robot")
    adapter = robot.get("adapter")
    if (
        robot.get("online") is not True
        or not isinstance(adapter, str)
        or not adapter.startswith("adapter_sim/")
    ):
        raise ValueError("Expected only online SwarmDeck simulated robots")
    mapping = robot.get("live_mapping")
    mission = mapping.get("mission_id") if isinstance(mapping, dict) else None
    peer = robot.get("peer_slam")
    if (
        not isinstance(mission, str)
        or not mission.strip()
        or (isinstance(peer, dict) and peer.get("mission_id", mission) != mission)
    ):
        raise ValueError("Waiting for a single simulation mission")
    return mission


def validate_fleet(frame):
    robots = frame.get("robots") if isinstance(frame, dict) else None
    if not isinstance(robots, list) or not 1 <= len(robots) <= 6:
        raise ValueError("Waiting for the simulation fleet")
    expected = {f"robot_{i}" for i in range(len(robots))}
    missions = {robot_mission(r) for r in robots}
    if len(missions) != 1 or {r["robot_id"] for r in robots} != expected:
        raise ValueError("Waiting for a single simulation mission")
    return expected, next(iter(missions))


def goal_allowed(station, rid, data):
    if station.phase != "running":
        return False
    state = station.display()
    return (
        station.phase == "running"
        and state.get("mode") != "disabled"
        and state.get("charge") != 0
        and state.get("fault") != rid
        and (
            state.get("mode") != "known"
            or (
                data.get("explore_if_unknown", False) is False
                and data.get("explore_here", False) is False
            )
        )
    )


def denied(status):
    # A transport pause does not invalidate the participant's pairing.
    headers = {"Retry-After": "1"} if status == 503 else {}
    return Response(status_code=status, headers=headers)


async def fetch_hls(media, url, query, headers, jar, access_status):
    # MediaMTX negotiates cookies over redirects. Keep these on the private
    # loopback tunnel, isolated by trial and camera, including on LL-HLS parts.
    target = httpx.URL(url, params=query)
    for _ in range(4):
        if (status := access_status()) != 200:
            return denied(status)
        req = media.build_request("GET", target, headers=headers, timeout=35)
        req.headers.pop("cookie", None)
        if jar:
            req.headers["cookie"] = "; ".join(f"{k}={v}" for k, v in jar.items())
        upstream = await media.send(req, follow_redirects=False)
        if (status := access_status()) != 200:
            return denied(status)
        for item in upstream.cookies.jar:
            if item.value is not None:
                jar[item.name] = item.value
        if upstream.status_code not in (301, 302, 303, 307, 308):
            return upstream
        if not upstream.next_request:
            return Response(status_code=502)
        redirect = upstream.next_request.url
        # Never forward cookies off-stream. Redirects may only change the query.
        if target.copy_with(query=None) != redirect.copy_with(query=None):
            return Response(status_code=502)
        target = redirect
    return Response(status_code=502)


def create_app(console, backend, dist, client, media):
    station = console.station
    host = console.dashboard.split("//")[1]
    cookie = "ideas_" + str(console.pairing_port)
    source = "http://" + console.host
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
    access = None
    trial = None
    robots = set()
    mission = None
    verified = None
    lock = asyncio.Lock()
    probe_lock = asyncio.Lock()
    stream_cookies = {}
    chunks = set()

    @app.middleware("http")
    async def local_only(request: Request, call_next):
        if request.headers.getlist("host") != [host] or request.headers.getlist(
            "origin"
        ) not in ([], [console.dashboard]):
            return Response(status_code=403)
        if (
            request.method != "GET"
            and request.headers.get("origin") != console.dashboard
        ):
            return Response(status_code=403)
        try:
            response = await call_next(request)
        except (httpx.HTTPError, httpx.InvalidURL):
            return Response(status_code=502)
        response.headers["X-Frame-Options"] = "DENY"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.get("/")
    async def index(request: Request):
        if request.url.query != "ideas=1":
            return RedirectResponse("/?ideas=1")
        return FileResponse(dist / "index.html")

    app.mount("/assets", StaticFiles(directory=dist / "assets"))

    def runtime_status(owner):
        runtime = getattr(station, "runtime", None)
        if runtime is None:
            return 200
        if hasattr(runtime, "access_status"):
            return runtime.access_status(station.meta, owner)
        return 200 if runtime.matches(station.meta, owner) else 409

    def access_status(req):
        if not (
            access
            and secrets.compare_digest(
                req.cookies.get(cookie, "").encode(), access.encode()
            )
            and trial == station.operator
            and station.phase == "running"
            and station.clock() - station.started < station.meta["duration"]
            and len(robots) == station.meta["robots"]
        ):
            return 403
        return runtime_status(mission)

    def active(req):
        return access_status(req) == 200

    async def mission_status(force=False):
        nonlocal verified
        async with probe_lock:
            started = time.monotonic()
            if not force and verified is not None and started - verified < 1:
                return 200
            verified = None
            try:
                frame = (
                    (await client.get(backend + FLEET_IDENTITY, timeout=3))
                    .raise_for_status()
                    .json()
                )
                if validate_fleet(frame) != (robots, mission):
                    return 409
                if time.monotonic() - started > FRESH:
                    return 503
                verified = started
                return 200
            except httpx.HTTPError:
                return 503
            except (KeyError, TypeError, AttributeError, ValueError):
                return 409

    async def same_mission(force=False):
        return await mission_status(force) == 200

    async def operator(request, path, body):
        nonlocal access, trial, robots, mission, verified
        headers = {
            "Origin": console.dashboard,
            "Authorization": request.headers.get("authorization", ""),
            "Content-Type": request.headers.get("content-type", "application/json"),
        }
        async with lock:
            token = station.operator
            if not token or not secrets.compare_digest(
                headers["Authorization"].encode(), ("Bearer " + token).encode()
            ):
                return Response(status_code=403)
            first = trial != token
            if first:
                if path != "/status" or station.phase not in ("ready", "running"):
                    return Response(status_code=403)
                started = time.monotonic()
                try:
                    frame = (
                        (await client.get(backend + FLEET_IDENTITY, timeout=3))
                        .raise_for_status()
                        .json()
                    )
                    fleet, owner = validate_fleet(frame)
                    if time.monotonic() - started > FRESH:
                        return denied(503)
                    if len(fleet) != station.meta["robots"]:
                        return Response(status_code=409)
                    if (status := runtime_status(owner)) != 200:
                        return denied(status)
                except (
                    KeyError,
                    TypeError,
                    AttributeError,
                    ValueError,
                    httpx.HTTPError,
                ):
                    return denied(503)
            elif not secrets.compare_digest(
                request.cookies.get(cookie, "").encode(), access.encode()
            ):
                return Response(status_code=403)
            upstream = await client.post(source + path, headers=headers, content=body)
            response = Response(
                upstream.content,
                status_code=upstream.status_code,
                media_type="application/json",
            )
            if first and upstream.status_code == 200 and token == station.operator:
                if (status := runtime_status(owner)) != 200:
                    return denied(status)
                if time.monotonic() - started > FRESH:
                    return denied(503)
                trial, robots, mission, verified = token, fleet, owner, started
                stream_cookies.clear()
                chunks.clear()
                access = secrets.token_urlsafe(32)
                response.set_cookie(cookie, access, httponly=True, samesite="strict")
            return response

    @app.api_route("/{rest:path}", methods=["GET", "POST"])
    async def proxy(request: Request, rest: str):
        path = "/" + rest
        if request.method == "GET" and rest in PUBLIC:
            return (
                FileResponse(dist / rest)
                if (dist / rest).is_file()
                else Response(status_code=404)
            )
        if ".." in rest or "%" in rest or "\\" in rest:
            return Response(status_code=403)
        body = b""
        if request.method == "POST":
            limit = 250000 if path == "/mirror" else 16384
            async for part in request.stream():
                if len(body) + len(part) > limit:
                    return Response(status_code=413)
                body += part
            if path in TRIAL:
                return await operator(request, path, body)
        if (status := access_status(request)) != 200:
            return denied(status)
        query = request.query_params.multi_items()
        if request.method == "GET":
            read = READ.fullmatch(path)
            if not read or read["robot"] and read["robot"] not in robots:
                return Response(status_code=403)
            if read["mission"] and read["mission"] != mission:
                return Response(status_code=403)
            if read["chunk"] and read["chunk"] not in chunks:
                return Response(status_code=403)
            if any(
                (key == "session_id" and value != mission)
                or (key == "robot_id" and value not in robots)
                for key, value in query
            ):
                return Response(status_code=403)
            if (
                path.startswith("/api/map/optimized/robot:")
                and path.split(":", 1)[1] not in robots
            ):
                return Response(status_code=403)
            # The unfiltered catalogue can include historical sessions.
            if path == "/api/autonomy/replicas/components":
                query = [("session_id", mission)]
            if (
                path == "/api/map/gaussians"
                and "session_id" not in request.query_params
            ):
                query.append(("session_id", mission))
        elif whep := WHEP.fullmatch(path):
            if whep[1] not in robots:
                return Response(status_code=403)
        else:
            camera = CAMERA.fullmatch(path)
            goal = GOAL.fullmatch(path)
            if not camera and not (goal and goal[1] == mission):
                return Response(status_code=403)
            try:
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise ValueError()
                rid = camera[1] if camera else data.get("robot_id")
                if rid not in robots or not goal_allowed(station, rid, data):
                    return Response(status_code=403)
                json.dumps(data, allow_nan=False)
            except (TypeError, ValueError, RecursionError):
                return Response(status_code=400)
        fleet_status = await mission_status(request.method == "POST")
        if (status := access_status(request)) != 200:
            return denied(status)
        if fleet_status != 200:
            return denied(fleet_status)
        headers = {
            h: request.headers[h]
            for h in ("content-type", "if-none-match", "range")
            if h in request.headers
        }
        if request.method == "GET" and read["robot"]:
            upstream = await fetch_hls(
                media,
                backend + path,
                query,
                headers,
                stream_cookies.setdefault(read["robot"], {}),
                lambda: access_status(request),
            )
            if isinstance(upstream, Response):
                return upstream
        else:
            upstream = await client.request(
                request.method,
                backend + path,
                params=query,
                headers=headers,
                content=body,
                timeout=35,
            )
        if (status := access_status(request)) != 200:
            return denied(status)
        if (
            path.startswith("/api/autonomy/replicas/components/stream/")
            and upstream.status_code == 200
        ):
            # A chunk URL has no mission ID. Authorize only digests the live
            # stream announced to this participant during the current trial.
            try:
                page = upstream.json()
                if (
                    page["session_id"] != mission
                    or page["kind"] != "replica_stream_page"
                ):
                    return Response(status_code=502)
                chunks.update(
                    {c["sha256"] for s in page["submaps"] for c in s["chunks"]}
                )
            except (KeyError, TypeError, ValueError, RecursionError):
                return Response(status_code=502)
        keep = {
            h: upstream.headers[h] for h in RESPONSE_HEADERS if h in upstream.headers
        }
        return Response(
            upstream.content, status_code=upstream.status_code, headers=keep
        )

    @app.websocket("/ws")
    async def ws(channel: WebSocket):
        if (
            channel.headers.getlist("host") != [host]
            or channel.headers.getlist("origin") != [console.dashboard]
            or not active(channel)
            or not await same_mission(True)
            or not active(channel)
        ):
            await channel.close(code=1008)
            return
        await channel.accept()
        try:
            async with websockets.connect(
                backend.replace("http:", "ws:") + "/ws",
                max_size=16 * 1024 * 1024,
                open_timeout=5,
                close_timeout=1,
            ) as remote:

                async def receive():
                    while active(channel):
                        raw = await channel.receive_text()
                        if len(raw) > 8192:
                            return
                        msg = json.loads(raw)
                        if permitted_command(msg, robots):
                            if not await same_mission(True) or not active(channel):
                                return
                            await remote.send(json.dumps(msg, allow_nan=False))

                async def broadcast():
                    async for raw in remote:
                        if (
                            not active(channel)
                            or not await same_mission()
                            or not active(channel)
                        ):
                            return
                        msg = json.loads(raw)
                        if msg.get("type") == "fleet_change" and validate_fleet(
                            msg
                        ) != (robots, mission):
                            return
                        if msg.get("type") == "robot_state" and (
                            robot_mission(msg) != mission
                            or msg.get("robot_id") not in robots
                        ):
                            return
                        if msg.get("type") in (
                            "fleet_change",
                            "robot_state",
                            "command_result",
                            "network_patch",
                            "network_clear",
                            "robot_map_reset",
                            "alert",
                            "alert_clear",
                        ):
                            await channel.send_text(raw)

                async def watch():
                    # Retire idle sockets even without an incoming frame.
                    while active(channel) and await same_mission():
                        await asyncio.sleep(0.25)

                tasks = [
                    asyncio.create_task(fn()) for fn in (receive, broadcast, watch)
                ]
                try:
                    await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
        except (
            WebSocketDisconnect,
            OSError,
            websockets.WebSocketException,
            TimeoutError,
        ):
            pass
        finally:
            if (
                channel.application_state.name == "CONNECTED"
                and channel.client_state.name == "CONNECTED"
            ):
                # A browser can close between the state check and ASGI send.
                with suppress(WebSocketDisconnect, OSError):
                    await channel.close()

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5294)
    parser.add_argument("--backend-port", type=int, default=5273)
    parser.add_argument(
        "--sessions", type=Path, default=ROOT / "sessions" / "ideas-pretests"
    )
    parser.add_argument("--open", action="store_true")
    parser.add_argument(
        "--benchbot",
        action="store_true",
        help="Manage only the dedicated IDEaS study sandbox",
    )
    parser.add_argument(
        "--smart-eye-host",
        help="Opt in to clock samples from an approved Smart Eye host",
    )
    args = parser.parse_args()
    dist = ROOT / "ui" / "dist"
    if not (dist / "index.html").is_file():
        parser.error("Build the dashboard with npm --prefix ui run build")
    backend = f"http://127.0.0.1:{args.backend_port}"
    with httpx.Client(trust_env=False, timeout=5) as probe:
        try:
            names, _ = validate_fleet(
                probe.get(backend + FLEET_IDENTITY).raise_for_status().json()
            )
        except (
            httpx.HTTPError,
            ValueError,
            TypeError,
            KeyError,
            AttributeError,
        ) as exc:
            if not args.benchbot:
                parser.error(
                    f"Check the Benchbot SSH tunnel and fleet at {backend}: {exc}"
                )
            names = []
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", args.port))
        port = sock.getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        with ideas_console.server(args.sessions.resolve(), origin) as console:
            console.pairing_port = port
            console.station.eye_host = args.smart_eye_host
            if args.benchbot:
                from ideas_runtime import Runtime

                console.station.runtime = Runtime(backend, validate_fleet)
                console.station.runtime.start()
            url = f"http://{console.host}/#{console.station.key}"
            thread = threading.Thread(
                target=console.serve_forever, args=(0.1,), daemon=True
            )
            thread.start()
            client = httpx.AsyncClient(trust_env=False)
            media = httpx.AsyncClient(trust_env=False)
            app = create_app(console, backend, dist, client, media)

            @asynccontextmanager
            async def lifespan(app):
                async with client, media:
                    print(f"Experimenter (private) {url}", flush=True)
                    print(
                        f"Participant {origin}/?ideas=1 · {len(names)} simulated robots",
                        flush=True,
                    )
                    if args.open:
                        webbrowser.open_new_tab(url)
                    yield

            app.router.lifespan_context = lifespan
            try:
                config = uvicorn.Config(app, access_log=False, log_level="warning")
                uvicorn.Server(config).run(sockets=[sock])
            finally:
                console.shutdown()
                thread.join()
                if console.station.runtime:
                    console.station.runtime.close()


if __name__ == "__main__":
    main()
