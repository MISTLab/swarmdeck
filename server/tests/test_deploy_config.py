"""Static contracts for the operator-side robot deployment configuration."""

import re
import http.server
import os
import subprocess
import threading
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
FLEET_ENV = REPO / "deploy/fleet.env"
PROFILE_DIR = REPO / "deploy/robots"
COMPOSE_DIR = REPO / "deploy/compose"

SHARED_KEYS = {
    "BACKEND_HOST",
    "BACKEND_PORT",
    "MEDIA_RTSP_PORT",
    "VIDEO_BITRATE_KBPS",
    "VIDEO_FPS",
    "VIDEO_WIDTH",
    "VIDEO_HEIGHT",
}
LEGACY_KEYS = {"MEDIA_HOST", "ASLAN_REPO", "BOTMAN_REPO", "SPOT_REPO"}

COMPOSE_BY_PROFILE = {
    "aslan": "docker-compose.robot-aslan.yml",
    "botman": "docker-compose.robot-botman.yml",
    "scout": "docker-compose.robot-ros1.yml",
    "spot": "docker-compose.robot-spot.yml",
}


def _assigned_defaults(source: str) -> set[str]:
    return set(re.findall(r'^:\s+"\$\{([A-Z][A-Z0-9_]*):=', source, re.MULTILINE))


def _env_keys(source: str) -> set[str]:
    match = re.search(r'DEPLOY_ENV_KEYS="(.*?)"', source, re.DOTALL)
    assert match is not None
    return set(re.findall(r"\b[A-Z][A-Z0-9_]*\b", match.group(1)))


def test_shared_defaults_live_only_in_fleet_config():
    fleet_defaults = _assigned_defaults(FLEET_ENV.read_text())
    assert fleet_defaults == SHARED_KEYS

    for profile in PROFILE_DIR.glob("*.env"):
        source = profile.read_text()
        assert _assigned_defaults(source).isdisjoint(SHARED_KEYS)
        assert _env_keys(source).isdisjoint(SHARED_KEYS)


def test_profile_override_keys_have_a_robot_side_consumer():
    import yaml

    helper_source = "\n".join(
        (REPO / path).read_text()
        for path in ("scripts/scout-up", "scripts/aslan-build-overlay")
    )

    def compose_source_with_includes(path, visited=None):
        path = path.resolve()
        visited = set() if visited is None else visited
        if path in visited:
            return ""
        visited.add(path)
        source = path.read_text()
        document = yaml.safe_load(source) or {}
        included = []
        for entry in document.get("include", []):
            include_path = entry if isinstance(entry, str) else entry["path"]
            included.append(
                compose_source_with_includes(path.parent / include_path, visited)
            )
        for service in (document.get("services") or {}).values():
            extends = service.get("extends") or {}
            if isinstance(extends, dict) and extends.get("file"):
                included.append(
                    compose_source_with_includes(path.parent / extends["file"], visited)
                )
        return "\n".join([source, *included])

    for name, compose_name in COMPOSE_BY_PROFILE.items():
        profile_source = (PROFILE_DIR / f"{name}.env").read_text()
        consumer_source = (
            compose_source_with_includes(COMPOSE_DIR / compose_name) + helper_source
        )
        unused = {
            key
            for key in _env_keys(profile_source)
            if re.search(rf"\b{re.escape(key)}\b", consumer_source) is None
        }
        assert not unused, f"{name} exports unused variables: {sorted(unused)}"


def test_deployment_uses_one_repo_key_and_no_separate_media_host():
    deployment_source = "\n".join(
        path.read_text()
        for root in (PROFILE_DIR, COMPOSE_DIR, REPO / "scripts")
        for path in root.iterdir()
        if path.is_file()
    )
    assert not (
        LEGACY_KEYS & set(re.findall(r"\b[A-Z][A-Z0-9_]*\b", deployment_source))
    )
    for compose_name in COMPOSE_BY_PROFILE.values():
        compose = (COMPOSE_DIR / compose_name).read_text()
        assert "BACKEND_HOST" in compose
        assert "ROBOT_REPO" in compose


def test_compose_profiles_define_backend_identity_for_readiness_checks():
    for name in COMPOSE_BY_PROFILE:
        source = (PROFILE_DIR / f"{name}.env").read_text()
        assert re.search(r'^:\s+"\$\{DEPLOY_ROBOT_ID:=', source, re.MULTILINE)

    deploy = (REPO / "scripts/deploy").read_text()
    remote = (REPO / "scripts/deploy-remote").read_text()
    verifier = (REPO / "scripts/deploy-verify").read_text()
    assert '"$BACKEND_HOST" "$BACKEND_PORT" "$DEPLOY_ROBOT_ID"' in deploy
    assert '"$repo/scripts/deploy-verify"' in remote
    assert "/api/fleet" in verifier
    assert "State.Health" in verifier


def test_simulation_images_can_be_isolated_from_shared_local_tags():
    compose = (COMPOSE_DIR / "docker-compose.yml").read_text()
    expected = {
        "SWARMDECK_SERVER_IMAGE": "swarmdeck-server:local",
        "SWARMDECK_UI_IMAGE": "swarmdeck-ui:local",
        "SWARMDECK_AGENT_IMAGE": "swarmdeck-agent:local",
        "SWARMDECK_ARGOS_IMAGE": "swarmdeck-argos:local",
        "SWARMDECK_SIM_IMAGE": "swarmdeck-sim:local",
        "SWARMDECK_FAST_LIVO2_IMAGE": "swarmdeck-fast-livo2:local",
        "SWARMDECK_DUCK_DETECTOR_IMAGE": "swarmdeck-duck-detector:cpu",
        "SWARMDECK_DRONE_IMAGE": "swarmdeck-drone:local",
        "SWARMDECK_CSLAM_IMAGE": "swarmdeck-cslam:planning",
        "SWARMDECK_MAPPING_IMAGE": "swarmdeck-mapping:mola-native",
    }

    for variable, default in expected.items():
        declaration = f'image: "${{{variable}:-{default}}}"'
        assert declaration in compose, f"missing isolated image override: {variable}"
    assert (
        compose.count('image: "${SWARMDECK_SERVER_IMAGE:-swarmdeck-server:local}"') == 2
    )


def test_scout_deployment_has_clean_refresh_and_native_opt_out():
    deploy = (REPO / "scripts/deploy").read_text()
    scout = (REPO / "scripts/scout-up").read_text()
    profile = (PROFILE_DIR / "scout.env").read_text()

    assert "--no-native-reset" in deploy
    assert "SCOUT_NATIVE_RESET" in profile
    assert "SCOUT_CONTAINER_RESET" in profile
    assert "reset_native_graph" in scout
    assert '"${compose[@]}" down --remove-orphans' in scout
    assert '"${compose[@]}" up -d --force-recreate --remove-orphans' in scout
    assert 'docker rm -f "$container"' in scout
    assert "--project-name swarmdeck" in (REPO / "scripts/deploy-remote").read_text()


def test_hardware_camera_policy_is_h264_640x480_without_jpeg_fallback():
    media_scripts = [
        (REPO / "adapters/media/ros1_rtsp.py").read_text(),
        (REPO / "adapters/media/ros2_rtsp.py").read_text(),
    ]
    for source in media_scripts:
        assert "videoscale" in source
        assert "width={width},height={height}" in source
        assert "x264enc tune=zerolatency speed-preset=ultrafast" in source

    for compose_name in COMPOSE_BY_PROFILE.values():
        source = (COMPOSE_DIR / compose_name).read_text()
        assert '"${VIDEO_WIDTH:-640}"' in source
        assert '"${VIDEO_HEIGHT:-480}"' in source

    for path in (
        REPO / "adapters/adapter_ros1/adapter_ros1.py",
        REPO / "adapters/adapter_ros2/adapter_ros2.py",
        REPO / "adapters/adapter_sim/adapter_sim.py",
        REPO / "ui/src/lib/components/video/CameraPanel.svelte",
    ):
        source = path.read_text()
        assert "/api/adapter/camera" not in source
        assert "/api/camera/" not in source


def test_planning_overlay_uses_an_isolated_reachable_webrtc_candidate():
    base = (COMPOSE_DIR / "docker-compose.yml").read_text()
    planning = (COMPOSE_DIR / "docker-compose.planning-test.yml").read_text()

    port = "${SWARMDECK_TEST_MEDIA_PORT:-8190}"
    assert f'MTX_WEBRTCLOCALUDPADDRESS: ":{port}"' in planning
    assert f'MTX_WEBRTCLOCALTCPADDRESS: ":{port}"' in planning
    assert f'"{port}:{port}/udp"' in planning
    assert f'"{port}:{port}/tcp"' in planning
    assert "MEDIAMTX_TEST_WEBRTC_HOST" in planning
    assert "MEDIAMTX_WEBRTC_HOST:-192.168.1.161" in planning
    assert "benchbot.yannbouteiller.com" not in planning
    assert "swarmdeck-ui:planning" in planning
    assert '"8189:8189/udp"' not in planning
    assert '"8189:8189/tcp"' not in planning
    assert '"${SWARMDECK_ICE_PORT:-8189}:8189/udp"' in base
    assert '"${SWARMDECK_ICE_PORT:-8189}:8189/tcp"' in base


def test_ui_proxies_same_origin_h264_hls_without_exposing_media_port():
    nginx = (REPO / "deploy/docker/nginx.conf").read_text()
    planning = (COMPOSE_DIR / "docker-compose.planning-test.yml").read_text()
    package = (REPO / "ui/package.json").read_text()

    assert "^/hls/([^/]+)/(.*)$" in nginx
    assert "http://mediamtx:8888" in nginx
    assert "proxy_redirect ~^/(.*)$ /hls/$1;" in nginx
    assert "absolute_redirect off;" in nginx
    assert "proxy_buffering off" in nginx
    assert "proxy_cache off" in nginx
    assert '"8888:8888"' not in planning
    assert '"hls.js": "1.7.2"' in package


def test_spot_deployment_declares_camera_service_and_topics():
    compose = (COMPOSE_DIR / "docker-compose.robot-spot.yml").read_text()
    assert "-r" in compose
    assert "__ns:=/d435" in compose
    assert "/d435/camera/color/image_raw/compressed" in compose
    assert "/d435/camera/color/image_raw" in compose
    spot_env = (PROFILE_DIR / "spot.env").read_text()
    assert "swarmdeck-spot-camera" in spot_env


class _FleetHandler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):  # noqa: N802 - stdlib handler API
        if self.path != "/api/fleet":
            self.send_response(404)
            self.end_headers()
            return
        body = b'{"robots":[{"robot_id":"botman_0","online":true}]}'
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args):
        return


def test_deploy_verify_checks_live_backend_registration():
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _FleetHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        result = subprocess.run(
            [
                str(REPO / "scripts/deploy-verify"),
                str(REPO),
                "",
                "127.0.0.1",
                str(server.server_port),
                "botman_0",
                "5",
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=10,
        )
    finally:
        server.shutdown()
        thread.join(timeout=2)

    assert result.returncode == 0, result.stderr
    assert "registered and reporting live state" in result.stdout


def test_deploy_verify_accepts_running_healthy_containers(tmp_path):
    fake_docker = tmp_path / "docker"
    fake_docker.write_text("""#!/usr/bin/env bash
set -eu
[[ $1 == inspect && $2 == -f ]] || exit 2
case $3 in
  '{{.State.Status}}') echo running ;;
  '{{if .State.Health}}{{.State.Health.Status}}{{end}}') echo healthy ;;
  *) echo "$FAKE_REPO" ;;
esac
""")
    fake_docker.chmod(0o755)

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _FleetHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        environment = os.environ.copy()
        environment["PATH"] = f"{tmp_path}:{environment['PATH']}"
        environment["FAKE_REPO"] = str(REPO)
        result = subprocess.run(
            [
                str(REPO / "scripts/deploy-verify"),
                str(REPO),
                "adapter media",
                "127.0.0.1",
                str(server.server_port),
                "botman_0",
                "5",
            ],
            check=False,
            capture_output=True,
            text=True,
            env=environment,
            timeout=10,
        )
    finally:
        server.shutdown()
        thread.join(timeout=2)

    assert result.returncode == 0, result.stderr


def test_robot_health_probes_are_bounded_and_keep_cloud_transport_separate():
    import shlex
    import xml.etree.ElementTree as ET

    import yaml

    for robot in ("botman", "aslan", "asimov"):
        services = yaml.safe_load(
            (COMPOSE_DIR / f"docker-compose.robot-{robot}.yml").read_text()
        )["services"]
        for name, service in services.items():
            check = service.get("healthcheck", {}).get("test", [""])[-1]
            if "ros2 " not in check:
                continue
            words = shlex.split(check)
            for i, word in enumerate(words):
                if word == "ros2":
                    assert words[i - 4 : i] == [
                        "timeout",
                        "--signal=SIGINT",
                        "--kill-after=1s",
                        "4s",
                    ]
            if robot in ("botman", "aslan"):
                assert "export FASTRTPS_DEFAULT_PROFILES_FILE=" in check
                assert "/fastdds_local_udp_only.xml" in check
                assert any(":/app/swarmdeck:ro" in v for v in service["volumes"])
        if robot in ("botman", "aslan"):
            for name in ("adapter", "lidar", "slam", "nav2"):
                assert services[name]["environment"][
                    "FASTRTPS_DEFAULT_PROFILES_FILE"
                ].endswith("/fastdds_local_large_data.xml")

    for profile_name in ("fastdds_udp_only.xml", "fastdds_local_udp_only.xml"):
        root = ET.parse(REPO / "deploy/dds" / profile_name)
        ns = {"dds": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
        transports = root.findall(".//dds:transport_descriptor", ns)
        assert [entry.findtext("dds:type", namespaces=ns) for entry in transports] == [
            "UDPv4"
        ]
        participant = root.find(".//dds:participant", ns)
        assert participant.attrib["is_default_profile"] == "true"
        assert (
            participant.findtext("dds:rtps/dds:useBuiltinTransports", namespaces=ns)
            == "false"
        )
        assert participant.findtext(
            "dds:rtps/dds:userTransports/dds:transport_id", namespaces=ns
        ) == transports[0].findtext("dds:transport_id", namespaces=ns)


def test_hardware_robots_isolate_single_robot_fastdds_to_loopback():
    import yaml

    non_ros_services = {"duck_detector", "peer_mola_mapping"}
    allowed_local_profiles = {
        "/app/swarmdeck/deploy/dds/fastdds_local_large_data.xml",
        "/app/swarmdeck/deploy/dds/fastdds_local_udp_only.xml",
        "/app/swarmdeck/deploy/dds/fastdds_local_jazzy_humble_interop.xml",
    }

    for robot in ("aslan", "botman"):
        services = yaml.safe_load(
            (COMPOSE_DIR / f"docker-compose.robot-{robot}.yml").read_text()
        )["services"]
        for name, service in services.items():
            if name in non_ros_services:
                continue
            env = service.get("environment") or {}
            profile = env.get("FASTRTPS_DEFAULT_PROFILES_FILE")
            if name == "peer_mapping":
                assert profile == "/app/deploy/dds/fastdds_peer_eno1_interop.xml"
                continue
            assert (
                profile in allowed_local_profiles
            ), f"{robot}.{name} must use a loopback FastDDS profile, got {profile!r}"
            volumes = service.get("volumes") or []
            assert any(
                ":/app/swarmdeck:ro" in v or ":/app/swarmdeck/deploy/dds:ro" in v
                for v in volumes
            ), f"{robot}.{name} must mount deploy/dds for {profile}"
            if name == "mgg":
                assert (
                    profile
                    == "/app/swarmdeck/deploy/dds/fastdds_local_jazzy_humble_interop.xml"
                )
                assert (
                    env.get("SWARMDECK_PEER_DDS_PROFILE")
                    == "/app/swarmdeck/deploy/dds/fastdds_peer_eno1_interop.xml"
                )


def test_healthcheck_deadline_kills_a_probe_that_ignores_shutdown(tmp_path):
    import shlex
    import signal
    import sys

    import yaml

    check = yaml.safe_load(
        (COMPOSE_DIR / "docker-compose.robot-botman.yml").read_text()
    )["services"]["nav2"]["healthcheck"]["test"][-1]
    words = shlex.split(check)
    start = words.index("timeout")
    prefix = words[start : words.index("ros2", start)]
    ready = tmp_path / "ready"
    code = (
        "import signal,time,pathlib; "
        "signal.signal(signal.SIGINT,signal.SIG_IGN); "
        "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
        f"pathlib.Path({str(ready)!r}).touch(); time.sleep(30)"
    )
    process = subprocess.Popen(
        [*prefix, sys.executable, "-c", code], start_new_session=True
    )
    try:
        assert process.wait(timeout=8) in (-signal.SIGKILL, 128 + signal.SIGKILL)
        assert ready.exists(), "probe must start before its deadline expires"
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
