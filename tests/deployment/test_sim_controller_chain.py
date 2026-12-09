from pathlib import Path
import pytest
from tools.sim_controller_chain import isolate, SERVICES


def model():
    s = {
        n: {
            "image": "sha256:" + "1" * 64,
            "network_mode": "host",
            "ports": ["8080:8080"],
            "privileged": True,
            "devices": ["/dev/foo"],
            "volumes": [],
            "environment": {},
        }
        for n in SERVICES
    }
    s["server"]["command"] = ["python", "--config", "/old"]
    return {"services": s, "volumes": {"peer_maps": {}}}


def test_chain_uses_real_services_in_private_namespace_without_hardware():
    d = isolate(
        model(), Path("/tmp/p1-brake-chain-test"), "bunker", "sha256:" + "2" * 64
    )
    assert set(d["services"]) == set(SERVICES)
    assert d["services"]["sim"]["network_mode"] == "none"
    for name, s in d["services"].items():
        assert s["network_mode"] in ("none", "service:sim")
        assert not s["privileged"] and "ports" not in s and "devices" not in s
        assert "qualified" not in s["environment"]
        assert s["environment"]["SWARMDECK_ROBOT_COUNT"] == "1"
    assert d["volumes"]["peer_maps"]["name"] == "p1-brake-chain-test_peer_maps"


def test_mutable_images_rejected():
    m = model()
    m["services"]["mgg"]["image"] = "mgg:latest"
    with pytest.raises(ValueError, match="immutable"):
        isolate(m, Path("/tmp/p1-brake-test"), "spot", "sha256:" + "2" * 64)


def test_hardware_socket_mount_rejected():
    m = model()
    m["services"]["sim"]["volumes"] = [
        {
            "type": "bind",
            "source": "/var/run/docker.sock",
            "target": "/var/run/docker.sock",
        }
    ]
    with pytest.raises(ValueError, match="unsafe"):
        isolate(m, Path("/tmp/p1-brake-test"), "spot", "sha256:" + "2" * 64)


def test_config_uses_existing_private_mount_not_new_file_under_readonly_configs():
    m = model()
    for service in m["services"].values():
        service["volumes"] = [
            {
                "type": "bind",
                "source": "/frozen/configs",
                "target": "/app/configs",
                "read_only": True,
            }
        ]
    d = isolate(m, Path("/tmp/p1-brake-test"), "bunker", "sha256:" + "2" * 64)
    for service in d["services"].values():
        assert service["environment"]["SWARMDECK_CONFIG"] == "/brake/config.json"
        assert not any(
            v["target"].startswith("/app/configs/") for v in service["volumes"]
        )
    assert d["services"]["server"]["command"][-1] == "/brake/config.json"


def test_test_withdrawal_is_strictly_newer_than_admitted_certificate():
    from tools.sim_controller_chain import invalidation_revision
    from adapters.test.test_local_path import executing

    splicer, path = executing()
    splicer.note_invalidation(
        path.session_id, path.epoch, path.sequence_id, path.map_revision
    )
    assert not splicer.executing_invalidated
    splicer.note_invalidation(
        path.session_id,
        path.epoch,
        path.sequence_id,
        invalidation_revision(path.map_revision),
    )
    assert splicer.executing_invalidated
    with pytest.raises(ValueError):
        invalidation_revision((1 << 64) - 1)


def test_driver_pause_is_acknowledged_only_after_host_action(tmp_path):
    from tools.sim_controller_chain import wait_for_driver

    (tmp_path / "pause-planner.request").write_text("request")

    class Process:
        returncode = 0
        calls = 0

        def poll(self):
            self.calls += 1
            return None if self.calls == 1 else 0

    actions = []

    def pause():
        assert not (tmp_path / "pause-planner.ack").exists()
        actions.append("paused")

    wait_for_driver(Process(), tmp_path, pause)
    assert actions == ["paused"]
    assert (tmp_path / "pause-planner.ack").exists()


def test_failed_pause_never_acknowledges(tmp_path):
    from tools.sim_controller_chain import wait_for_driver

    (tmp_path / "pause-planner.request").write_text("request")

    class Process:
        def poll(self):
            return None

    def pause():
        raise RuntimeError("pause failed")

    with pytest.raises(RuntimeError, match="pause failed"):
        wait_for_driver(Process(), tmp_path, pause)
    assert not (tmp_path / "pause-planner.ack").exists()
