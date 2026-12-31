"""Measured braking failures remain failures; no physical robot targets."""

import copy
import pytest
from tools.sim_braking import analyze, validate_target


def samples(direction="forward", platform="bunker"):
    limit = 0.15 if direction == "reverse" else 0.6
    sign = -1 if direction == "reverse" else 1
    rows = []
    x = 0.0
    previous = 0.0
    for i in range(41):
        t = i / 10
        speed = min(limit, t * 3) if t <= 2 else max(0.0, limit - (t - 2))
        if i:
            x += sign * (previous + speed) * 0.05
        rows.append(
            dict(kind="truth", t=t, x=x, y=0.0, speed=speed, forward_speed=sign * speed)
        )
        vx = sign * limit if t < 2 else 0.0
        rows.append(dict(kind="command", t=t, vx=vx))
        rows.append(dict(kind="topic_command_observation", t=t, vx=vx))
        previous = speed
    rows.append(dict(kind="stop", t=2.0))
    return rows


@pytest.mark.parametrize("platform", ["bunker", "scout_mini", "spot"])
@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_signed_limit_and_sampled_braking_measurement(platform, direction):
    r = analyze(samples(direction, platform), platform, direction)
    assert r["measurement_valid"], r
    assert r["qualified"] is False
    assert r["scope"] == "simulator_direct_cmd_vel_actuator_only"
    assert r["observed_min_positive_deceleration_mps2"] == pytest.approx(
        0.5 if direction == "reverse" else 1.0
    )
    assert r["first_observed_speed_drop_delay_s"] == pytest.approx(0.1)
    assert r["sampled_stop_distance_m"] > 0


@pytest.mark.parametrize(
    "failure",
    [
        "under_speed",
        "wrong_direction",
        "gap",
        "duplicate",
        "no_stop",
        "two_stops",
        "no_zero",
        "no_receipt",
        "continues",
        "nan",
        "abort",
        "stale_stop",
    ],
)
def test_invalid_measurement_never_becomes_qualification(failure):
    rows = samples()
    if failure == "under_speed":
        for r in rows:
            if r["kind"] == "truth":
                r["forward_speed"] *= 0.5
    elif failure == "wrong_direction":
        for r in rows:
            if r["kind"] == "truth":
                r["forward_speed"] *= -1
    elif failure == "gap":
        rows = [r for r in rows if r["kind"] != "truth" or r["t"] != 2.1]
    elif failure == "duplicate":
        rows.insert(1, copy.deepcopy(rows[0]))
    elif failure == "no_stop":
        rows = [r for r in rows if r["kind"] != "stop"]
    elif failure == "two_stops":
        rows.append(dict(kind="stop", t=3.0))
    elif failure == "no_zero":
        rows = [r for r in rows if r["kind"] != "command" or r["vx"] != 0]
    elif failure == "no_receipt":
        rows = [r for r in rows if r["kind"] != "topic_command_observation"]
    elif failure == "continues":
        for r in rows:
            if r["kind"] == "truth" and r["t"] > 2:
                r["speed"] = 0.1
    elif failure == "nan":
        rows[0]["x"] = float("nan")
    elif failure == "abort":
        rows.append(dict(kind="abort", reason="publisher conflict"))
    elif failure == "stale_stop":
        rows[-1]["t"] = 100.0
    report = analyze(rows, "bunker", "forward")
    assert report["measurement_valid"] is False
    assert report["failures"]


def sandbox():
    return {
        "Image": "sha256:" + "a" * 64,
        "State": {"Running": True},
        "Config": {
            "Labels": {
                "com.docker.compose.project": "p1-brake-test",
                "com.docker.compose.service": "sim",
                "swarmdeck.braking.sandbox": "actuator-only",
                "swarmdeck.braking.robot": "robot_0",
                "swarmdeck.braking.platform": "bunker",
            },
            "Env": ["ROS_LOCALHOST_ONLY=1", "ROS_DISTRO=jazzy"],
        },
        "HostConfig": {
            "NetworkMode": "none",
            "Privileged": False,
            "Devices": [],
            "DeviceRequests": [],
            "PidMode": "",
        },
        "Mounts": [],
    }


def check(info, **overrides):
    values = dict(
        project="p1-brake-test",
        image="sha256:" + "a" * 64,
        robot="robot_0",
        platform="bunker",
    )
    values.update(overrides)
    validate_target(info, **values)


def test_verified_simulator_only_target():
    check(sandbox())


@pytest.mark.parametrize(
    "failure",
    [
        "hardware",
        "normal_project",
        "network",
        "privileged",
        "device",
        "socket",
        "host_pid",
        "image",
        "localhost",
        "label",
        "stopped",
    ],
)
def test_refuses_hardware_or_unreviewed_targets(failure):
    info = sandbox()
    if failure == "hardware":
        with pytest.raises(ValueError):
            check(info, robot="botman_0", platform="botman")
        return
    if failure == "normal_project":
        with pytest.raises(ValueError):
            check(info, project="swarmdeck")
        return
    if failure == "network":
        info["HostConfig"]["NetworkMode"] = "host"
    elif failure == "privileged":
        info["HostConfig"]["Privileged"] = True
    elif failure == "device":
        info["HostConfig"]["Devices"] = [{"PathOnHost": "/dev/ttyUSB0"}]
    elif failure == "socket":
        info["Mounts"] = [{"Source": "/var/run/docker.sock"}]
    elif failure == "host_pid":
        info["HostConfig"]["PidMode"] = "host"
    elif failure == "image":
        info["Image"] = "sha256:" + "b" * 64
    elif failure == "localhost":
        info["Config"]["Env"] = ["ROS_DISTRO=jazzy"]
    elif failure == "label":
        info["Config"]["Labels"]["swarmdeck.braking.platform"] = "spot"
    elif failure == "stopped":
        info["State"]["Running"] = False
    with pytest.raises(ValueError):
        check(info)


def test_late_zero_receipt_is_not_a_valid_stop():
    rows = samples()
    for r in rows:
        if r["kind"] == "topic_command_observation" and r["t"] >= 2:
            r["t"] += 0.3
    assert not analyze(rows, "bunker", "forward")["measurement_valid"]


def test_restart_during_stopping_fails():
    rows = samples() + [dict(kind="command", t=2.3, vx=0.6)]
    assert not analyze(rows, "bunker", "forward")["measurement_valid"]


def test_sandbox_reuses_real_platform_dynamics_without_navigation_or_fence_override(
    tmp_path,
):
    from tools.sim_braking_sandbox import specification, GENERATOR

    spec = specification(
        tmp_path, "p1-brake-test", "spot", "sha256:" + "a" * 64, "sha256:" + "b" * 64
    )
    assert set(spec["services"]) == {"sim", "argos"}
    for service in spec["services"].values():
        assert service["network_mode"] == "none"
        assert service["privileged"] is False
        assert "ports" not in service and "devices" not in service
        assert service["labels"]["swarmdeck.braking.platform"] == "spot"
    text = str(spec)
    assert "adapter_sim" not in text and "controller_server" not in text
    assert "qualified" not in text
    assert "swarmdeck_argos_bridge.py" in text and "argos3 -c" in text
    assert "build_indoor_world(floor=False)" in GENERATOR
    assert "generate_argos_xml" in GENERATOR


def test_measurement_does_not_claim_continuous_distance_bound_or_actuator_ack():
    report = analyze(samples(), "bunker", "forward")
    assert report["measurement_valid"]
    assert report["sampled_stop_distance_m"] == pytest.approx(0.18)
    assert "measured_stop_upper_m" not in report
    assert "observed_latency_upper_s" not in report
    assert "not an upper bound" in report["distance_semantics"]
    assert "not actuator acceptance" in report["command_observation_scope"]
    assert report["qualified"] is False


def test_preceding_sample_and_stop_time_alignment_remain_explicit():
    rows = samples()
    # Shift the issued/observed zero and declared stop between truth updates.
    for r in rows:
        if r["kind"] == "stop":
            r["t"] = 2.05
        elif r["kind"] in ("command", "topic_command_observation") and r["t"] >= 2:
            r["t"] += 0.05
    report = analyze(rows, "bunker", "forward")
    assert report["measurement_valid"], report
    assert report["sampled_distance_start_sim_s"] == 2.0
    assert report["stop_bracketing_samples_sim_s"] == [2.0, 2.1]
    assert report["stop_position_uncertainty_s"] == pytest.approx(0.05)
    assert report["sampled_distance_end_sim_s"] == report["rest_confirmed_sim_s"]


def test_legacy_receipt_label_is_not_silently_treated_as_actuator_ack():
    rows = samples()
    for r in rows:
        if r["kind"] == "topic_command_observation":
            r["kind"] = "received_command"
    report = analyze(rows, "bunker", "forward")
    assert not report["measurement_valid"]
    assert "zero command topic observation missing or delayed" in report["failures"]


def test_docker_process_readiness_parses_required_pid_column():
    from tools.sim_braking_sandbox import process_names

    assert process_names("PID COMMAND\n123 argos3\n124 bash\n") == ["argos3", "bash"]
    assert process_names(
        "PID COMMAND\n123 python3 /app/swarmdeck_argos_bridge.py --config /brake/config.json\n"
    )[0].startswith("python3 ")


def test_truth_twist_is_already_in_body_frame():
    from types import SimpleNamespace as N
    from tools.sim_braking import truth_sample
    import math

    msg = N(
        header=N(stamp=N(sec=1, nanosec=0), frame_id="world"),
        child_frame_id="robot_0/base_link",
        pose=N(
            pose=N(
                position=N(x=0, y=0, z=0),
                orientation=N(w=math.sqrt(0.5), x=0, y=0, z=math.sqrt(0.5)),
            )
        ),
        twist=N(twist=N(linear=N(x=0.6, y=0, z=0))),
    )
    row = truth_sample(msg, "robot_0")
    assert row["forward_speed"] == 0.6
    assert row["velocity_frame"] == "body"
    assert abs(row["yaw"] - math.pi / 2) < 1e-12


def test_truth_rejects_wrong_frame():
    from types import SimpleNamespace as N
    from tools.sim_braking import truth_sample

    with pytest.raises(ValueError, match="frame contract"):
        truth_sample(
            N(header=N(frame_id="odom"), child_frame_id="robot_0/base_link"), "robot_0"
        )
    with pytest.raises(ValueError, match="frame contract"):
        truth_sample(
            N(header=N(frame_id="world"), child_frame_id="robot_1/base_link"), "robot_0"
        )


def test_test_publisher_cadence_blocks_self_subscription_feedback_loop():
    from tools.sim_braking import CommandCadence

    c = CommandCadence()
    assert c.due(0.6, 0)
    assert not c.due(0.6, 0.001)
    assert not c.due(0.6, 0.049)
    assert c.due(0.6, 0.05)
    assert c.due(0, 0.051)  # Stop never waits for the refresh period.
    assert not c.due(0, 0.052)
    assert c.due(0, 0.102)
