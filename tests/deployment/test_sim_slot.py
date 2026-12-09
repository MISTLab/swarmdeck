"""Several simulation stacks side by side: one slot each."""

import os
import re
import subprocess
import time
from pathlib import Path

import pytest

from deploy import sim_slot

REPO = Path(__file__).resolve().parents[2]
WRAPPER = REPO / "tools" / "sim_slot.sh"


def test_slot_zero_is_todays_stack_and_no_two_slots_share_a_port():
    assert sim_slot.sim_slot({}) == 0
    assert sim_slot.server_url(0) == "http://127.0.0.1:8080"
    assert sim_slot.compose_environment(0)["SWARMDECK_SIM_RESET_NAME"] == (
        "simulation-reset"
    )
    ports = [
        int(value)
        for slot in range(sim_slot.SLOTS)
        for name, value in sim_slot.compose_environment(slot).items()
        if name.endswith("_PORT")
    ]
    assert len(ports) == len(set(ports)) == sim_slot.SLOTS * len(sim_slot.HOST_PORTS)
    assert sim_slot.server_url(2) == "http://127.0.0.1:8280"
    assert len({sim_slot.reset_directory_name(s) for s in range(sim_slot.SLOTS)}) == 3
    for bad in ("3", "-1", "one"):
        with pytest.raises(ValueError):
            sim_slot.sim_slot({"SWARMDECK_SIM_SLOT": bad})


def test_compose_publishes_only_slot_ports_with_todays_defaults():
    compose = (REPO / "deploy/compose/docker-compose.yml").read_text()
    published = re.findall(r'^\s+- "([^":]+):\d+(?:/\w+)?"', compose, re.M)
    # The agent profile's 8085 is not part of a simulation stack.
    assert [port for port in published if not port.startswith("$")] == ["8085"]
    for name, port in sim_slot.HOST_PORTS.items():
        assert f"${{{name}:-{port}}}:" in compose
    assert "sessions/simulation-reset:" not in compose


def wrapped(lock, *arguments, **environment):
    return subprocess.run(
        [
            str(WRAPPER),
            *arguments,
            "sh",
            "-c",
            "echo $SWARMDECK_SIM_SLOT $COMPOSE_PROJECT",
        ],
        env={**os.environ, "SWARMDECK_SIM_LOCK": str(lock), **environment},
        capture_output=True,
        text=True,
        timeout=60,
    )


def test_the_wrapper_hands_out_free_slots_and_honours_the_old_lock(tmp_path):
    lock = tmp_path / "sim.lock"
    assert wrapped(lock, COMPOSE_PROJECT="mine").stdout.split() == ["0", "mine"]
    # An old-style caller holds the single lock: slot 0 is taken, slot 1 is not.
    old = subprocess.Popen(["flock", str(lock), "sleep", "30"])
    try:
        time.sleep(0.5)
        assert wrapped(lock, COMPOSE_PROJECT="mine").stdout.split() == [
            "1",
            "mine-slot1",
        ]
        # A slot-1 run in progress leaves slot 2 for the next caller.
        first = subprocess.Popen(
            [str(WRAPPER), "sleep", "30"],
            env={**os.environ, "SWARMDECK_SIM_LOCK": str(lock)},
            stderr=subprocess.DEVNULL,
        )
        try:
            time.sleep(0.5)
            assert wrapped(lock).stdout.split() == ["2", "swarmdeck-slot2"]
        finally:
            first.terminate()
            first.wait()
    finally:
        old.terminate()
        old.wait()
    # Everything released: --all gets every slot, as slot 0.
    assert wrapped(lock, "--all", COMPOSE_PROJECT="fleet").stdout.split() == [
        "0",
        "fleet",
    ]
    assert wrapped(lock).returncode == 0
    assert subprocess.run([str(WRAPPER)], capture_output=True).returncode == 2
