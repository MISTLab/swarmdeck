"""Markers and options for explicitly selected deployment integration tests."""

import pytest


@pytest.fixture(autouse=True)
def outside_a_simulator_slot(monkeypatch):
    """The suite itself runs in a slot (tools/sim_slot.sh); the slot and the
    project name that wrapper exports are not the tests'."""
    for name in ("SWARMDECK_SIM_SLOT", "COMPOSE_PROJECT"):
        monkeypatch.delenv(name, raising=False)


def pytest_addoption(parser):
    parser.addoption(
        "--run-v2-images",
        action="store_true",
        default=False,
        help="run the exploration v2 image smoke (test_v2_images.py) in built images",
    )


def pytest_configure(config):
    config.addinivalue_line(
        "markers", "docker: requires Docker and a prebuilt ROS image"
    )
