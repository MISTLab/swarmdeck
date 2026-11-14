"""Several simulation stacks on one host: each runs in a slot.

``SWARMDECK_SIM_SLOT`` (0, the default, is the single stack there has always
been) moves everything two stacks would otherwise share: every host port is
its slot-0 number plus 100 per slot, and the host reset directory is
``sessions/simulation-reset-slot<N>``. Nothing else is shared: each Compose
project has its own network and its own IPC namespace, so ROS discovery and
shared memory never cross stacks (which is why the ROS domain needs no
offset). ``tools/sim_slot.sh`` picks a free slot and holds its lock.
"""

from __future__ import annotations

import os
from typing import Mapping

SLOTS = 3
PORT_STEP = 100
# Compose variable -> the host port of slot 0 (deploy/compose/docker-compose.yml).
HOST_PORTS = {
    "SWARMDECK_SERVER_PORT": 8080,
    "SWARMDECK_UI_PORT": 5173,
    "SWARMDECK_RTSP_PORT": 8554,
    "SWARMDECK_RTP_PORT": 8000,
    "SWARMDECK_RTCP_PORT": 8001,
    "SWARMDECK_WHEP_PORT": 8889,
    "SWARMDECK_WHEP_TEST_PORT": 8891,
    "SWARMDECK_ICE_PORT": 8189,
}


def sim_slot(environ: Mapping[str, str] = os.environ) -> int:
    value = environ.get("SWARMDECK_SIM_SLOT", "0") or "0"
    if not value.isdigit() or int(value) >= SLOTS:
        raise ValueError(f"SWARMDECK_SIM_SLOT must be 0..{SLOTS - 1}, not {value!r}")
    return int(value)


def reset_directory_name(slot: int) -> str:
    return "simulation-reset" if slot == 0 else f"simulation-reset-slot{slot}"


def server_url(slot: int) -> str:
    """The slot's server, from the host."""
    return f"http://127.0.0.1:{HOST_PORTS['SWARMDECK_SERVER_PORT'] + PORT_STEP * slot}"


def compose_environment(slot: int) -> dict[str, str]:
    """The Compose variables that place a stack in ``slot``."""
    return {
        **{name: str(port + PORT_STEP * slot) for name, port in HOST_PORTS.items()},
        "SWARMDECK_SIM_RESET_NAME": reset_directory_name(slot),
    }
