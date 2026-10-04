"""A streaming command arriving between observations must reach the next tick."""

import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time


def check(argos, library):
    with tempfile.TemporaryDirectory(prefix="swarmdeck-poll-") as directory:
        root = Path(directory)
        path = str(root / "bridge.sock")
        config = root / "test.argos"
        config.write_text(f"""<argos-configuration>
  <framework><system threads="0"/><experiment length="1" ticks_per_second="100" random_seed="7"/></framework>
  <controllers><swarmdeck_robot_controller id="c" library="{library}">
    <actuators><drone_flight_system implementation="default"/></actuators><sensors/>
    <params robot_id="robot_0"/>
  </swarmdeck_robot_controller></controllers>
  <loop_functions library="{library}" label="swarmdeck_bridge" socket="{path}"
    robots="robot_0" exchange_period="10" realtime="true" realtime_factor="1"/>
  <arena size="10,10,4" center="0,0,2"><drone id="robot_0">
    <body position="0,0,0" orientation="0,0,0"/><controller config="c"/>
    <flight_system armed="false"/>
  </drone></arena>
  <physics_engines><jolt id="jolt" iterations="10"><floor/><gravity g="9.81"/></jolt></physics_engines>
  <media><mesh_medium id="mesh" robots="robot_0" base_position="0,0,0"/></media>
</argos-configuration>""")
        # Missing medium must fail during Init, not wait for a socket peer.
        missing = root / "missing-mesh.argos"
        missing.write_text(
            config.read_text()
            .replace(
                '<media><mesh_medium id="mesh" robots="robot_0" base_position="0,0,0"/></media>',
                "<media/>",
            )
            .replace(
                'realtime_factor="1"', 'realtime_factor="1" connect_timeout="0.01"'
            )
        )
        failed = subprocess.run(
            [argos, "-zc", str(missing)], capture_output=True, text=True, timeout=10
        )
        assert failed.returncode != 0
        assert "[swarmdeck_bridge] required mesh medium" in failed.stderr, failed.stderr
        with socket.socket(socket.AF_UNIX) as server, (root / "log").open("w+") as log:
            server.bind(path)
            server.listen(1)
            server.settimeout(10)
            process = subprocess.Popen(
                [argos, "-zc", str(config)],
                stdout=log,
                stderr=log,
                env=dict(os.environ, SWARMDECK_FLIGHT_TRACE="1"),
            )
            try:
                connection, _ = server.accept()
                with connection:
                    connection.settimeout(10)

                    def read(count):
                        data = bytearray()
                        while len(data) < count:
                            chunk = connection.recv(count - len(data))
                            assert chunk, "ARGoS disconnected during observation"
                            data.extend(chunk)
                        return data

                    magic, tick, tps, count = struct.unpack("<4sIII", read(16))
                    assert magic == b"SDB4", magic
                    assert tps == 100 and count == 1
                    assert read(read(1)[0]) == b"robot_0"
                    read(13 * 8)  # Ground truth; this fixture has no sensors.
                    assert read(5) == bytes(5)
                    assert read(1) == b"\x01"  # Flight state.
                    read(2)
                    mesh_tick, length = struct.unpack("<II", read(8))
                    assert mesh_tick == tick
                    assert 0 < length <= 1024 * 1024
                    mesh = json.loads(read(length))
                    assert mesh["version"] == 1
                    assert mesh["range_m"] == 50
                    assert mesh["unlimited"] is False
                    assert mesh["cap_bandwidth"] is True
                    assert mesh["base_station"] == "base_station", mesh
                    assert len(mesh["routes"]) == 4
                    assert all(route["reachable"] for route in mesh["routes"])
                    # Wait past the observation tick. No next observation for 100 ms.
                    time.sleep(0.025)
                    command = b"SDCM2" + struct.pack("<II", tick, 1)
                    command += b"\x07robot_0" + struct.pack(
                        "<ffBB4dBB", 0, 0, 0, 1, 2, 0, 1, 0, 0, 0
                    )
                    connection.sendall(command)
                    # Drain observations so the simulator can finish normally.
                    while connection.recv(4096):
                        pass
                assert process.wait(timeout=10) == 0
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait()
            log.seek(0)
            text = log.read()
            controllers = [
                line.split("FLIGHT_TRACE ")[1].split()
                for line in text.splitlines()
                if "FLIGHT_TRACE controller " in line
            ]
            assert controllers, text
            assert abs(float(controllers[0][4]) - 2.0) < 1e-6
            first_tick = int(controllers[0][3])
            assert (
                first_tick <= tick + 8
            ), f"command waited for exchange: observation {tick}, controller {first_tick}"
            print(
                f"observation tick {tick}, command +25 ms, controller tick {first_tick}"
            )


if __name__ == "__main__":
    check(*sys.argv[1:])
