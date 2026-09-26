"""A streaming command arriving between observations must reach the next tick."""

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
  <media/>
</argos-configuration>""")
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
                    data = bytearray()
                    while len(data) < 8:
                        chunk = connection.recv(8 - len(data))
                        assert chunk, "ARGoS disconnected before its first observation"
                        data.extend(chunk)
                    magic, tick = struct.unpack_from("<4sI", data)
                    assert magic == b"SDB3", data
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
                first_tick <= tick + 5
            ), f"command waited for exchange: observation {tick}, controller {first_tick}"
            print(
                f"observation tick {tick}, command +25 ms, controller tick {first_tick}"
            )


if __name__ == "__main__":
    check(*sys.argv[1:])
