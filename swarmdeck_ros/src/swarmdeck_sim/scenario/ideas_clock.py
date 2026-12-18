"""Read-only Smart Eye clock sample, using PROTO-RSI's netstring JSON-RPC convention."""

import json
import socket
import time


def sample(host, port=8100):
    request = json.dumps(dict(jsonrpc="2.0", id=1, method="getRealTimeClock")).encode()
    with socket.create_connection((host, port), timeout=2) as conn:
        with conn.makefile("rb") as stream:
            begin = time.time_ns()
            tick = time.monotonic_ns()
            conn.sendall(str(len(request)).encode() + b":" + request + b",")
            size = bytearray()
            while True:
                part = stream.read(1)
                if part == b":":
                    break
                if not part.isdigit() or len(size) >= 4:
                    raise ValueError("invalid netstring length")
                size.extend(part)
            count = int(size)
            raw = stream.read(count + 1)
            elapsed = time.monotonic_ns() - tick
            end = time.time_ns()
    if len(raw) != count + 1 or raw[-1:] != b",":
        raise ValueError("truncated Smart Eye response")
    response = json.loads(raw[:-1])
    if (
        not isinstance(response, dict)
        or response.get("jsonrpc") != "2.0"
        or response.get("id") != 1
        or "error" in response
    ):
        raise ValueError("unexpected Smart Eye response")
    value = response.get("result")
    if type(value) is not int and not (isinstance(value, str) and value.isdecimal()):
        raise ValueError("invalid FILETIME value")
    remote = (int(value) - 116444736000000000) * 100
    midpoint = (begin + end) // 2
    return dict(
        local_utc_ns=str(midpoint),
        remote_utc_ns=str(remote),
        remote_minus_local_ns=remote - midpoint,
        round_trip_ns=elapsed,
        wall_elapsed_ns=end - begin,
    )
