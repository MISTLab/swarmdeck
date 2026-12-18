"""Read-only Smart Eye clock sample, using PROTO-RSI's netstring JSON-RPC convention."""

import json
import socket
import time


def sample(host, port=8100):
    request = json.dumps(dict(jsonrpc="2.0", id=1, method="getRealTimeClock")).encode()
    deadline = time.monotonic() + 2
    with socket.create_connection((host, port), timeout=2) as conn:

        def remaining():
            seconds = deadline - time.monotonic()
            if seconds <= 0:
                raise TimeoutError("Smart Eye clock exchange deadline exceeded")
            return seconds

        def read_exact(count):
            buf = bytearray()
            while len(buf) < count:
                conn.settimeout(remaining())
                part = conn.recv(count - len(buf))
                if not part:
                    raise ValueError("truncated Smart Eye response")
                buf.extend(part)
            return bytes(buf)

        conn.settimeout(remaining())
        begin = time.time_ns()
        tick = time.monotonic_ns()
        conn.sendall(str(len(request)).encode() + b":" + request + b",")
        size = bytearray()
        while (part := read_exact(1)) != b":":
            if not part.isdigit() or len(size) >= 4:
                raise ValueError("invalid netstring length")
            size.extend(part)
        if not size or size.startswith(b"0"):
            raise ValueError("invalid netstring length")
        count = int(size)
        raw = read_exact(count + 1)
        elapsed = time.monotonic_ns() - tick
        end = time.time_ns()
        remaining()
    if end < begin:
        raise ValueError("Local UTC moved backwards during exchange")
    if len(raw) != count + 1 or raw[-1:] != b",":
        raise ValueError("truncated Smart Eye response")
    response = json.loads(raw[:-1])
    if (
        not isinstance(response, dict)
        or response.get("jsonrpc") != "2.0"
        or type(response.get("id")) is not int
        or response.get("id") != 1
        or "error" in response
    ):
        raise ValueError("unexpected Smart Eye response")
    value = response.get("result")
    if type(value) is not int and not (isinstance(value, str) and value.isdecimal()):
        raise ValueError("invalid FILETIME value")
    if not 0 <= int(value) < 2**64:
        raise ValueError("FILETIME out of range")
    remote = (int(value) - 116444736000000000) * 100
    midpoint = (begin + end) // 2
    return dict(
        local_utc_ns=str(midpoint),
        remote_utc_ns=str(remote),
        remote_minus_local_ns=remote - midpoint,
        round_trip_ns=elapsed,
        wall_elapsed_ns=end - begin,
        remote_minus_local_min_ns=remote - end,
        remote_minus_local_max_ns=remote - begin,
    )
