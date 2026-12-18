import json
import socketserver
import threading
import time
import unittest
from ideas_clock import sample


class Reply(socketserver.StreamRequestHandler):
    def handle(self):
        size = b""
        while (c := self.rfile.read(1)) != b":":
            if not c:
                return
            size += c
        self.server.request = json.loads(self.rfile.read(int(size)))
        self.rfile.read(1)
        body = json.dumps(
            dict(
                jsonrpc="2.0",
                id=self.server.reply_id,
                result=str(116444736000000000 + time.time_ns() // 100 + 20000000),
            )
        ).encode()
        self.wfile.write(str(len(body)).encode() + b":" + body + self.server.tail)


class Clock(unittest.TestCase):
    def probe(self, reply_id=1, tail=b","):
        with socketserver.TCPServer(("127.0.0.1", 0), Reply) as server:
            server.reply_id, server.tail = reply_id, tail
            thread = threading.Thread(target=server.handle_request, daemon=True)
            thread.start()
            data = sample(*server.server_address)
            thread.join(2)
            self.assertEqual(server.request["method"], "getRealTimeClock")
            return data

    def test_clock(self):
        data = self.probe()
        self.assertLessEqual(
            abs(data["remote_minus_local_ns"] - 2000000000),
            data["round_trip_ns"] + 2000000,
        )

    def test_invalid(self):
        with self.assertRaises(ValueError):
            self.probe(2)
        with self.assertRaises(ValueError):
            self.probe(tail=b"!")


if __name__ == "__main__":
    unittest.main()
