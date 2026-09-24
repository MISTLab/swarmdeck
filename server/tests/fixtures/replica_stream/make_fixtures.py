"""Reference model of the replica stream protocol, and the golden fixture generator.

Contract C0 (see fixtures/README.md). Run:
    python make_fixtures.py            # writes fixtures/*.json
    python make_fixtures.py --check    # also runs the randomized protocol property check

This file is normative only through the fixtures it writes. The server and the UI
implement the same rules (design.md sections 1.3 and 1.4); they do not import this.
"""

from __future__ import annotations

import base64
import bisect
import json
import math
import random
import struct
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parent / "fixtures"
TOLERANCE_M = 0.02
RGBA = "application/vnd.swarmdeck.xyzrgba-f32-u8.v1"


def translation(x=0.0, y=0.0, z=0.0):
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def displacement_bound(a, b, radius):
    """Largest displacement of a point within `radius` of the origin (design 2.4)."""
    dt = math.sqrt(sum((a[i][3] - b[i][3]) ** 2 for i in range(3)))
    dr = math.sqrt(sum((a[i][j] - b[i][j]) ** 2 for i in range(3) for j in range(3)))
    return dt + dr * radius


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def encode_transforms(entries):
    raw = b"".join(
        struct.pack("<I12f", slot, *[v for row in T[:3] for v in row])
        for slot, T in entries
    )
    return base64.b64encode(raw).decode()


def decode_transforms(text):
    raw = base64.b64decode(text)
    if len(raw) % 52:
        raise ValueError("transform table length")
    out = {}
    for offset in range(0, len(raw), 52):
        slot, *values = struct.unpack_from("<I12f", raw, offset)
        out[slot] = values
    return out


# --------------------------------------------------------------------------- server


class StreamServer:
    """One stream epoch: records, placements, change log, cursor pagination."""

    def __init__(self, epoch, *, session, component_id, robot_id=None):
        self.epoch = epoch
        self.session = session
        self.component_id = component_id
        self.robot_id = robot_id
        self.head = 0
        self.header = None
        self.placements = {}  # index -> state
        self.placement_index = {}  # (robot, run) -> index
        self.records = {}  # slot -> state
        self.slot_of = {}  # submap_id -> slot
        self.log = []  # (seq, order key); seq non-decreasing

    # ---- publication side: one call is one batch (one seq)
    def batch(self, header, ops):
        seq = self.head + 1
        changed = []
        first = {}
        for op in ops:
            if op[0] == "place" and (op[1], op[2]) not in self.placement_index:
                first.setdefault((op[1], op[2]), op)
        new_placements = sorted(first.values(), key=lambda op: op[1])
        for op in new_placements:
            index = len(self.placements)
            _, robot, run, component, order, T = op
            self.placement_index[(robot, run)] = index
            self.placements[index] = {
                "robot_id": robot,
                "run_id": run,
                "component_id": component,
                "solution_order": order,
                "T": T,
                "birth": seq,
                "seq": seq,
                "removed": None,
            }
            changed.append((0, index))
        for op in ops:
            if op[0] == "place" and all(op is not item for item in new_placements):
                _, robot, run, component, order, T = op
                p = self.placements[self.placement_index[(robot, run)]]
                p.update(component_id=component, solution_order=order, T=T, seq=seq)
                changed.append((0, self.placement_index[(robot, run)]))
            elif op[0] == "unplace":
                index = self.placement_index[(op[1], op[2])]
                self.placements[index]["removed"] = seq
                changed.append((0, index))
                for slot, rec in self.records.items():
                    if rec["placement"] == index and rec["removed"] is None:
                        rec["removed"] = seq
                        rec["implied"] = True
                        changed.append((1, slot))
        new_records = sorted(
            (
                op
                for op in ops
                if op[0] == "upsert" and op[3]["submap_id"] not in self.slot_of
            ),
            key=lambda op: (self.placement_index[(op[1], op[2])], op[3]["submap_id"]),
        )
        for op in new_records:
            _, robot, run, geometry, T, radius = op
            slot = len(self.records)
            self.slot_of[geometry["submap_id"]] = slot
            self.records[slot] = {
                "placement": self.placement_index[(robot, run)],
                # The submap's owner; a group's placement names no robot.
                "owner": geometry["submap_id"].split("/")[0],
                "geometry": geometry,
                "src": T,
                "pub": T,
                "r": radius,
                "birth": seq,
                "gseq": seq,
                "pseq": seq,
                "removed": None,
                "implied": False,
            }
            changed.append((1, slot))
        for op in ops:
            if op[0] == "upsert" and all(op is not item for item in new_records):
                _, robot, run, geometry, T, radius = op
                rec = self.records[self.slot_of[geometry["submap_id"]]]
                rec.update(geometry=geometry, src=T, pub=T, r=radius, gseq=seq)
                changed.append((1, self.slot_of[geometry["submap_id"]]))
            elif op[0] == "pose":
                slot = self.slot_of[op[1]]
                rec = self.records[slot]
                rec["src"] = op[2]
                if displacement_bound(rec["pub"], rec["src"], rec["r"]) >= TOLERANCE_M:
                    rec["pub"] = rec["src"]
                    rec["pseq"] = seq
                    changed.append((1, slot))
            elif op[0] == "remove":
                slot = self.slot_of[op[1]]
                self.records[slot]["removed"] = seq
                changed.append((1, slot))
        self.header = header
        self.head = seq
        self.log.extend((seq, key) for key in sorted(set(changed)))

    # ---- page rendering
    def _placement_value(self, index):
        p = self.placements[index]
        return {
            "index": index,
            "robot_id": p["robot_id"],
            "run_id": p["run_id"],
            "component_id": p["component_id"],
            "solution_order": p["solution_order"],
            "T_world_component": p["T"],
            "T_world_navigation": p["T"],
        }

    def _record_value(self, slot):
        rec = self.records[slot]
        return {
            **rec["geometry"],
            "slot": slot,
            "owner": rec["owner"],
            "placement": rec["placement"],
        }

    def _entry(self, key, base):
        kind, n = key
        if kind == 0:
            p = self.placements[n]
            if p["removed"] is not None:
                return ("premove", n) if p["removed"] > base else None
            return ("pupsert", n) if p["seq"] > base else None
        rec = self.records[n]
        if rec["removed"] is not None:
            if rec["removed"] > base and not rec["implied"]:
                return ("remove", n)
            return None
        if rec["gseq"] > base:
            return ("full", n)
        if rec["pseq"] > base:
            return ("pose", n)
        return None

    def _page(self, *, reset, cursor, complete, entries, base, extra_placements=()):
        placements = sorted(
            {n for kind, n in entries if kind == "pupsert"} | set(extra_placements)
        )
        submaps = [self._record_value(n) for kind, n in entries if kind == "full"]
        transforms = sorted(
            (n, self.records[n]["pub"])
            for kind, n in entries
            if kind in ("full", "pose")
        )
        return {
            "version": 1,
            "kind": "replica_stream_page",
            "session_id": self.session,
            "component_id": self.component_id,
            "robot_id": self.robot_id,
            "epoch": self.epoch,
            "reset": reset,
            "cursor": cursor,
            "head": self.head,
            "complete": complete,
            "header": self.header,
            "placements": [self._placement_value(i) for i in placements],
            "removed_placements": sorted(n for kind, n in entries if kind == "premove"),
            "removed": sorted(n for kind, n in entries if kind == "remove"),
            "submaps": submaps,
            "transforms": encode_transforms(transforms),
        }

    def serve(self, cursor=None, max_records=512, if_none_match=None):
        """Returns (status, etag, page or None)."""
        _, base, pinned, position = parse_cursor(cursor, self.epoch)
        if pinned is None:
            if base == self.head and if_none_match == cursor:
                return 304, cursor, None
            pinned = self.head
        start = bisect.bisect_right(self.log, (base, (9, 10**12)))
        keys = sorted(
            {key for _, key in self.log[start:] if position is None or key > position}
        )
        entries, last = [], position
        for key in keys:
            entry = self._entry(key, base)
            if entry is None:
                continue
            if len(entries) == max_records:
                break
            entries.append(entry)
            last = key
        else:
            last = None
        if last is None:
            next_cursor, complete = f"{self.epoch}.{pinned}", pinned == self.head
        else:
            next_cursor, complete = (
                f"{self.epoch}.d{base}.{pinned}.{last[0]}.{last[1]}",
                False,
            )
        extra = {
            self.records[n]["placement"]
            for kind, n in entries
            if kind == "full"
            and self.placements[self.records[n]["placement"]]["seq"] > base
        }
        page = self._page(
            reset=False,
            cursor=next_cursor,
            complete=complete,
            entries=entries,
            base=base,
            extra_placements=extra,
        )
        return 200, next_cursor, page

    def _bootstrap(self, pinned, position):
        reset = pinned is None
        pinned = self.head if pinned is None else pinned
        order = sorted(
            (
                slot
                for slot, rec in self.records.items()
                if rec["removed"] is None and rec["birth"] <= pinned
            ),
            key=lambda slot: (-self.records[slot]["geometry"]["observed_at_ns"], -slot),
        )
        if position is not None:
            order = [
                s
                for s in order
                if (-self.records[s]["geometry"]["observed_at_ns"], -s) > position
            ]
        return order, pinned, reset

    def serve_bootstrap(self, cursor, max_records):
        state = parse_cursor(cursor, self.epoch)
        pinned, position = (None, None) if state[0] != "bootstrap" else state[1:]
        order, pinned, reset = self._bootstrap(pinned, position)
        take = order[:max_records]
        entries = [("full", s) for s in take]
        alive = [i for i, p in self.placements.items() if p["removed"] is None]
        if len(order) > max_records:
            s = take[-1]
            obs = self.records[s]["geometry"]["observed_at_ns"]
            next_cursor, complete = f"{self.epoch}.b{pinned}.{obs}.{s}", False
        else:
            next_cursor, complete = f"{self.epoch}.{pinned}", pinned == self.head
        page = self._page(
            reset=reset,
            cursor=next_cursor,
            complete=complete,
            entries=entries,
            base=0,
            extra_placements=alive,
        )
        return 200, next_cursor, page


def parse_cursor(cursor, epoch):
    """('bootstrap', pinned, position) or ('delta', base, pinned, position)."""
    if cursor is None:
        return ("bootstrap", None, None)
    head, _, rest = cursor.partition(".")
    if head != epoch:
        return ("bootstrap", None, None)
    if rest.startswith("b"):
        pinned, obs, slot = rest[1:].split(".")
        return ("bootstrap", int(pinned), (-int(obs), -int(slot)))
    if rest.startswith("d"):
        base, pinned, kind, n = rest[1:].split(".")
        return ("delta", int(base), int(pinned), (int(kind), int(n)))
    return ("delta", int(rest), None, None)


def serve(server, cursor=None, max_records=512, if_none_match=None):
    state = parse_cursor(cursor, server.epoch)
    if state[0] == "bootstrap":
        return server.serve_bootstrap(
            cursor if state[1] is not None else None, max_records
        )
    return server.serve(cursor, max_records, if_none_match)


# --------------------------------------------------------------------------- client


class StreamClient:
    """The client model of design 1.4, with invariants I1-I3 checked."""

    def __init__(self):
        self.epoch = None
        self.cursor = None
        self.placements = {}
        self.slots = {}

    def apply(self, page):
        if page["reset"]:
            self.placements.clear()
            self.slots.clear()
        for p in page["placements"]:
            self.placements[p["index"]] = p
        for index in page["removed_placements"]:
            self.placements.pop(index, None)
            for slot in [s for s, v in self.slots.items() if v["placement"] == index]:
                del self.slots[slot]
        for slot in page["removed"]:
            self.slots.pop(slot, None)
        transforms = decode_transforms(page["transforms"])
        for record in page["submaps"]:
            if record["slot"] not in transforms:
                raise AssertionError("I1: record without its transform")
            if record["placement"] not in self.placements:
                raise AssertionError("I3: record on an unknown placement")
            previous = self.slots.get(record["slot"], {})
            self.slots[record["slot"]] = {**record, "T": previous.get("T")}
        for slot, values in transforms.items():
            if slot not in self.slots:
                raise AssertionError("I2: transform for an unknown slot")
            self.slots[slot]["T"] = values
        self.epoch = page["epoch"]
        self.cursor = page["cursor"]

    def state(self):
        return {
            "epoch": self.epoch,
            "cursor": self.cursor,
            "placements": {
                str(i): {
                    "robot_id": p["robot_id"],
                    "run_id": p["run_id"],
                    "T_world_component": p["T_world_component"],
                }
                for i, p in sorted(self.placements.items())
            },
            "slots": {
                str(s): {
                    "submap_id": v["submap_id"],
                    "placement": v["placement"],
                    "geometry_revision": v["geometry_revision"],
                    "chunks": [c["sha256"] for c in v["chunks"]],
                    "T_component_submap_f32": v["T"],
                }
                for s, v in sorted(self.slots.items())
            },
        }


def server_state(server):
    """What a caught-up client must hold: alive placements and slots, published T."""
    return {
        "placements": {i for i, p in server.placements.items() if p["removed"] is None},
        "slots": {
            s: (
                r["geometry"]["geometry_revision"],
                tuple(c["sha256"] for c in r["geometry"]["chunks"]),
                tuple(f32(v) for row in r["pub"][:3] for v in row),
            )
            for s, r in server.records.items()
            if r["removed"] is None
        },
    }


def client_state(client):
    return {
        "placements": set(client.placements),
        "slots": {
            s: (
                v["geometry_revision"],
                tuple(c["sha256"] for c in v["chunks"]),
                tuple(v["T"]),
            )
            for s, v in client.slots.items()
        },
    }


# --------------------------------------------------------------------------- property check


def random_check(seed, steps=400):
    rng = random.Random(seed)
    server = StreamServer("E1", session="s", component_id="deployment:s")
    client = StreamClient()
    robots = ["robot_0", "robot_1", "robot_2"]
    runs = {r: 0 for r in robots}
    placed = set()
    alive_ids = {}
    next_seq = {r: 0 for r in robots}
    chunk_id = [0]

    def geometry(sid, obs, rev):
        chunk_id[0] += 1
        return {
            "submap_id": sid,
            "geometry_revision": rev,
            "observed_at_ns": obs,
            "resolution_m": 0.2,
            "bounds": [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
            "chunks": [
                {
                    "sha256": f"{chunk_id[0]:064x}",
                    "encoding": RGBA,
                    "size_bytes": 80,
                    "point_count": 4,
                    "bounds": [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
                }
            ],
        }

    obs = [0]
    for step in range(steps):
        if rng.random() < 0.45:
            ops = []
            for _ in range(rng.randint(0, 4)):
                robot = rng.choice(robots)
                key = (robot, f"run{runs[robot]}")
                choice = rng.random()
                if key not in placed:
                    ops.append(
                        (
                            "place",
                            robot,
                            key[1],
                            "c",
                            [0, -1],
                            translation(rng.random()),
                        )
                    )
                    placed.add(key)
                    continue
                ids = alive_ids.setdefault(key, [])
                if choice < 0.35:
                    sid = f"{robot}/{key[1]}/submap/{next_seq[robot]}"
                    next_seq[robot] += 1
                    obs[0] += 1
                    if any(
                        op[0] == "upsert" and op[3]["submap_id"] == sid for op in ops
                    ):
                        continue
                    ops.append(
                        (
                            "upsert",
                            robot,
                            key[1],
                            geometry(sid, obs[0], 1),
                            translation(rng.uniform(0, 5)),
                            1.0,
                        )
                    )
                    ids.append(sid)
                elif choice < 0.6 and ids:
                    ops.append(
                        ("pose", rng.choice(ids), translation(rng.uniform(0, 5)))
                    )
                elif choice < 0.7 and ids:
                    sid = rng.choice(ids)
                    ops.append(
                        (
                            "upsert",
                            robot,
                            key[1],
                            geometry(sid, rng.randint(1, obs[0]), 2),
                            translation(rng.uniform(0, 5)),
                            1.0,
                        )
                    )
                elif choice < 0.8 and ids:
                    sid = ids.pop(rng.randrange(len(ids)))
                    ops.append(("remove", sid))
                elif choice < 0.85:
                    ops.append(
                        ("place", robot, key[1], "c", [1, 0], translation(rng.random()))
                    )
                elif choice < 0.9:
                    ops.append(("unplace", robot, key[1]))
                    placed.discard(key)
                    alive_ids.pop(key, None)
                    runs[robot] += 1
            # A submap touched twice in one batch, or touched after its placement
            # is retired in the same batch, is not something one publication produces.
            seen, clean, retired = (
                set(),
                [],
                {(op[1], op[2]) for op in ops if op[0] == "unplace"},
            )
            for op in ops:
                ident = (
                    op[3]["submap_id"]
                    if op[0] == "upsert"
                    else op[1] if op[0] in ("pose", "remove") else None
                )
                if ident is not None and (
                    ident in seen or tuple(ident.split("/")[:2]) in retired
                ):
                    continue
                if ident is not None:
                    seen.add(ident)
                clean.append(op)
            server.batch({"step": step}, clean)
            continue
        if rng.random() < 0.03:
            client = StreamClient()  # page reload
        status, etag, page = serve(
            server, client.cursor, rng.randint(1, 3), client.cursor
        )
        if page is not None and rng.random() < 0.1:
            continue  # response lost: the client retries the same cursor
        if page is not None:
            client.apply(page)
    for _ in range(10_000):
        status, _, page = serve(server, client.cursor, 2, client.cursor)
        if status == 304:
            break
        client.apply(page)
    assert status == 304
    got, want = client_state(client), server_state(server)
    if got != want:
        extra = {
            k: (got["slots"].get(k), want["slots"].get(k))
            for k in set(got["slots"]) | set(want["slots"])
            if got["slots"].get(k) != want["slots"].get(k)
        }
        raise AssertionError(
            f"seed {seed}: placements {got['placements']} vs {want['placements']}; slots {extra}"
        )


# --------------------------------------------------------------------------- fixtures

S = "5f0e6a8c-1b2d-4c3e-9f40-0123456789ab"
COMPONENT = f"deployment:{S}"
HEX = {label: ch * 64 for label, ch in zip("abcdefghijk", "abcdef12345")}
# Revision 3: a component group and an owner scope, in their own mission.
S2 = "7a1c2e3d-4b5f-4a6b-8c7d-9e0f1a2b3c4d"


def fixture_scenario():
    sys.path.insert(0, str(Path(__file__).resolve().parents[0]))
    try:
        from autonomy.map_epochs import robot_run_id
        from autonomy.contracts import KeyframeId, component_id_for_anchor
    except ImportError:  # run from the repository root or with it on PYTHONPATH
        raise SystemExit("run from the repository root: python <path>/make_fixtures.py")
    run = {
        (r, e): robot_run_id(S, r, e)
        for r, e in (("robot_0", 0), ("robot_1", 0), ("robot_1", 1))
    }
    comp = {k: component_id_for_anchor(KeyframeId(k[0], v, 0)) for k, v in run.items()}

    def geom(robot, epoch, seq, obs, rev, label, x0):
        box = [[x0, 0.0, 0.0], [x0 + 1.0, 1.0, 0.5]]
        return {
            "submap_id": f"{robot}/{run[(robot, epoch)]}/submap/{seq}",
            "geometry_revision": rev,
            "observed_at_ns": obs,
            "resolution_m": 0.2,
            "bounds": box,
            "chunks": [
                {
                    "sha256": HEX[label],
                    "encoding": RGBA,
                    "size_bytes": 80,
                    "point_count": 4,
                    "bounds": box,
                }
            ],
        }

    def place(robot, epoch, order, x, y):
        return (
            "place",
            robot,
            run[(robot, epoch)],
            comp[(robot, epoch)],
            order,
            translation(x, y),
        )

    def up(robot, epoch, seq, obs, rev, label, x0, T):
        # radius = farthest bounds corner from the submap origin
        radius = math.sqrt((x0 + 1.0) ** 2 + 1.0 + 0.25)
        return (
            "upsert",
            robot,
            run[(robot, epoch)],
            geom(robot, epoch, seq, obs, rev, label, x0),
            T,
            radius,
        )

    def sid(robot, epoch, seq):
        return f"{robot}/{run[(robot, epoch)]}/submap/{seq}"

    def header(n, sources):
        return {
            "frame_id": "deployment",
            "frame_revision": "deployment",
            "composite": True,
            "solution_order": None,
            "solution_order_known": True,
            "snapshot_id": f"{n:02x}" * 32,
            "sources": [
                {
                    "robot_id": r,
                    "session_id": S,
                    "revision": rev,
                    "snapshot_id": f"{sn:02x}" * 32,
                }
                for r, rev, sn in sources
            ],
        }

    events = []

    def do_batch(server, header, ops):
        def value(op):
            kind = op[0]
            if kind == "place":
                return {
                    "op": "place",
                    "robot_id": op[1],
                    "run_id": op[2],
                    "component_id": op[3],
                    "solution_order": op[4],
                    "T_world_component": op[5],
                }
            if kind == "unplace":
                return {"op": "unplace", "robot_id": op[1], "run_id": op[2]}
            if kind == "upsert":
                return {
                    "op": "upsert",
                    "robot_id": op[1],
                    "run_id": op[2],
                    "submap": op[3],
                    "T_component_submap": op[4],
                }
            if kind == "pose":
                return {"op": "pose", "submap_id": op[1], "T_component_submap": op[2]}
            return {"op": "remove", "submap_id": op[1]}

        events.append(
            {
                "event": "batch",
                "epoch": server.epoch,
                "seq": server.head + 1,
                "header": header,
                "ops": [value(op) for op in ops],
                **stream_of(server),
            }
        )
        server.batch(header, ops)

    def stream_of(server):
        """Events of the revision-3 streams name their stream; C0's do not."""
        if server.component_id == COMPONENT:
            return {}
        return {
            "stream": {
                "session_id": server.session,
                "component_id": server.component_id,
                "robot_id": server.robot_id,
            }
        }

    e1 = StreamServer("E1", session=S, component_id=COMPONENT)
    steps = []  # (name, note, server, cursor, max_records, if_none_match, expect_state)
    client = StreamClient()
    clients = {(S, COMPONENT, None): client}

    def request(name, note, server, cursor, max_records, state=False):
        key = (server.session, server.component_id, server.robot_id)
        client = clients.setdefault(key, StreamClient())
        status, etag, page = serve(server, cursor, max_records, cursor)
        if page is not None:
            client.apply(page)
        query = {"component_id": server.component_id, "max_records": max_records}
        if server.robot_id is not None:
            query["robot_id"] = server.robot_id
        if cursor:
            query["cursor"] = cursor
        doc = {
            "step": name,
            "note": note,
            "request": {
                "method": "GET",
                "path": f"/api/autonomy/replicas/components/stream/{server.session}",
                "query": query,
                "headers": {"If-None-Match": f'"{cursor}"'} if cursor else {},
            },
            "response": {
                "status": status,
                "headers": {"ETag": f'"{etag}"', "Cache-Control": "no-cache"},
                "body": page,
            },
        }
        if state:
            doc["expected_client_state"] = client.state()
        steps.append(doc)
        events.append(
            {
                "event": "request",
                "step": name,
                "epoch": server.epoch,
                **stream_of(server),
            }
        )

    do_batch(
        e1,
        header(1, [("robot_0", 1, 11), ("robot_1", 1, 21)]),
        [
            place("robot_0", 0, [5, 0], 0.0, 0.0),
            place("robot_1", 0, [2, 1], 10.0, 5.0),
            up("robot_0", 0, 0, 100, 1, "a", 0.0, translation()),
            up("robot_0", 0, 1, 200, 1, "b", 2.0, translation(2.0)),
            up("robot_1", 0, 0, 300, 1, "c", 0.0, translation()),
        ],
    )
    request(
        "01-bootstrap-page1",
        "Fresh client; seq 1 holds both robots' first publications. "
        "Newest first, keyset cursor, every alive placement on a bootstrap page.",
        e1,
        None,
        2,
    )
    request(
        "02-bootstrap-page2",
        "The keyset is exhausted: the cursor becomes E1.<pinned head>.",
        e1,
        client.cursor,
        2,
        state=True,
    )
    do_batch(
        e1,
        header(2, [("robot_0", 2, 12), ("robot_1", 1, 21)]),
        [
            up("robot_0", 0, 2, 400, 1, "d", 4.0, translation(4.0)),
            ("pose", sid("robot_0", 0, 0), translation(0.05)),
            ("pose", sid("robot_0", 0, 1), translation(2.005)),
        ],
    )
    request(
        "03-delta-keyframe",
        "seq 2: robot_0 adds submap 2 (slot 3); slot 0 moves 0.05 m (sent), "
        "slot 1 moves 0.005 m (below the 0.02 m tolerance, not sent).",
        e1,
        client.cursor,
        8,
        state=True,
    )
    request("04-idle-304", "Nothing changed since E1.2.", e1, client.cursor, 8)
    do_batch(
        e1,
        header(3, [("robot_0", 3, 13), ("robot_1", 1, 21)]),
        [up("robot_0", 0, 3, 500, 1, "e", 6.0, translation(6.0))],
    )
    do_batch(
        e1,
        header(4, [("robot_0", 3, 13), ("robot_1", 2, 22)]),
        [up("robot_1", 0, 1, 600, 1, "f", 2.0, translation(2.0))],
    )
    do_batch(
        e1,
        header(5, [("robot_0", 4, 14), ("robot_1", 2, 22)]),
        [("pose", sid("robot_0", 0, 3), translation(6.1))],
    )
    request(
        "05-paged-delta-keeps-its-base",
        "Review case C1: A (slot 4) added at seq 3 and moved at 5, "
        "B (slot 5) added at 4, max_records 1. The pass keeps base 2, so A arrives in full "
        "(not transform-only) and the cursor pins head 5.",
        e1,
        client.cursor,
        1,
    )
    do_batch(
        e1,
        header(6, [("robot_0", 5, 15), ("robot_1", 3, 23)]),
        [
            ("pose", sid("robot_0", 0, 3), translation(6.2)),
            ("pose", sid("robot_1", 0, 1), translation(2.1)),
        ],
    )
    request(
        "06-paged-delta-continues-after-new-changes",
        "seq 6 moved A and B while the pass was open. "
        "B still arrives in full with its current transform; the pass ends at E1.5 with "
        "complete=false because head is 6.",
        e1,
        client.cursor,
        1,
    )
    request(
        "07-next-pass-sends-transforms-only",
        "Base 5: both records are known, so only their " "transforms are sent.",
        e1,
        client.cursor,
        8,
        state=True,
    )
    do_batch(
        e1,
        header(7, [("robot_0", 6, 16), ("robot_1", 1, 31)]),
        [
            ("unplace", "robot_1", run[("robot_1", 0)]),
            place("robot_1", 1, [0, -1], 10.0, 5.0),
            up("robot_1", 1, 0, 700, 1, "g", 0.0, translation()),
            ("remove", sid("robot_0", 0, 0)),
            ("remove", sid("robot_0", 0, 1)),
            ("remove", sid("robot_0", 0, 2)),
        ],
    )
    request(
        "08-mass-retirement-page1",
        "Review case I4: robot_1 reset (placement 1 and its slots 2 and 5 "
        "go) and robot_0 tombstones three submaps. Removals are entries and count toward "
        "max_records 2: placement ops first.",
        e1,
        client.cursor,
        2,
    )
    request(
        "09-mass-retirement-page2",
        "Slot removals, in slot order.",
        e1,
        client.cursor,
        2,
    )
    request(
        "10-mass-retirement-page3",
        "The last removal and robot_1's new run; the pass completes.",
        e1,
        client.cursor,
        2,
        state=True,
    )
    do_batch(
        e1,
        header(8, [("robot_0", 7, 17), ("robot_1", 1, 31)]),
        [
            up("robot_0", 0, 3, 500, 2, "h", 6.0, translation(6.205)),
        ],
    )
    request(
        "11-geometry-replaced",
        "seq 8: submap 3 (slot 4) gets geometry revision 2; a resent "
        "record carries its exact source transform (6.205).",
        e1,
        client.cursor,
        8,
        state=True,
    )
    events.append(
        {
            "event": "restart",
            "note": "the server process restarts; the index is rebuilt from "
            "the store as epoch E2, one batch holding everything alive",
        }
    )
    e2 = StreamServer("E2", session=S, component_id=COMPONENT)
    do_batch(
        e2,
        header(9, [("robot_0", 7, 17), ("robot_1", 1, 31)]),
        [
            place("robot_0", 0, [5, 0], 0.0, 0.0),
            place("robot_1", 1, [0, -1], 10.0, 5.0),
            up("robot_0", 0, 3, 500, 2, "h", 6.0, translation(6.205)),
            up("robot_1", 1, 0, 700, 1, "g", 0.0, translation()),
        ],
    )
    request(
        "12-epoch-reset",
        "The server restarted (epoch E2). A cursor from E1 gets reset=true and a "
        "fresh bootstrap; slots are renumbered.",
        e2,
        client.cursor,
        2,
        state=True,
    )
    # ---- revision 3: a component group and an owner scope (mission S2)
    run2 = {r: robot_run_id(S2, r, 0) for r in ("robot_0", "robot_1")}
    merged = component_id_for_anchor(KeyframeId("robot_0", run2["robot_0"], 0))
    frame = merged.replace(":", "_")
    identity_T = translation()

    def up2(key, robot, seq, obs, label, x0):
        box = [[x0, 0.0, 0.0], [x0 + 1.0, 1.0, 0.5]]
        geometry = {
            "submap_id": f"{robot}/{run2[robot]}/submap/{seq}",
            "geometry_revision": 1,
            "observed_at_ns": obs,
            "resolution_m": 0.2,
            "bounds": box,
            "chunks": [
                {
                    "sha256": HEX[label],
                    "encoding": RGBA,
                    "size_bytes": 80,
                    "point_count": 4,
                    "bounds": box,
                }
            ],
        }
        radius = math.sqrt((x0 + 1.0) ** 2 + 1.0 + 0.25)
        return ("upsert", key[0], key[1], geometry, translation(x0), radius)

    def scoped_header(n, robot, revision, order, frame_revision):
        return {
            "frame_id": frame,
            "frame_revision": frame_revision,
            "composite": False,
            "solution_order": order,
            "solution_order_known": True,
            "solution_orders": {robot: order},
            "snapshot_id": f"{n:02x}" * 32,
            "sources": [
                {
                    "robot_id": robot,
                    "session_id": S2,
                    "revision": revision,
                    "snapshot_id": f"{n + 16:02x}" * 32,
                }
            ],
        }

    group = (None, None)
    g1 = StreamServer("G1", session=S2, component_id=merged)
    do_batch(
        g1,
        scoped_header(0x31, "robot_0", 1, None, f"{frame}|unoptimized"),
        [
            ("place", None, None, merged, None, identity_T),
            up2(group, "robot_0", 0, 100, "i", 0.0),
            up2(group, "robot_0", 1, 200, "j", 2.0),
        ],
    )
    request(
        "13-group-bootstrap-unoptimized",
        "A component group (robot_id null) published by robot_0 alone, before "
        "any accepted solution: one placement, index 0, with robot_id and run_id "
        "null, solution_order null and the identity transform.",
        g1,
        None,
        8,
        state=True,
    )
    events.append(
        {
            "event": "new_epoch",
            "stream": {"session_id": S2, "component_id": merged, "robot_id": None},
            "note": "robot_0 accepts solution [3, 0]: the group's frame_revision "
            "changes, so the index starts the stream's next epoch, G2",
        }
    )
    g2 = StreamServer("G2", session=S2, component_id=merged)
    do_batch(
        g2,
        scoped_header(0x32, "robot_0", 2, [3, 0], f"{frame}|optimizer:0"),
        [
            ("place", None, None, merged, [3, 0], identity_T),
            up2(group, "robot_0", 0, 100, "i", 0.0),
            up2(group, "robot_0", 1, 200, "j", 2.0),
        ],
    )
    group_client = clients[(S2, merged, None)]
    request(
        "14-group-new-frame-when-the-order-is-known",
        "The accepted solution changes the group's frame: a G1 cursor gets "
        "reset=true, epoch G2, and the placement's solution_order [3, 0].",
        g2,
        group_client.cursor,
        8,
        state=True,
    )
    owner = ("robot_1", run2["robot_1"])
    o1 = StreamServer("O1", session=S2, component_id=merged, robot_id="robot_1")
    owner_frame = f"{frame}|{run2['robot_1']}|0"
    do_batch(
        o1,
        scoped_header(0x33, "robot_1", 1, None, owner_frame),
        [
            ("place", *owner, merged, None, identity_T),
            up2(owner, "robot_1", 0, 300, "k", 0.0),
        ],
    )
    request(
        "15-owner-scope-bootstrap",
        "robot_1's owner scope of robot_0's component: only robot_1's own "
        "submaps, on one placement naming robot_1 and its run, before robot_1 "
        "has accepted a solution.",
        o1,
        None,
        8,
        state=True,
    )
    do_batch(
        o1,
        scoped_header(0x34, "robot_1", 2, [3, 0], owner_frame),
        [("place", *owner, merged, [3, 0], identity_T)],
    )
    owner_client = clients[(S2, merged, "robot_1")]
    request(
        "16-owner-scope-order-known",
        "robot_1 accepts [3, 0]. An owner scope's frame is the robot's run and "
        "graph epoch, so this is a delta: the header and a placement upsert.",
        o1,
        owner_client.cursor,
        8,
        state=True,
    )
    return steps, events


def write_fixtures():
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("*.json"):
        old.unlink()
    steps, events = fixture_scenario()
    for doc in steps:
        (OUT / f"{doc['step']}.json").write_text(
            json.dumps(doc, indent=1, sort_keys=True) + "\n"
        )
    (OUT / "scenario.json").write_text(
        json.dumps(
            {
                "session_id": S,
                "component_id": COMPONENT,
                "tolerance_m": TOLERANCE_M,
                "hash_placeholders": HEX,
                "events": events,
            },
            indent=1,
            sort_keys=True,
        )
        + "\n"
    )


if __name__ == "__main__":
    write_fixtures()
    if "--check" in sys.argv:
        for seed in range(300):
            random_check(seed)
        print("property check: 300 random histories, client == server after catch-up")
    print("\n".join(sorted(p.name for p in OUT.glob("*.json"))))
