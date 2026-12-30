"""Map status stays responsive while a large correction publication ingests.

Ingest runs in worker threads (the publish route decodes the body and
publishes with ``asyncio.to_thread``), and no step of a delta holds the GIL
for long: the manifest is encoded in per-submap fragments, hashing and
SQLite release the GIL. The event loop therefore keeps answering small
control requests (design 2.8).
"""

from __future__ import annotations

import gc
import hashlib
import threading
import time
from uuid import uuid4

from fastapi.testclient import TestClient

from autonomy.replication import ReplicaClient, ReplicaStore, canonical
from swarmdeck_server.api import autonomy_routes, replica_views
from autonomy.tests.test_replication import map_envelope, submap


def test_map_status_answers_while_a_correction_ingest_of_1000_submaps_runs(
    tmp_path, monkeypatch
):
    from swarmdeck_server.api.app import app

    session = str(uuid4())
    data = b"0" * 28
    digest = hashlib.sha256(data).hexdigest()
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)
    monkeypatch.setattr(replica_views, "store", lambda: store)
    store.put_chunk(digest, data)
    history = [submap(session, seq, digest) for seq in range(1000)]
    chunks = history[0]["chunks"]
    envelopes = [map_envelope(session, 1, history, chunks)]
    for revision in range(2, 6):
        moved = [
            submap(
                session, seq, digest, x=0.001 * revision * (seq % 5), revision=revision
            )
            for seq in range(1000)
        ]
        envelopes.append(map_envelope(session, revision, moved, chunks))
    wires = [envelopes[0]] + [
        ReplicaClient._delta(a, b) for a, b in zip(envelopes, envelopes[1:])
    ]
    assert all(wire["kind"] == "delta" for wire in wires[1:])
    # The publisher would normally be a separate process. Prepare the HTTP
    # bodies before measuring so publisher-side serialization cannot block
    # this in-process server. The server still receives and decodes every byte.
    bodies = [canonical(wire) for wire in wires]
    headers = {"Content-Type": "application/json"}
    del history, moved, envelopes, wires, chunks
    with TestClient(app) as client:
        assert client.get("/api/map/status").status_code == 200  # warm
        assert (
            client.post(
                "/api/autonomy/replicas", content=bodies[0], headers=headers
            ).status_code
            == 200
        )
        # Collect garbage from earlier tests before timing. GC remains enabled
        # during ingestion, and the bound applies to every request.
        gc.collect()
        done = threading.Event()
        statuses = []

        def ingest():
            try:
                for body in bodies[1:]:
                    statuses.append(
                        client.post(
                            "/api/autonomy/replicas", content=body, headers=headers
                        ).status_code
                    )
            finally:
                done.set()

        worker = threading.Thread(target=ingest)
        worker.start()
        latencies = []
        while not done.is_set():
            began = time.perf_counter()
            assert client.get("/api/map/status").status_code == 200
            latencies.append(time.perf_counter() - began)
        worker.join()
    store.close()
    assert statuses == [200] * 4
    assert len(latencies) >= 10  # the requests overlapped the ingest
    assert max(latencies) < 0.1, sorted(latencies)[-5:]
